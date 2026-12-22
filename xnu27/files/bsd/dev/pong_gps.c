/*
 * SM-T970 GNSS, kernel step G2 (work/gps_camera_scope/SCOPE.md §1.3): the Broadcom GNSS chip (DT "samsung,exynos54xx-bcm4753",
 * model not confirmed) on QUP0 SE3, a 4-wire GENI UART. This file powers the chip, runs the UART and keeps every byte it
 * sends; it knows nothing of the chip's protocol (Broadcom's is not public; NMEA would be counted if the chip sends it).
 *
 *   gps                         status: line state, bytes in / out, NMEA sentences ('$G'), wake bytes (0xfd), host-wake
 *                               edges, the last 48 bytes received (hex and printable)
 *   gps on [baud] [nocts] [enlow]  clock SE3 for baud (default 115200), FIFO mode 8N1, pins to qup3, read with RFR open,
 *                               then GPS_EN (GPIO 91) low 20 ms -> high; a thread drains the RX FIFO every 2 ms
 *                               (`enlow` leaves GPS_EN low: the line without the chip)
 *   gps tx <hex bytes>          sends them (at most 256)
 *   gps baud <baud>             changes the host rate, the chip stays powered
 *   gps off                     engine stopped, GPS_EN low, pins back to gpio
 * Boot argument pong_gps=<baud> (default 0 = off): `gps on <baud>` pong_gps_delay seconds after boot (default 30).
 * /dev/pong_gps (root 0600, made at the first `gps on`): read = bytes received since the last read (blocks until one
 * arrives, IO_NDELAY -> EWOULDBLOCK; a reader 16 KiB behind loses the oldest, counted as `lost`), write = bytes to send.
 * A userland location provider reads it (work/gps_camera_scope/DESIGN.md).
 *
 * Hardware (live DT, ref/CakeAL-sm-t970/evidence/adb-2026-11-01/live-device-tree.dts): gps node 34297-34301 (GPIO 91 enable,
 * GPIO 55 host wake), qup_uart@98c000 34303-34319 (qcom,wakeup-byte 0xfd), pins 17870-17940: CTS 119, RTS 120, TX 121,
 * RX 122, function qup3 (ref/linux-sm8250/pinctrl-sm8250.c: north tile, function 1); idle: CTS no pull, RTS/RX pull-down,
 * TX pull-up. GCC (ref/linux-sm8250/gcc-sm8250.c): wrap0 s3 RCG 0x173a0, branch 0x1739c, vote 0x52008 bit 13; 96 MHz =
 * GPLL0 even M/N 8/25, 117.9648 MHz = 6144/15625 (exact 921600 / 460800 / 230400 / 115200 with 16x oversampling).
 * GENI register values and order: bsd/dev/pong_bt.c steps 4-7 (SE6), which came from UniXNU/QcaBluetooth qbt_geni.c and
 * rui's T970Bluetooth.cpp; duplicated here rather than shared so the Bluetooth driver stays untouched.
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/uio.h>
#include <sys/vnode.h>                           /* IO_NDELAY */
#include <sys/conf.h>
#include <sys/proc.h>
#include <miscfs/devfs/devfs.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern uint64_t mach_absolute_time(void);

int pong_gps_usb(char *reply, size_t cap, const char *args);
void pong_gps_init(void);

#define GPS_TLMM_NORTH  0x0f900000UL
#define GPS_TLMM_SOUTH  0x0f500000UL
#define GPS_GCC17       0x00117000UL           /* SE3 RCG 0x3a0.., branch 0x39c, m/s AHB 0x004/0x008 */
#define GPS_GCC23       0x00123000UL           /* wrap0 core 0x000, core_2x 0x008 */
#define GPS_GCC52       0x00152000UL           /* APCS vote 0x008 */
#define GPS_SE3         0x0098c000UL
#define GPS_QUP0        0x009c0000UL
#define GPS_EN          91u
#define GPS_WAKE        55u
#define GPS_RING        16384u

/* GENI (as pong_bt.c) */
#define G_FORCE_DEFAULT 0x020u
#define G_OUTPUT        0x024u
#define G_CGC           0x028u
#define G_STATUS        0x040u
#define G_M_CLK         0x048u
#define G_S_CLK         0x04cu
#define G_IF_DISABLE    0x064u
#define G_FW_REV        0x068u
#define G_CLK_SEL       0x07cu
#define G_LOOPBACK      0x22cu
#define G_BYTE_GRAN     0x254u
#define G_DMA_MODE      0x258u
#define G_TX_CFG        0x25cu
#define G_TX_PACK0      0x260u
#define G_TX_PACK1      0x264u
#define G_TX_WORD       0x268u
#define G_TX_STOP       0x26cu
#define G_TX_LEN        0x270u
#define G_RX_CFG        0x280u
#define G_RX_PACK0      0x284u
#define G_RX_PACK1      0x288u
#define G_RX_WORD       0x28cu
#define G_RX_STALE      0x294u
#define G_TX_PARITY     0x2a4u
#define G_RX_PARITY     0x2a8u
#define G_MANUAL_RFR    0x2acu
#define G_M_CMD         0x600u
#define G_M_CTRL        0x604u
#define G_M_IRQ_EN      0x614u
#define G_M_CLEAR       0x618u
#define G_S_CMD         0x630u
#define G_S_CTRL        0x634u
#define G_S_IRQ_EN      0x644u
#define G_S_CLEAR       0x648u
#define G_TX_FIFO       0x700u
#define G_RX_FIFO       0x780u
#define G_TX_FIFO_STAT  0x800u
#define G_RX_FIFO_STAT  0x804u
#define G_RX_RFR_WM     0x814u
#define G_GSI_EVENT     0xe18u
#define G_IRQ_EN        0xe1cu
#define G_HW_PARAM0     0xe24u
#define G_HW_PARAM1     0xe28u
#define G_DMA_CFG       0xe30u
#define G_RFR_OFF       0x80000002u

static vm_offset_t g_pin[4], g_en, g_wake, g_gcc17, g_gcc23, g_gcc52, g_se, g_qup;
static LCK_GRP_DECLARE(gps_group, "pong-gps");
static LCK_MTX_DECLARE(gps_lock, &gps_group);   /* on / off / baud / tx; the RX thread only reads the FIFO */
static volatile int gps_state;                   /* 0 off, 1 on, 2 stopping */
static bool gps_cts = true;
static uint32_t gps_baud, gps_sample = 16, gps_depth_tx, gps_fw;   /* gps_fw: SE3 FW_REV at the last `gps on` */
static uint8_t gps_ring[GPS_RING];
static uint64_t gps_head;                        /* bytes received ever (atomic); ring index = head % GPS_RING */
static uint64_t gps_tail;                        /* the /dev reader's position */
static struct { uint64_t tx, nmea, wakebytes, edges, lost, txfail; int last_err; } gps_n;
static int gps_major = -1;
static bool gps_node, gps_open;
static uint8_t gps_prev;                         /* previous byte, for '$' 'G' */

#define RD(va, off)     (*(const volatile uint32_t *)((va) + (off)))
static void
wr(vm_offset_t va, uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(va + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}
static uint64_t
now_us(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}
static void
spin_us(uint32_t us)
{
	const uint64_t end = now_us() + us;

	while (now_us() < end) {
	}
}
static void ms(uint32_t n) { delay_for_interval(n, NSEC_PER_MSEC); }
static void
mark(const char *what, int v)
{
	char m[40];
	int n = snprintf(m, sizeof(m), "[PONG_GPS] %s %d\n", what, v);

	if (n > 0) {
		pong_ramoops_diagnostic_write(m, n);
	}
}

/* pins: CFG [1:0] pull (1 down, 3 up), [5:2] function, [8:6] drive, [9] output; IN_OUT [0] in, [1] out */
static const uint8_t gps_uart_pin[4] = { 119, 120, 121, 122 };      /* CTS RTS TX RX */
static const uint8_t gps_idle_pull[4] = { 0, 1, 3, 1 };
static const uint8_t gps_act_pull[4] = { 0, 1, 3, 0 };

static bool
gps_map(void)
{
	for (unsigned i = 0; i < 4; i++) {
		if (!g_pin[i]) {
			g_pin[i] = ml_io_map(GPS_TLMM_NORTH + gps_uart_pin[i] * 0x1000UL, 0x1000);
		}
	}
	if (!g_en) {
		g_en = ml_io_map(GPS_TLMM_SOUTH + GPS_EN * 0x1000UL, 0x1000);
	}
	if (!g_wake) {
		g_wake = ml_io_map(GPS_TLMM_SOUTH + GPS_WAKE * 0x1000UL, 0x1000);
	}
	if (!g_gcc17) {
		g_gcc17 = ml_io_map(GPS_GCC17, 0x1000);
	}
	if (!g_gcc23) {
		g_gcc23 = ml_io_map(GPS_GCC23, 0x1000);
	}
	if (!g_gcc52) {
		g_gcc52 = ml_io_map(GPS_GCC52, 0x1000);
	}
	if (!g_se) {
		g_se = ml_io_map(GPS_SE3, 0x4000);
	}
	if (!g_qup) {
		g_qup = ml_io_map(GPS_QUP0, 0x1000);
	}
	return g_pin[0] && g_pin[1] && g_pin[2] && g_pin[3] && g_en && g_wake && g_gcc17 && g_gcc23 && g_gcc52 && g_se && g_qup;
}

static void
gps_pins(bool active)
{
	for (unsigned i = 0; i < 4; i++) {
		wr(g_pin[i], 0, active ? (1u << 2 | gps_act_pull[i]) : gps_idle_pull[i]);
	}
}
static void
gps_en(bool on)
{
	wr(g_en, 4, on ? 2u : 0u);
	wr(g_en, 0, 1u << 9 | 1u);               /* gpio, 2 mA, output, pull-down (DT gps_en_default) */
}

static bool
engine_stop(void)
{
	unsigned i = 0;

	if (RD(g_se, G_STATUS) & 0x1001u) {
		wr(g_se, G_M_CTRL, 2);
		wr(g_se, G_S_CTRL, 2);
		for (; i < 1000 && (RD(g_se, G_STATUS) & 0x1001u); i++) {
			spin_us(1);
		}
	}
	wr(g_se, G_M_CLEAR, UINT32_MAX);
	wr(g_se, G_S_CLEAR, UINT32_MAX);
	return i < 1000;
}

/* SE3 source: 96 MHz (M/N 8/25) or 117.9648 MHz (6144/15625), whichever divides baud x oversampling better (< 1 %) */
static int
gps_clock(uint32_t baud, uint32_t sample, uint32_t *div_out)
{
	static const struct { uint32_t hz, m, n; } src[2] = { { 96000000u, 8, 25 }, { 117964800u, 6144, 15625 } };
	uint32_t best = 2, best_div = 0, best_err = UINT32_MAX;
	uint32_t i, off = 0;
	static const uint32_t halt[5] = { 0x39c, 0x004, 0x008, 0x000, 0x008 };   /* se3 m_ahb s_ahb | core core_2x */

	for (uint32_t s = 0; s < 2; s++) {
		const uint64_t unit = (uint64_t)baud * sample;
		const uint32_t div = (uint32_t)((src[s].hz + unit / 2) / unit);
		uint64_t got, err;

		if (div == 0 || div > 4095) {
			continue;
		}
		got = src[s].hz / ((uint64_t)div * sample);
		err = (got > baud ? got - baud : baud - got) * 10000 / baud;
		if (err < best_err) {
			best_err = (uint32_t)err;
			best = s;
			best_div = div;
		}
	}
	if (best == 2 || best_err > 100) {
		return -1;
	}
	wr(g_gcc17, 0x3a8, (RD(g_gcc17, 0x3a8) & ~0xffffu) | src[best].m);
	wr(g_gcc17, 0x3ac, (RD(g_gcc17, 0x3ac) & ~0xffffu) | (~(src[best].n - src[best].m) & 0xffffu));
	wr(g_gcc17, 0x3b0, (RD(g_gcc17, 0x3b0) & ~0xffffu) | (~src[best].n & 0xffffu));
	wr(g_gcc17, 0x3a4, (RD(g_gcc17, 0x3a4) & ~0x371fu) | 6u << 8 | 2u << 12 | 1u);   /* GPLL0 even, dual edge, /1 */
	wr(g_gcc17, 0x3a0, RD(g_gcc17, 0x3a0) | 1u);
	for (i = 0; i < 1000 && (RD(g_gcc17, 0x3a0) & 1u); i++) {
		spin_us(1);
	}
	if (i == 1000) {
		return -2;
	}
	wr(g_gcc52, 0x008, RD(g_gcc52, 0x008) | 1u << 13 | 1u << 6 | 1u << 7 | 1u << 8 | 1u << 9);
	for (i = 0; i < 1000; i++) {
		off = 0;
		for (unsigned h = 0; h < 5; h++) {
			const uint32_t r = RD(h < 3 ? g_gcc17 : g_gcc23, halt[h]);

			if ((r & (1u << 31)) && !(r & 2u)) {
				off |= 1u << h;
			}
		}
		if (!off) {
			break;
		}
		spin_us(1);
	}
	if (off) {
		return -3;
	}
	*div_out = best_div;
	return (int)best;
}

/* RX: drain the FIFO into the ring (the only writer); counts NMEA starts and wake bytes */
static void
rx_poll(void)
{
	const uint32_t st = RD(g_se, G_RX_FIFO_STAT), wc = st & 0x1ffffffu;
	uint64_t h = gps_head;

	for (uint32_t w = 0; w < wc; w++) {
		const uint32_t v = RD(g_se, G_RX_FIFO);
		uint32_t nb = 4;

		if (w + 1 == wc && (st & (1u << 31)) && ((st >> 28) & 7u)) {
			nb = (st >> 28) & 7u;
		}
		for (uint32_t j = 0; j < nb; j++) {
			const uint8_t b = (uint8_t)(v >> (8 * j));

			gps_ring[h++ % GPS_RING] = b;
			gps_n.wakebytes += b == 0xfd;
			gps_n.nmea += gps_prev == '$' && b == 'G';
			gps_prev = b;
		}
	}
	if (h != gps_head) {
		__atomic_store_n(&gps_head, h, __ATOMIC_RELEASE);
		wakeup(&gps_head);
	}
}

static void
rx_thread(__unused void *arg, __unused wait_result_t w)
{
	uint32_t level = RD(g_wake, 4) & 1u;

	while (__atomic_load_n(&gps_state, __ATOMIC_ACQUIRE) == 1) {
		uint32_t now;

		lck_mtx_lock(&gps_lock);
		if (gps_state == 1) {
			rx_poll();
		}
		lck_mtx_unlock(&gps_lock);
		now = RD(g_wake, 4) & 1u;
		gps_n.edges += now != level;
		level = now;
		ms(2);
	}
	__atomic_store_n(&gps_state, 0, __ATOMIC_RELEASE);
	wakeup(&gps_head);
}

static int
tx_raw(const uint8_t *p, unsigned n)       /* gps_lock held */
{
	const uint64_t end = now_us() + 200000 + 100ull * n;

	if (!n || n > 4096 || gps_depth_tx < 4) {
		return EINVAL;
	}
	wr(g_se, G_TX_LEN, n);
	wr(g_se, G_M_CMD, 1u << 27);
	for (unsigned i = 0; i < n; i += 4) {
		uint32_t word = 0;

		while ((RD(g_se, G_TX_FIFO_STAT) & 0x0fffffffu) >= gps_depth_tx) {
			if (now_us() >= end) {
				goto stuck;
			}
			spin_us(50);
		}
		for (unsigned j = 0; j < 4 && i + j < n; j++) {
			word |= (uint32_t)p[i + j] << (8 * j);
		}
		wr(g_se, G_TX_FIFO, word);
	}
	while ((RD(g_se, G_STATUS) & 1u) || (RD(g_se, G_TX_FIFO_STAT) & 0x0fffffffu)) {
		if (now_us() >= end) {
			goto stuck;
		}
		spin_us(50);
	}
	gps_n.tx += n;
	return 0;
stuck:
	wr(g_se, G_M_CTRL, 2);
	spin_us(1000);
	wr(g_se, G_M_CLEAR, UINT32_MAX);
	gps_n.txfail++;
	return EIO;                              /* CTS held off (or the line is dead): try `gps on ... nocts` */
}

/* both directions at baud; the read is (re)started with RFR open. gps_lock held. */
static int
set_rate(uint32_t baud)
{
	uint32_t div = 0;
	const int s = gps_clock(baud, gps_sample, &div);

	if (s < 0) {
		return s - 10;
	}
	if (!engine_stop()) {
		return -14;
	}
	wr(g_se, G_M_CLK, div << 4 | 1u);
	wr(g_se, G_S_CLK, div << 4 | 1u);
	wr(g_se, G_M_CLEAR, UINT32_MAX);
	wr(g_se, G_S_CLEAR, UINT32_MAX);
	wr(g_se, G_S_CMD, 1u << 27 | 1u << 7);
	wr(g_se, G_MANUAL_RFR, 0);
	gps_baud = baud;
	return 0;
}

static void
gps_down(void)                             /* gps_lock held */
{
	(void)engine_stop();
	wr(g_se, G_MANUAL_RFR, G_RFR_OFF);
	gps_en(false);
	gps_pins(false);
}

/* ---- /dev/pong_gps ---- */
static int
gps_dopen(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	int e = 0;

	lck_mtx_lock(&gps_lock);
	if (gps_open) {
		e = EBUSY;
	} else {
		gps_open = true;
		gps_tail = gps_head;
	}
	lck_mtx_unlock(&gps_lock);
	return e;
}
static int
gps_dclose(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	lck_mtx_lock(&gps_lock);
	gps_open = false;
	lck_mtx_unlock(&gps_lock);
	return 0;
}
static int
gps_dread(__unused dev_t dev, struct uio *uio, int flags)
{
	uint64_t h;
	int e = 0;

	lck_mtx_lock(&gps_lock);
	while ((h = __atomic_load_n(&gps_head, __ATOMIC_ACQUIRE)) == gps_tail) {
		if (gps_state != 1) {
			e = ENXIO;
			break;
		}
		if (flags & IO_NDELAY) {
			e = EWOULDBLOCK;
			break;
		}
		e = msleep(&gps_head, &gps_lock, PZERO | PCATCH, "pong-gps", NULL);
		if (e) {
			break;
		}
	}
	if (!e) {
		if (h - gps_tail > GPS_RING) {
			gps_n.lost += h - gps_tail - GPS_RING;
			gps_tail = h - GPS_RING;
		}
		while (!e && gps_tail < h && uio_resid(uio) > 0) {
			const uint32_t at = (uint32_t)(gps_tail % GPS_RING);
			uint64_t n = h - gps_tail;

			n = n > GPS_RING - at ? GPS_RING - at : n;
			n = n > (uint64_t)uio_resid(uio) ? (uint64_t)uio_resid(uio) : n;
			e = uiomove((caddr_t)&gps_ring[at], (int)n, uio);
			gps_tail += n;
		}
	}
	lck_mtx_unlock(&gps_lock);
	return e;
}
static int
gps_dwrite(__unused dev_t dev, struct uio *uio, __unused int flags)
{
	uint8_t buf[256];
	int e = 0;

	while (!e && uio_resid(uio) > 0) {
		const int n = uio_resid(uio) > (user_ssize_t)sizeof(buf) ? (int)sizeof(buf) : (int)uio_resid(uio);

		e = uiomove((caddr_t)buf, n, uio);
		if (!e) {
			lck_mtx_lock(&gps_lock);
			e = gps_state == 1 ? tx_raw(buf, (unsigned)n) : ENXIO;
			lck_mtx_unlock(&gps_lock);
		}
	}
	return e;
}
static const struct cdevsw gps_cdevsw = {
	.d_open = gps_dopen, .d_close = gps_dclose, .d_read = gps_dread, .d_write = gps_dwrite,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0,
};

/* ---- on / off ---- */
static int
gps_on(uint32_t baud, bool cts, bool en)
{
	uint32_t qup, fw, txd, rxd;
	thread_t th;
	int e;

	if (gps_state != 0) {
		return -1;                             /* already on (or stopping) */
	}
	if (!gps_map()) {
		return -2;
	}
	mark("on", (int)baud);
	gps_en(false);
	gps_pins(false);
	qup = RD(g_qup, 4);
	gps_sample = qup >= 0x20050000u ? 16u : 32u;
	{
		uint32_t div = 0;
		const int s = gps_clock(baud, gps_sample, &div);

		if (s < 0) {
			return s - 10;                     /* -11 no source fits the rate, -12 RCG stuck, -13 a branch stayed off */
		}
	}
	fw = gps_fw = RD(g_se, G_FW_REV);
	txd = (RD(g_se, G_HW_PARAM0) >> 16) & 0x3fu;
	rxd = (RD(g_se, G_HW_PARAM1) >> 16) & 0x3fu;
	mark("fw", (int)fw);
	if (((fw >> 8) & 0xffu) != 2 || (RD(g_se, G_IF_DISABLE) & 1u) || txd < 4 || rxd < 4) {
		gps_n.last_err = (int)fw;
		return -3;                             /* SE3 is not loaded with UART microcode, or its FIFO is off */
	}
	gps_depth_tx = txd;
	if (!engine_stop()) {
		return -4;
	}
	wr(g_se, G_IRQ_EN, 0);
	wr(g_se, G_GSI_EVENT, 0);
	wr(g_se, G_M_IRQ_EN, 0);
	wr(g_se, G_S_IRQ_EN, 0);
	wr(g_se, G_CGC, RD(g_se, G_CGC) | 0x7fu);
	wr(g_se, G_DMA_CFG, RD(g_se, G_DMA_CFG) | 0x0fu);
	wr(g_se, G_OUTPUT, 0x7f);
	wr(g_se, G_FORCE_DEFAULT, 1);
	wr(g_se, G_DMA_MODE, 0);
	wr(g_se, G_TX_PACK0, 0x4380e);
	wr(g_se, G_TX_PACK1, 0xc3e0e);
	wr(g_se, G_RX_PACK0, 0x4380e);
	wr(g_se, G_RX_PACK1, 0xc3e0e);
	wr(g_se, G_BYTE_GRAN, 0);
	wr(g_se, G_TX_WORD, 8);
	wr(g_se, G_RX_WORD, 8);
	wr(g_se, G_TX_STOP, 0);
	wr(g_se, G_TX_PARITY, 0);
	wr(g_se, G_RX_PARITY, 0);
	wr(g_se, G_TX_CFG, cts ? 0u : 2u);
	wr(g_se, G_RX_CFG, 0);
	wr(g_se, G_LOOPBACK, 0);
	wr(g_se, G_RX_STALE, 160);
	wr(g_se, G_RX_RFR_WM, rxd - 2);
	wr(g_se, G_MANUAL_RFR, G_RFR_OFF);
	wr(g_se, G_CLK_SEL, 0);
	gps_cts = cts;
	gps_pins(true);
	if ((e = set_rate(baud)) != 0) {
		gps_down();
		return e;
	}
	gps_prev = 0;
	gps_state = 1;
	if (kernel_thread_start(rx_thread, NULL, &th) != KERN_SUCCESS) {
		gps_state = 0;
		gps_down();
		return -5;
	}
	thread_deallocate(th);
	if (en) {
		ms(20);
		gps_en(true);                          /* the chip boots now; anything it says lands in the ring */
	}
	if (!gps_node) {
		if (gps_major < 0) {
			gps_major = cdevsw_add(-1, &gps_cdevsw);
		}
		gps_node = gps_major >= 0 &&
		    devfs_make_node(makedev(gps_major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "pong_gps") != NULL;
	}
	mark("up", (int)gps_baud);
	return 0;
}

static void
gps_off(void)
{
	if (gps_state != 1) {
		return;
	}
	__atomic_store_n(&gps_state, 2, __ATOMIC_RELEASE);
	lck_mtx_lock(&gps_lock);
	gps_down();
	lck_mtx_unlock(&gps_lock);
	for (int i = 0; i < 100 && __atomic_load_n(&gps_state, __ATOMIC_ACQUIRE) == 2; i++) {
		ms(5);
	}
	mark("off", 0);
}

/* ---- USB ---- */
static uint32_t
num(const char *p)
{
	uint32_t v = 0;

	while (*p == ' ') {
		p++;
	}
	for (; *p >= '0' && *p <= '9'; p++) {
		v = v * 10 + (uint32_t)(*p - '0');
	}
	return v;
}
static int
hexval(char c)
{
	return c >= '0' && c <= '9' ? c - '0' : (c | 0x20) >= 'a' && (c | 0x20) <= 'f' ? (c | 0x20) - 'a' + 10 : -1;
}

static int
gps_status(char *reply, size_t cap, int rc)
{
	const uint64_t h = __atomic_load_n(&gps_head, __ATOMIC_ACQUIRE), n = h < 48 ? h : 48;
	int k;

	k = snprintf(reply, cap, "gps: %s rc %d baud %u os %u cts %d en %u wake %u rx %llu tx %llu txfail %llu nmea %llu "
	        "fd %llu edges %llu lost %llu dev %s fw %x err %d\nlast:",
	        gps_state == 1 ? "on" : "off", rc, gps_baud, gps_sample, gps_cts, g_en ? (RD(g_en, 4) >> 1) & 1u : 0,
	        g_wake ? RD(g_wake, 4) & 1u : 0, (unsigned long long)h, (unsigned long long)gps_n.tx,
	        (unsigned long long)gps_n.txfail, (unsigned long long)gps_n.nmea, (unsigned long long)gps_n.wakebytes,
	        (unsigned long long)gps_n.edges, (unsigned long long)gps_n.lost,
	        gps_node ? "/dev/pong_gps" : "-", gps_fw, gps_n.last_err);
	if (k < 0 || k > (int)cap - 16) {
		return k;
	}
	for (uint64_t i = h - n; i < h && k < (int)cap - 8; i++) {
		k += snprintf(reply + k, cap - (size_t)k, " %02x", gps_ring[i % GPS_RING]);
	}
	k += snprintf(reply + k, cap - (size_t)k, "\ntext: ");
	for (uint64_t i = h - n; i < h && k < (int)cap - 4; i++) {
		const uint8_t b = gps_ring[i % GPS_RING];

		reply[k++] = b >= 0x20 && b < 0x7f ? (char)b : '.';
	}
	if (k < (int)cap - 1) {
		reply[k++] = '\n';
	}
	reply[k < (int)cap ? k : (int)cap - 1] = '\0';
	return k;
}

int
pong_gps_usb(char *reply, size_t cap, const char *args)
{
	int rc = 0;

	if (!reply || cap < 160) {
		return -1;
	}
	while (args && *args == ' ') {
		args++;
	}
	if (args && !strncmp(args, "on", 2)) {
		uint32_t b = num(args + 2);

		lck_mtx_lock(&gps_lock);
		rc = gps_on(b ? b : 115200u, !strnstr(args, "nocts", strlen(args)), !strnstr(args, "enlow", strlen(args)));
		lck_mtx_unlock(&gps_lock);
	} else if (args && !strncmp(args, "off", 3)) {
		gps_off();
	} else if (args && !strncmp(args, "baud", 4)) {
		lck_mtx_lock(&gps_lock);
		rc = gps_state == 1 ? set_rate(num(args + 4)) : -1;
		lck_mtx_unlock(&gps_lock);
	} else if (args && !strncmp(args, "tx", 2)) {
		uint8_t b[256];
		unsigned n = 0;
		int hi = -1;

		for (const char *p = args + 2; *p && n < sizeof(b); p++) {
			const int v = hexval(*p);

			if (v < 0) {
				continue;
			}
			if (hi < 0) {
				hi = v;
			} else {
				b[n++] = (uint8_t)(hi << 4 | v);
				hi = -1;
			}
		}
		lck_mtx_lock(&gps_lock);
		rc = gps_state != 1 ? -1 : n ? tx_raw(b, n) : -2;
		lck_mtx_unlock(&gps_lock);
		if (!rc) {
			ms(200);                           /* let an answer arrive before the status below */
		}
	} else if (args && *args) {
		return snprintf(reply, cap, "gps: on [baud] [nocts] [enlow] | off | baud <b> | tx <hex> | (status)\n");
	}
	return gps_status(reply, cap, rc);
}

static void
gps_boot(void *arg, __unused wait_result_t w)
{
	uint32_t delay = 30;

	(void)PE_parse_boot_argn("pong_gps_delay", &delay, sizeof(delay));
	ms((delay > 600 ? 600 : delay) * 1000);
	lck_mtx_lock(&gps_lock);
	gps_n.last_err = gps_on((uint32_t)(uintptr_t)arg, true, true);
	lck_mtx_unlock(&gps_lock);
	mark("boot", gps_n.last_err);
}

void
pong_gps_init(void)
{
	uint32_t baud = 0;
	thread_t th;

	if (!PE_parse_boot_argn("pong_gps", &baud, sizeof(baud)) || !baud) {
		return;
	}
	if (kernel_thread_start(gps_boot, (void *)(uintptr_t)baud, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
#endif /* PONG */
