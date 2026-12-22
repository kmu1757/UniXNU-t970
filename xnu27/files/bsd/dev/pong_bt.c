/*
 * SM-T970 Bluetooth (the QCA6390's Bluetooth side on QUP0 SE6, a GENI UART), first step: `btup` (mode 0) is a
 * read-only survey of the pins, the serial engine's clocks and the SMMU stream. Nothing is written.
 *
 *   TLMM   GPIO 16 CTS, 17 RTS, 18 TX, 19 RX (north tile) and 76 BT_EN (south tile): CFG (+0) and IN_OUT (+4)
 *   GCC    SE6 RCG 0x17730 (CMD, CFG +4), its branch 0x1772c, the APCS vote 0x52008 (bit 16 SE6, 6/7 the
 *          wrapper's AHB, 8/9 its core clocks)
 *   SMMU   whether a stream match register already routes stream 0x5a3
 * The serial engine itself (0x998000) is not read: its AHB branches are hardware clock gated and read "off" while
 * idle (the precedent's finding), so there is no safe test for "its registers can be read now".
 * GPIO 20-23, 28-31 and 40-43 belong to TrustZone and reset the SoC when touched: none is read here.
 *
 * Addresses and bit meanings from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790,
 * BSD-2-Clause-Patent) package/T970Bluetooth.cpp:5-11, 77-82, 156-161.
 *
 * Second: `bthci [N] [nocts]` (z98, plan work/bt_scope/PLAN.md step 1) powers the BT side, sends HCI_Reset and
 * Read_Local_Version to the controller's ROM at 115200 and powers it off again. The engine runs in GENI FIFO mode,
 * polled: no DMA, so no SMMU stream and no interrupt line. Steps (each marked "[PONG_BT] H<n>" in pmsg first):
 *   1 map  2 rails (pong_wcn_rails, the Wi-Fi votes)  3 BT_EN low, UART pins as gpio, 100 ms  4 SE6 clock 96 MHz +
 *   branch votes  5 read FW_REV/QUP/HW_PARAM (protocol 2 = UART)  6 FIFO mode, 8N1, 115200 (16x oversampling from
 *   QUP 2.5)  7 BT_EN high, 110 ms, pins to qup6, start RX  8 HCI_Reset  9 Read_Local_Version; then always off.
 * N stops after step N (default 9; 8 and 9 run together). nocts ignores CTS (TX_TRANS_CFG bit 1).
 * Third (z101, PLAN.md steps 2 and 4, NOT TRIED ON THE DEVICE):
 *   `btfw [ibs] [nocts]` on its own thread: steps 1-9, then the btqca QCA6390 start-up at 115200 (version 0xfc00 [19],
 *   rampatch htbtfw<rom>.tlv and NVM htnv<rom>.bin in 243-byte TLV segments, SoC logging off, HCI_Reset, version),
 *   then off; `btstat` shows progress and the result line. z127: `btfw 3m` and pong_bt bit 1 switch to 3000000 baud
 *   first (VSC 0xfc48, hci_qca order), NOT TRIED ON THE DEVICE. Files: a `fwput` slot, else
 *   /private/var/mobile/Library/Pong/bt-<name> (`fsput`). NVM in-band and deep sleep are cleared unless `ibs`.
 *   Boot argument pong_bt bit 0 (default off): a worker brings the controller up the same way after pong_bt_delay
 *   seconds and serves it to bluetoothd through UART.SK (bsd/dev/qbt_transport.c, UniXNU/QcaBluetooth effe4ec,
 *   APSL-2.0, byte-identical), and the launch policy stops disabling com.apple.bluetoothd (pong_wifi_tools.c).
 *   Protocol: Linux drivers/bluetooth/btqca.c at ianchb/sm8550-mainline 1fb56e6 (read, not copied).
 * Sequence and values: the same T970Bluetooth.cpp powerOn()/sourceClock()/branchOn()/hciIdentify() (lines 398-670);
 * GENI register values: UniXNU/QcaBluetooth src/qbt_geni.c qbt_geni_prepare (effe4ec) with DMA mode off;
 * FIFO status bits: Linux qcom_geni_serial.c / geni-se.h. BT_EN 76 and the rails also in JeyKul gts7xl-mainline
 * 0006 (qca6390-pmu bt-enable-gpios). Linux gcc-sm8250.c: RCG 0x17730, 96 MHz = GPLL0 even (src 6) M/N 8/25.
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <stdarg.h>
#include "qbt_transport.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);

int pong_bt_usb(char *reply, size_t reply_cap, int mode);

#define BT_TLMM_NORTH       0x0f900000UL
#define BT_TLMM_SOUTH       0x0f500000UL
#define BT_GCC_SE6_PHYS     (0x00100000UL + 0x17000UL)   /* the page holding 0x1772c and 0x17730 */
#define BT_GCC_VOTE_PHYS    (0x00100000UL + 0x52000UL)   /* the page holding 0x52008 */
#define BT_SMMU_PHYS        0x15000000UL
#define BT_STREAM           0x5a3u

static vm_offset_t g_bt_pin[5], g_bt_gcc, g_bt_vote, g_bt_smmu;

#define BT_ADD(...) do { \
	if (k < (int)sizeof(line) - 1) { \
		int a_ = snprintf(line + k, sizeof(line) - (size_t)k, __VA_ARGS__); \
		if (a_ > 0) { k += a_; } \
	} \
	if (k > (int)sizeof(line) - 1) { k = (int)sizeof(line) - 1; } \
} while (0)

int
pong_bt_usb(char *reply, size_t reply_cap, int mode)
{
	static const struct { uint8_t gpio; uint8_t south; } pin[5] = { { 16, 0 }, { 17, 0 }, { 18, 0 }, { 19, 0 }, { 76, 1 } };
	char line[640];
	int k = 0;

	if (!reply || reply_cap == 0) {
		return -1;
	}
	if (mode != 0) {
		snprintf(reply, reply_cap, "btup: mode %d unsupported\n", mode);
		return -1;
	}
	pong_ramoops_diagnostic_write("[PONG_BT] survey\n", 17);

	BT_ADD("btup: pins[");
	for (unsigned i = 0; i < 5; i++) {
		if (!g_bt_pin[i]) {
			g_bt_pin[i] = ml_io_map((pin[i].south ? BT_TLMM_SOUTH : BT_TLMM_NORTH) + pin[i].gpio * 0x1000UL, 0x1000);
		}
		if (!g_bt_pin[i]) {
			BT_ADD("%s%u=map-failed", i ? " " : "", pin[i].gpio);
		} else {
			/* CFG: function 5:2, pull 1:0, drive 8:6, output enable 9; IN_OUT: in 0, out 1 */
			BT_ADD("%s%u=%x/%x", i ? " " : "", pin[i].gpio, *(const volatile uint32_t *)g_bt_pin[i],
			    *(const volatile uint32_t *)(g_bt_pin[i] + 4));
		}
	}
	BT_ADD("]");

	if (!g_bt_gcc) {
		g_bt_gcc = ml_io_map(BT_GCC_SE6_PHYS, 0x1000);
	}
	if (!g_bt_vote) {
		g_bt_vote = ml_io_map(BT_GCC_VOTE_PHYS, 0x1000);
	}
	if (!g_bt_gcc || !g_bt_vote) {
		BT_ADD(" gcc[map-failed]");
	} else {
		BT_ADD(" gcc[rcg=%x/%x cbcr=%x vote=%x]", *(const volatile uint32_t *)(g_bt_gcc + 0x730),
		    *(const volatile uint32_t *)(g_bt_gcc + 0x734), *(const volatile uint32_t *)(g_bt_gcc + 0x72c),
		    *(const volatile uint32_t *)(g_bt_vote + 0x008));
	}

	/* apps SMMU: IDR0 (0x20) bits 7:0 = stream match groups, SMR n at 0x800 + 4n (valid bit 31, mask 30:16, id 14:0) */
	if (!g_bt_smmu) {
		g_bt_smmu = ml_io_map(BT_SMMU_PHYS, 0x1000);
	}
	if (!g_bt_smmu) {
		BT_ADD(" smr[map-failed]");
	} else {
		const uint32_t groups = *(const volatile uint32_t *)(g_bt_smmu + 0x20) & 0xffu;
		int hit = -1;
		uint32_t value = 0, valid = 0;

		for (uint32_t n = 0; n < groups && n < 128; n++) {
			const uint32_t smr = *(const volatile uint32_t *)(g_bt_smmu + 0x800 + 4 * n);

			if (!(smr & 0x80000000u)) {
				continue;
			}
			valid++;
			if (hit < 0 && ((smr ^ BT_STREAM) & 0x7fffu & ~(smr >> 16)) == 0) {
				hit = (int)n;
				value = smr;
			}
		}
		if (hit < 0) {
			BT_ADD(" smr[%x=none of %u/%u]", BT_STREAM, valid, groups);
		} else {
			BT_ADD(" smr[%x=%d:%x of %u/%u]", BT_STREAM, hit, value, valid, groups);
		}
	}
	BT_ADD(" se6[skip] next=bthci\n");
	pong_ramoops_diagnostic_write(line, k);
	strlcpy(reply, line, reply_cap);
	return 0;
}

/* ---- the controller: `bthci`, `btfw`, `btstat` and the UART.SK worker -------------------------------------------- */
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern uint64_t mach_absolute_time(void);
extern uint32_t pong_wcn_rails(uint32_t *rc);                                        /* pong_wifi_link.c */
extern int pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len);   /* pong_usb_ctl.c: fwput slots */
int pong_bt_hci_usb(char *reply, size_t reply_cap, const char *args);
int pong_bt_fw_usb(char *reply, size_t reply_cap, const char *args);
int pong_bt_stat_usb(char *reply, size_t reply_cap);
void pong_bt_init(void);

#define BT_GCC_23_PHYS      (0x00100000UL + 0x23000UL)   /* wrap0 core 0x23000, core_2x 0x23008 */
#define BT_SE6_PHYS         0x00998000UL
#define BT_QUP0_PHYS        0x009c0000UL
#define BT_SWCTRL           124u                         /* north tile, read only */
#define BT_SPEED            115200u
#define BT_FW_DIR           "/private/var/mobile/Library/Pong/bt-"   /* `fsput` target when no `fwput` slot has the name */
#define BT_FW_MAX           (1u << 20)
#define BT_SEG              243u                         /* btqca MAX_SIZE_PER_TLV_SEGMENT */

/* GENI (qbt_geni_regs.h) plus the FIFO registers (geni-se.h) */
#define G_FORCE_DEFAULT     0x020u
#define G_OUTPUT            0x024u
#define G_CGC               0x028u
#define G_STATUS            0x040u                       /* bit 0 M active, bit 12 S active */
#define G_M_CLK             0x048u
#define G_S_CLK             0x04cu
#define G_IF_DISABLE        0x064u                       /* bit 0: FIFO interface disabled (GSI only) */
#define G_FW_REV            0x068u                       /* bits 15:8 protocol, 2 = UART */
#define G_CLK_SEL           0x07cu
#define G_LOOPBACK          0x22cu
#define G_BYTE_GRAN         0x254u
#define G_DMA_MODE          0x258u
#define G_TX_CFG            0x25cu                       /* bit 1: ignore CTS */
#define G_TX_PACK0          0x260u
#define G_TX_PACK1          0x264u
#define G_TX_WORD           0x268u
#define G_TX_STOP           0x26cu
#define G_TX_LEN            0x270u
#define G_RX_CFG            0x280u
#define G_RX_PACK0          0x284u
#define G_RX_PACK1          0x288u
#define G_RX_WORD           0x28cu
#define G_RX_STALE          0x294u
#define G_TX_PARITY         0x2a4u
#define G_RX_PARITY         0x2a8u
#define G_MANUAL_RFR        0x2acu
#define G_M_CMD             0x600u                       /* opcode << 27: UART_START_TX 1 */
#define G_M_CTRL            0x604u                       /* 2 abort */
#define G_M_IRQ_EN          0x614u
#define G_M_CLEAR           0x618u
#define G_S_CMD             0x630u                       /* UART_START_READ 1, param bit 7 RFR open */
#define G_S_CTRL            0x634u
#define G_S_IRQ_EN          0x644u
#define G_S_CLEAR           0x648u
#define G_TX_FIFO           0x700u
#define G_RX_FIFO           0x780u
#define G_TX_FIFO_STATUS    0x800u                       /* bits 27:0 words */
#define G_RX_FIFO_STATUS    0x804u                       /* 24:0 words, 31 last, 30:28 valid bytes of the last */
#define G_RX_RFR_WM         0x814u
#define G_GSI_EVENT         0xe18u
#define G_IRQ_EN            0xe1cu
#define G_HW_PARAM0         0xe24u                       /* 21:16 TX FIFO depth (words) */
#define G_HW_PARAM1         0xe28u                       /* 21:16 RX FIFO depth */
#define G_DMA_CFG           0xe30u
#define G_RFR_OFF           0x80000002u

#define BT_PIN_IDLE(g)      ((g) >= 18 ? 3u : 1u)        /* gpio: CTS/RTS pull-down, TX/RX pull-up (rui) */
#define BT_EN_CFG           (7u << 6 | 1u << 9)          /* gpio, 16 mA, output */

static vm_offset_t g_bt_gcc23, g_bt_se, g_bt_qup, g_bt_sw;
static volatile uint32_t bt_owner;          /* 0 free, 1 a USB command or its `btfw` thread, 2 the UART.SK worker */
static bool bt_powered, bt_engine, bt_cts = true;
static uint32_t bt_baud = BT_SPEED, bt_sample = 16;   /* the line rate now; GENI oversampling (16 from QUP 2.5) */
static uint8_t bt_rx[768];                  /* controller bytes not consumed yet */
static unsigned bt_rx_n;
static struct { uint64_t tx, rx, events, junk, txfail; } bt_count;
static volatile uint32_t bt_seg, bt_segs;   /* TLV download progress */
static char bt_fwname[32] = "htbtfw20.tlv";
static struct { volatile int state; char line[900]; } bt_last;   /* `btfw` / worker result: 0 none, 1 running, 2 ok, 3 failed */

/* ---- small helpers ---- */
struct bt_log { char *s; size_t cap; int k; };

static void bt_say(struct bt_log *l, const char *fmt, ...) __printflike(2, 3);
static void
bt_say(struct bt_log *l, const char *fmt, ...)
{
	va_list ap;
	int n;

	if (l->k >= (int)l->cap - 1) {
		return;
	}
	va_start(ap, fmt);
	n = vsnprintf(l->s + l->k, l->cap - (size_t)l->k, fmt, ap);
	va_end(ap);
	if (n > 0) {
		l->k = l->k + n < (int)l->cap - 1 ? l->k + n : (int)l->cap - 1;
	}
}

static void
bt_hex(struct bt_log *l, const uint8_t *b, unsigned n)
{
	for (unsigned i = 0; i < n && i < 24; i++) {
		bt_say(l, "%s%02x", i ? " " : "", b[i]);
	}
}

static uint32_t bt_le16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static uint32_t bt_le32(const uint8_t *p) { return bt_le16(p) | bt_le16(p + 2) << 16; }

#define BT_RD(va, off)      (*(const volatile uint32_t *)((va) + (off)))

static void
bt_wr(vm_offset_t va, uint32_t off, uint32_t value)
{
	*(volatile uint32_t *)(va + off) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint64_t
bt_now_us(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

static void
bt_spin_us(uint32_t us)
{
	uint64_t end = bt_now_us() + us;

	while (bt_now_us() < end) {
	}
}

static void bt_ms(uint32_t ms) { delay_for_interval(ms, NSEC_PER_MSEC); }

static void
bt_mark(int step)
{
	char m[20];
	int n = snprintf(m, sizeof(m), "[PONG_BT] H%d\n", step);

	if (n > 0) {
		pong_ramoops_diagnostic_write(m, n);
	}
}

static bool
bt_take(uint32_t who)
{
	uint32_t free_ = 0;

	return __atomic_compare_exchange_n(&bt_owner, &free_, who, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

static void bt_give(void) { __atomic_store_n(&bt_owner, 0, __ATOMIC_RELEASE); }

/* ---- pins, engine ---- */
/* pin index i of pong_bt_usb's table (0..3 = GPIO 16..19, 4 = BT_EN 76): IN_OUT first, then CFG (rui setPin) */
static void
bt_pin(unsigned i, uint32_t cfg, int level)
{
	if (level >= 0) {
		bt_wr(g_bt_pin[i], 4, level ? 2u : 0u);
	}
	bt_wr(g_bt_pin[i], 0, cfg);
}

/* bit i: level of GPIO 16+i; bit 4 BT_EN driven high; bit 5 SW_CTRL (124) */
static uint32_t
bt_pins(void)
{
	uint32_t w = 0;

	for (unsigned i = 0; i < 4; i++) {
		w |= (BT_RD(g_bt_pin[i], 4) & 1u) << i;
	}
	w |= ((BT_RD(g_bt_pin[4], 4) >> 1) & 1u) << 4;
	w |= (BT_RD(g_bt_sw, 4) & 1u) << 5;
	return w;
}

/* Abort whatever the engine runs and clear its status (rui stopEngine, FIFO mode: no DMA resets). */
static bool
bt_engine_stop(void)
{
	unsigned i = 0;

	if (BT_RD(g_bt_se, G_STATUS) & 0x1001u) {
		bt_wr(g_bt_se, G_M_CTRL, 2);
		bt_wr(g_bt_se, G_S_CTRL, 2);
		for (; i < 1000 && (BT_RD(g_bt_se, G_STATUS) & 0x1001u); i++) {
			bt_spin_us(1);
		}
	}
	bt_wr(g_bt_se, G_M_CLEAR, UINT32_MAX);
	bt_wr(g_bt_se, G_S_CLEAR, UINT32_MAX);
	return i < 1000;
}

/* Controller off: engine stopped, BT_EN low, UART pins back to gpio. The rails, the clock and its votes stay. */
static void
bt_off(bool engine)
{
	if (engine) {
		(void)bt_engine_stop();
	}
	bt_pin(4, BT_EN_CFG, 0);
	for (unsigned i = 0; i < 4; i++) {
		bt_pin(i, BT_PIN_IDLE(16 + i), -1);
	}
}

static void
bt_down(void)
{
	if (bt_powered) {
		bt_off(bt_engine);
	}
	bt_powered = bt_engine = false;
	bt_rx_n = 0;
}

/* Step 1: maps every window (nothing is read). */
static bool
bt_map(void)
{
	static const uint8_t gpio[5] = { 16, 17, 18, 19, 76 };

	for (unsigned i = 0; i < 5; i++) {
		if (!g_bt_pin[i]) {
			g_bt_pin[i] = ml_io_map((i == 4 ? BT_TLMM_SOUTH : BT_TLMM_NORTH) + gpio[i] * 0x1000UL, 0x1000);
		}
	}
	if (!g_bt_sw) {
		g_bt_sw = ml_io_map(BT_TLMM_NORTH + BT_SWCTRL * 0x1000UL, 0x1000);
	}
	if (!g_bt_gcc) {
		g_bt_gcc = ml_io_map(BT_GCC_SE6_PHYS, 0x1000);
	}
	if (!g_bt_gcc23) {
		g_bt_gcc23 = ml_io_map(BT_GCC_23_PHYS, 0x1000);
	}
	if (!g_bt_vote) {
		g_bt_vote = ml_io_map(BT_GCC_VOTE_PHYS, 0x1000);
	}
	if (!g_bt_se) {
		g_bt_se = ml_io_map(BT_SE6_PHYS, 0x4000);
	}
	if (!g_bt_qup) {
		g_bt_qup = ml_io_map(BT_QUP0_PHYS, 0x1000);
	}
	return g_bt_pin[0] && g_bt_pin[1] && g_bt_pin[2] && g_bt_pin[3] && g_bt_pin[4] && g_bt_sw && g_bt_gcc && g_bt_gcc23 &&
	       g_bt_vote && g_bt_se && g_bt_qup;
}

/* ---- the byte stream ---- */
/* Drains the RX FIFO into bt_rx while there is room (what stays behind is held off by RFR). */
static void
bt_rx_poll(void)
{
	uint32_t st = BT_RD(g_bt_se, G_RX_FIFO_STATUS), wc = st & 0x1ffffffu;

	for (uint32_t w = 0; w < wc && bt_rx_n + 4 <= sizeof(bt_rx); w++) {
		uint32_t v = BT_RD(g_bt_se, G_RX_FIFO), nb = 4;

		if (w + 1 == wc && (st & (1u << 31)) && ((st >> 28) & 7u)) {
			nb = (st >> 28) & 7u;
		}
		for (uint32_t j = 0; j < nb; j++) {
			bt_rx[bt_rx_n++] = (uint8_t)(v >> (8 * j));
		}
		bt_count.rx += nb;
	}
}

static void
bt_rx_drop(unsigned n)
{
	if (n > bt_rx_n) {
		n = bt_rx_n;
	}
	memmove(bt_rx, bt_rx + n, bt_rx_n - n);
	bt_rx_n -= n;
}

/* Any byte string as one UART_START_TX; sleeps 1 ms whenever the TX FIFO is full. 0 = sent and the engine idle again
 * (with CTS honoured a silent controller holds it: aborted after 200 ms + 100 us a byte, -1). */
static int
bt_tx_raw(const uint8_t *p, unsigned n)
{
	const uint32_t depth = (BT_RD(g_bt_se, G_HW_PARAM0) >> 16) & 0x3fu;
	const uint64_t end = bt_now_us() + 200000 + 100ull * n;

	if (n == 0 || n > 4096 || depth < 4) {
		return -1;
	}
	bt_wr(g_bt_se, G_TX_LEN, n);
	bt_wr(g_bt_se, G_M_CMD, 1u << 27);
	for (unsigned i = 0; i < n; i += 4) {
		uint32_t word = 0;

		while ((BT_RD(g_bt_se, G_TX_FIFO_STATUS) & 0x0fffffffu) >= depth) {
			if (bt_now_us() >= end) {
				goto stuck;
			}
			bt_ms(1);
		}
		for (unsigned j = 0; j < 4 && i + j < n; j++) {
			word |= (uint32_t)p[i + j] << (8 * j);
		}
		bt_wr(g_bt_se, G_TX_FIFO, word);
	}
	while ((BT_RD(g_bt_se, G_STATUS) & 1u) || (BT_RD(g_bt_se, G_TX_FIFO_STATUS) & 0x0fffffffu)) {
		if (bt_now_us() >= end) {
			goto stuck;
		}
		bt_spin_us(100);
	}
	bt_count.tx += n;
	return 0;
stuck:
	bt_wr(g_bt_se, G_M_CTRL, 2);
	bt_spin_us(1000);
	bt_wr(g_bt_se, G_M_CLEAR, UINT32_MAX);
	bt_count.txfail++;
	return -1;
}

/* Waits for the Command Complete (or a failing Command Status) of opcode op. Anything before an event packet
 * (IBS bytes fc/fd/fe, noise) and other events are dropped. 0 = Command Complete, its return parameters (status first)
 * in rsp; > 0 = Command Status with that status; -1 = nothing within ms. */
static int
bt_wait(uint32_t op, uint8_t *rsp, unsigned cap, unsigned *len, uint32_t ms)
{
	const uint64_t end = bt_now_us() + ms * 1000ull;

	*len = 0;
	for (;;) {
		bt_rx_poll();
		while (bt_rx_n) {
			unsigned code, plen;

			if (bt_rx[0] != 0x04) {
				bt_count.junk++;
				bt_rx_drop(1);
				continue;
			}
			if (bt_rx_n < 3 || bt_rx_n < 3u + bt_rx[2]) {
				break;
			}
			code = bt_rx[1];
			plen = bt_rx[2];
			bt_count.events++;
			if (code == 0x0e && plen >= 3 && bt_le16(bt_rx + 4) == op) {
				*len = plen - 3 < cap ? plen - 3 : cap;
				memcpy(rsp, bt_rx + 6, *len);
				bt_rx_drop(3 + plen);
				return 0;
			}
			if (code == 0x0f && plen >= 4 && bt_le16(bt_rx + 5) == op && bt_rx[3]) {
				int st = bt_rx[3];

				bt_rx_drop(3 + plen);
				return st;
			}
			bt_rx_drop(3 + plen);
		}
		if (bt_now_us() >= end) {
			return -1;
		}
		bt_ms(1);
	}
}

/* One HCI command; ms = 0 sends it without waiting. 0, -1 (timeout), -3 (TX stuck) or a Command Status. */
static int
bt_cmd(uint32_t op, const uint8_t *par, unsigned plen, uint8_t *rsp, unsigned cap, unsigned *len, uint32_t ms)
{
	uint8_t pkt[4 + 255];

	*len = 0;
	if (plen > 255) {
		return -2;
	}
	pkt[0] = 0x01;
	pkt[1] = (uint8_t)op;
	pkt[2] = (uint8_t)(op >> 8);
	pkt[3] = (uint8_t)plen;
	if (plen) {
		memcpy(pkt + 4, par, plen);
	}
	if (bt_tx_raw(pkt, 4 + plen)) {
		return -3;
	}
	return ms ? bt_wait(op, rsp, cap, len, ms) : 0;
}

/* Host side of a baud change: abort the read, new divider for M and S, read again with RFR open. */
static int
bt_rate(uint32_t baud)
{
	const uint32_t div = (96000000u + baud * bt_sample / 2) / (baud * bt_sample);

	if (div == 0 || div > 4095 || !bt_engine_stop()) {
		return -1;
	}
	bt_wr(g_bt_se, G_M_CLK, div << 4 | 1u);
	bt_wr(g_bt_se, G_S_CLK, div << 4 | 1u);
	bt_wr(g_bt_se, G_M_CLEAR, UINT32_MAX);
	bt_wr(g_bt_se, G_S_CLEAR, UINT32_MAX);
	bt_wr(g_bt_se, G_S_CMD, 1u << 27 | 1u << 7);
	bt_wr(g_bt_se, G_MANUAL_RFR, 0);
	bt_baud = baud;
	return 0;
}

/* ---- bring-up ---- */
/* Steps 2..7 of the header. 0 = controller released, read running; 1 = stopped after step upto (powered off again);
 * < 0 = failed there (powered off again). */
static int
bt_up(struct bt_log *l, int upto, int *step)
{
	uint32_t rc = 0, v = 0, qup = 0, rxd = 0;
	unsigned i;

	/* 2: the cnss rails (needed: smpa4/6/5, smpc8 = bits 0-3); a Wi-Fi command in flight answers 0xb5 */
	bt_mark(*step = 2);
	for (i = 0; i < 5; i++) {
		v = pong_wcn_rails(&rc);
		if (rc != 0xb5) {
			break;
		}
		bt_ms(1000);
	}
	bt_say(l, " rails=%x/%x", v, rc);
	if ((v & 0x0fu) != 0x0fu) {
		return -2;
	}
	if (upto < 3) {
		return 1;
	}

	/* 3: controller held in reset, UART pins as gpio, 100 ms */
	bt_mark(*step = 3);
	bt_off(false);
	bt_powered = true;          /* from here every exit lowers BT_EN again */
	bt_ms(100);
	if (upto < 4) {
		goto stop;
	}

	/* 4: SE6 source 96 MHz, then the branch votes; every branch must be on (or under hw gating) before the engine */
	bt_mark(*step = 4);
	{
		static const uint32_t halt[5] = { 0x72c, 0x004, 0x008, 0x000, 0x008 };   /* se6 m_ahb s_ahb | core core_2x */
		uint32_t off = 0;

		bt_wr(g_bt_gcc, 0x738, (BT_RD(g_bt_gcc, 0x738) & ~0xffffu) | 8u);                     /* M */
		bt_wr(g_bt_gcc, 0x73c, (BT_RD(g_bt_gcc, 0x73c) & ~0xffffu) | (~(25u - 8u) & 0xffffu)); /* N */
		bt_wr(g_bt_gcc, 0x740, (BT_RD(g_bt_gcc, 0x740) & ~0xffffu) | (~25u & 0xffffu));        /* D */
		bt_wr(g_bt_gcc, 0x734, (BT_RD(g_bt_gcc, 0x734) & ~0x371fu) | 6u << 8 | 2u << 12 | 1u); /* src, dual edge, hid */
		bt_wr(g_bt_gcc, 0x730, BT_RD(g_bt_gcc, 0x730) | 1u);                                   /* update */
		for (i = 0; i < 1000 && (BT_RD(g_bt_gcc, 0x730) & 1u); i++) {
			bt_spin_us(1);
		}
		bt_say(l, " rcg=%x/%x", BT_RD(g_bt_gcc, 0x730), BT_RD(g_bt_gcc, 0x734));
		if (i == 1000) {
			goto fail;
		}
		bt_wr(g_bt_vote, 0x008, BT_RD(g_bt_vote, 0x008) | 1u << 16 | 1u << 6 | 1u << 7 | 1u << 8 | 1u << 9);
		for (i = 0; i < 1000; i++) {
			off = 0;
			for (unsigned h = 0; h < 5; h++) {
				uint32_t r = BT_RD(h < 3 ? g_bt_gcc : g_bt_gcc23, halt[h]);

				if ((r & (1u << 31)) && !(r & 2u)) {
					off |= 1u << h;
				}
			}
			if (!off) {
				break;
			}
			bt_spin_us(1);
		}
		bt_say(l, " branches=%x", off);
		if (off) {
			goto fail;
		}
	}
	if (upto < 5) {
		goto stop;
	}

	/* 5: the engine's identity: UART microcode (protocol 2), FIFO interface, depths */
	bt_mark(*step = 5);
	{
		uint32_t fw = BT_RD(g_bt_se, G_FW_REV), ifd = BT_RD(g_bt_se, G_IF_DISABLE);
		uint32_t txd = (BT_RD(g_bt_se, G_HW_PARAM0) >> 16) & 0x3fu;

		qup = BT_RD(g_bt_qup, 4);
		rxd = (BT_RD(g_bt_se, G_HW_PARAM1) >> 16) & 0x3fu;
		bt_say(l, " fw=%x qup=%x if=%x depth=%u/%u st=%x", fw, qup, ifd, txd, rxd, BT_RD(g_bt_se, G_STATUS));
		if (((fw >> 8) & 0xffu) != 2 || (ifd & 1u) || txd < 4 || rxd < 4) {
			goto fail;
		}
	}
	if (upto < 6) {
		goto stop;
	}

	/* 6: FIFO mode, 8N1, 115200; RFR held off until the read starts */
	bt_mark(*step = 6);
	bt_engine = true;
	if (!bt_engine_stop()) {
		bt_say(l, " stop-timeout");
		goto fail;
	}
	{
		const uint32_t sample = qup >= 0x20050000u ? 16u : 32u;
		const uint32_t div = (96000000u + BT_SPEED * sample / 2) / (BT_SPEED * sample);

		bt_wr(g_bt_se, G_IRQ_EN, 0);
		bt_wr(g_bt_se, G_GSI_EVENT, 0);
		bt_wr(g_bt_se, G_M_IRQ_EN, 0);
		bt_wr(g_bt_se, G_S_IRQ_EN, 0);
		bt_wr(g_bt_se, G_CGC, BT_RD(g_bt_se, G_CGC) | 0x7fu);
		bt_wr(g_bt_se, G_DMA_CFG, BT_RD(g_bt_se, G_DMA_CFG) | 0x0fu);
		bt_wr(g_bt_se, G_OUTPUT, 0x7f);
		bt_wr(g_bt_se, G_FORCE_DEFAULT, 1);
		bt_wr(g_bt_se, G_DMA_MODE, 0);
		bt_wr(g_bt_se, G_TX_PACK0, 0x4380e);
		bt_wr(g_bt_se, G_TX_PACK1, 0xc3e0e);
		bt_wr(g_bt_se, G_RX_PACK0, 0x4380e);
		bt_wr(g_bt_se, G_RX_PACK1, 0xc3e0e);
		bt_wr(g_bt_se, G_BYTE_GRAN, 0);
		bt_wr(g_bt_se, G_TX_WORD, 8);
		bt_wr(g_bt_se, G_RX_WORD, 8);
		bt_wr(g_bt_se, G_TX_STOP, 0);
		bt_wr(g_bt_se, G_TX_PARITY, 0);
		bt_wr(g_bt_se, G_RX_PARITY, 0);
		bt_wr(g_bt_se, G_TX_CFG, bt_cts ? 0u : 2u);
		bt_wr(g_bt_se, G_RX_CFG, 0);
		bt_wr(g_bt_se, G_LOOPBACK, 0);
		bt_wr(g_bt_se, G_RX_STALE, 160);
		bt_wr(g_bt_se, G_RX_RFR_WM, rxd - 2);
		bt_wr(g_bt_se, G_MANUAL_RFR, G_RFR_OFF);
		bt_wr(g_bt_se, G_M_CLK, div << 4 | 1u);
		bt_wr(g_bt_se, G_S_CLK, div << 4 | 1u);
		bt_wr(g_bt_se, G_CLK_SEL, 0);
		bt_sample = sample;
		bt_baud = BT_SPEED;
		bt_say(l, " os=%u div=%u", sample, div);
	}
	if (upto < 7) {
		goto stop;
	}

	/* 7: release the controller (Android HAL: ~105 ms before it opens the port), pins to qup6, read with RFR open */
	bt_mark(*step = 7);
	bt_pin(4, BT_EN_CFG, 1);
	bt_ms(110);
	for (i = 0; i < 4; i++) {
		bt_pin(i, 1u << 2 | BT_PIN_IDLE(16 + i), -1);
	}
	bt_wr(g_bt_se, G_M_CLEAR, UINT32_MAX);
	bt_wr(g_bt_se, G_S_CLEAR, UINT32_MAX);
	bt_wr(g_bt_se, G_S_CMD, 1u << 27 | 1u << 7);
	bt_wr(g_bt_se, G_MANUAL_RFR, 0);
	bt_rx_n = 0;
	bt_ms(20);
	bt_rx_poll();
	bt_say(l, " on pins=%x rx0=%u", bt_pins(), bt_rx_n);
	if (bt_rx_n) {
		bt_say(l, "[");
		bt_hex(l, bt_rx, bt_rx_n);
		bt_say(l, "]");
		bt_rx_n = 0;
	}
	return 0;
stop:
	bt_down();
	return 1;
fail:
	bt_down();
	return -*step;
}

/* Steps 8, 9: HCI_Reset, Read_Local_Version (status, HCI version, revision, LMP version, manufacturer, LMP sub). */
static int
bt_identify(struct bt_log *l, const char *tag, int *step)
{
	uint8_t r[32];
	unsigned len;
	int e;

	bt_mark(*step = 8);
	e = bt_cmd(0x0c03, NULL, 0, r, sizeof(r), &len, 2000);
	bt_say(l, " %s reset=%d/%x", tag, e, len ? r[0] : 0x100u);
	if (e || !len || r[0]) {
		return -1;
	}
	bt_mark(*step = 9);
	e = bt_cmd(0x1001, NULL, 0, r, sizeof(r), &len, 1000);
	bt_say(l, " ver=%d[", e);
	bt_hex(l, r, len);
	bt_say(l, "]");
	if (e || len < 9 || r[0]) {
		return -1;
	}
	bt_say(l, " hci=%u rev=%x lmp=%u mf=%x sub=%x", r[1], bt_le16(r + 2), r[4], bt_le16(r + 5), bt_le16(r + 7));
	return 0;
}

/* ---- firmware (step 2 of PLAN.md) ---- */
/* A firmware file by name: a `fwput` slot of this boot first, else BT_FW_DIR<name> on the Data volume. A private copy
 * (the NVM is edited) the caller frees with kfree_data(*buf, *len). */
static int
bt_file(const char *name, uint8_t **buf, uint32_t *len)
{
	const uint8_t *d = NULL;
	uint32_t n = 0;
	char path[96];
	vfs_context_t ctx;
	vnode_t vp = NULLVP;
	struct vnode_attr va;
	int e, resid = 0;

	*buf = NULL;
	*len = 0;
	if (pong_fw_lookup(name, &d, &n) == 0 && d && n && n <= BT_FW_MAX) {
		*buf = kalloc_data(n, Z_WAITOK);
		if (!*buf) {
			return ENOMEM;
		}
		memcpy(*buf, d, n);
		*len = n;
		return 0;
	}
	snprintf(path, sizeof(path), BT_FW_DIR "%s", name);
	ctx = vfs_context_create(NULL);
	e = vnode_open(path, FREAD | O_NOFOLLOW, 0, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);
	if (!e) {
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_data_size);
		e = vnode_getattr(vp, &va, ctx);
		if (!e && (!VATTR_IS_SUPPORTED(&va, va_data_size) || !va.va_data_size || va.va_data_size > BT_FW_MAX)) {
			e = EFBIG;
		}
		if (!e) {
			n = (uint32_t)va.va_data_size;
			*buf = kalloc_data(n, Z_WAITOK);
			e = *buf ? 0 : ENOMEM;
		}
		if (!e) {
			e = vn_rdwr(UIO_READ, vp, (caddr_t)*buf, (int)n, 0, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT, vfs_context_ucred(ctx),
			    &resid, current_proc());
			if (!e && resid) {
				e = EIO;
			}
		}
		(void)vnode_close(vp, FREAD, ctx);
	}
	vfs_context_rele(ctx);
	if (e) {
		if (*buf) {
			kfree_data(*buf, n);
		}
		*buf = NULL;
		return e;
	}
	*len = n;
	return 0;
}

/* NVM tags (btqca qca_tlv_check_data; tag header: id u16, length u16, 8 reserved bytes): HCI transport (17) byte 0
 * bit 7 = in-band sleep, byte 1 = UART rate index (0 = 115200, 14 = 3000000; QCA6390 is "WCN3991 and later"; the
 * file's own value is 0x11 = 3200000, so it is always overwritten with the rate in use); deep sleep (27)
 * byte 0 bit 0. Linux turns both sleeps on; here they follow ibs (default off: nothing here speaks IBS yet). */
static int
bt_nvm_fix(uint8_t *f, uint32_t n, bool ibs, uint8_t rate, uint32_t *tags)
{
	uint32_t off = 0, tl, length;

	if (n < 4) {
		return -1;
	}
	tl = bt_le32(f);
	if ((tl & 0xffu) == 4) {        /* an enclosing header: the first set follows */
		if (n < 8) {
			return -1;
		}
		off = 4;
		tl = bt_le32(f + 4);
	}
	if ((tl & 0xffu) != 2) {
		return 0;
	}
	off += 4;
	length = tl >> 8;
	if (length > n - off) {
		return -1;
	}
	for (uint32_t i = 0; i + 12 <= length;) {
		uint8_t *t = f + off + i;
		uint32_t id = bt_le16(t), tlen = bt_le16(t + 2);

		if (i + 12 + tlen > length) {
			return -1;
		}
		if (id == 17 && tlen >= 3) {
			t[12] = ibs ? (uint8_t)(t[12] | 0x80) : (uint8_t)(t[12] & 0x7f);
			t[13] = rate;
			(*tags)++;
		} else if (id == 27 && tlen >= 1) {
			t[12] = ibs ? (uint8_t)(t[12] | 1) : (uint8_t)(t[12] & 0xfe);
			(*tags)++;
		}
		i += 12 + tlen;
	}
	return 0;
}

/* One TLV file in EDL_PATCH_TLV_REQ (VSC 0xfc00, [1e len data]) segments of 243 bytes. Download mode 1 or 3 (rampatch
 * header byte 14) = the controller answers only the last segment; else every segment gets Command Complete [00 1e]. */
static int
bt_tlv(struct bt_log *l, const char *tag, const uint8_t *f, uint32_t n, unsigned mode)
{
	uint8_t seg[2 + BT_SEG], rsp[8];
	unsigned len;
	uint32_t at = 0;

	bt_seg = 0;
	bt_segs = (n + BT_SEG - 1) / BT_SEG;
	while (at < n) {
		const uint32_t s = n - at < BT_SEG ? n - at : BT_SEG;
		const bool acked = at + s == n || s < BT_SEG || !(mode == 1 || mode == 3);
		int e;

		seg[0] = 0x1e;
		seg[1] = (uint8_t)s;
		memcpy(seg + 2, f + at, s);
		e = bt_cmd(0xfc00, seg, 2 + s, rsp, sizeof(rsp), &len, acked ? 3000 : 0);
		bt_seg++;
		if (e || (acked && (len < 2 || rsp[0] || rsp[1] != 0x1e))) {
			bt_say(l, " %s=seg%u/%u:%d[", tag, bt_seg, bt_segs, e);
			bt_hex(l, rsp, len);
			bt_say(l, "]");
			return -1;
		}
		at += s;
	}
	bt_say(l, " %s=%u", tag, n);
	return 0;
}

/* The btqca QCA6390 start-up once the ROM answers (qca_read_soc_version, qca_uart_setup): version (VSC 0xfc00 [19],
 * Command Complete [00 19 xx product patch rom soc]), rampatch htbtfw<rom>.tlv, 10 ms, NVM htnv<rom>.bin, SoC logging
 * off (0xfc17 [14 00]), HCI_Reset, Read_Local_Version. At 115200, or with fast first VSC 0xfc48 [0e] and 3000000
 * (96 MHz / 16 / 2 exactly; 3200000 would be 6 % off), as hci_qca qca_setup does for QCA6390. */
static int
bt_boot_fw(struct bt_log *l, bool ibs, bool fast, int *step)
{
	static const uint8_t to3m[5] = { 0x01, 0x48, 0xfc, 0x01, 0x0e };   /* QCA_BAUDRATE_3000000 */
	static const uint8_t ver_req = 0x19, log_off[2] = { 0x14, 0x00 };
	uint8_t rsp[32], *f = NULL;
	unsigned len;
	uint32_t n = 0, soc, rom, romv, tags = 0;
	char name[32];
	int e;

	if (fast) {
		bt_mark(*step = 10);
		if (bt_tx_raw(to3m, sizeof(to3m))) {
			bt_say(l, " baud=tx-stuck");
			return -10;
		}
		bt_ms(300);
		if (bt_rate(3000000u)) {
			bt_say(l, " baud=host-failed");
			return -10;
		}
		bt_rx_n = 0;
		bt_say(l, " baud=%u", bt_baud);
	}
	bt_mark(*step = 11);
	e = bt_cmd(0xfc00, &ver_req, 1, rsp, sizeof(rsp), &len, 1000);
	if (e || len < 15 || rsp[0] || rsp[1] != 0x19) {
		bt_say(l, " edl=%d[", e);
		bt_hex(l, rsp, len);
		bt_say(l, "]");
		return -11;
	}
	rom = bt_le16(rsp + 9);
	soc = bt_le32(rsp + 11);
	bt_say(l, " product=%x soc=%x rom=%x patch=%x", bt_le32(rsp + 3), soc, rom, bt_le16(rsp + 7));
	romv = ((((soc << 16) | rom) & 0xf00u) >> 4) | (rom & 0xfu);
	snprintf(bt_fwname, sizeof(bt_fwname), "htbtfw%02x.tlv", romv);

	bt_mark(*step = 12);
	e = bt_file(bt_fwname, &f, &n);
	if (e) {
		bt_say(l, " %s=open%d", bt_fwname, e);
		return -12;
	}
	e = n > 14 ? bt_tlv(l, "patch", f, n, f[14]) : -1;
	bt_say(l, "(mode %u)", n > 14 ? f[14] : 0u);
	kfree_data(f, n);
	if (e) {
		return -12;
	}
	bt_ms(10);

	bt_mark(*step = 13);
	snprintf(name, sizeof(name), "htnv%02x.bin", romv);
	e = bt_file(name, &f, &n);
	if (e) {
		bt_say(l, " %s=open%d", name, e);
		return -13;
	}
	e = bt_nvm_fix(f, n, ibs, fast ? 14 : 0, &tags);
	if (!e) {
		e = bt_tlv(l, "nvm", f, n, 0);
	}
	bt_say(l, "(tags %u ibs %d)", tags, ibs);
	kfree_data(f, n);
	if (e) {
		return -13;
	}

	bt_mark(*step = 14);
	e = bt_cmd(0xfc17, log_off, 2, rsp, sizeof(rsp), &len, 1000);
	bt_say(l, " logoff=%d/%x", e, len ? rsp[0] : 0x100u);
	if (e) {
		return -14;
	}
	return bt_identify(l, "patched", step) ? -15 : 0;
}

/* ---- USB commands ---- */
static void
bt_args(const char *args, int *upto, bool *ibs, bool *fast)
{
	bt_cts = true;
	for (const char *a = args; a && *a; a++) {
		if (upto && *a >= '1' && *a <= '9' && (a == args || a[-1] == ' ')) {
			*upto = *a - '0';
		} else if (strncmp(a, "nocts", 5) == 0) {
			bt_cts = false;
		} else if (ibs && strncmp(a, "ibs", 3) == 0 && (a == args || a[-1] == ' ')) {
			*ibs = true;
		} else if (fast && strncmp(a, "3m", 2) == 0 && (a == args || a[-1] == ' ')) {
			*fast = true;
		}
	}
}

/* `bthci [N] [nocts]`: steps 1..9 from the ROM, then off. */
int
pong_bt_hci_usb(char *reply, size_t reply_cap, const char *args)
{
	char line[700];
	struct bt_log l = { line, sizeof(line), 0 };
	int upto = 9, step = 1, rc = 0;

	if (!reply || reply_cap == 0) {
		return -1;
	}
	if (!bt_take(1)) {
		snprintf(reply, reply_cap, "bthci: busy (owner %u; 2 = the UART.SK worker)\n", bt_owner);
		return -1;
	}
	bt_args(args, &upto, NULL, NULL);
	bt_say(&l, "bthci:");
	bt_mark(1);
	if (!bt_map()) {
		bt_say(&l, " map-failed");
		rc = -1;
	} else {
		bt_say(&l, " pins=%x", bt_pins());
		if (upto >= 2) {
			rc = bt_up(&l, upto, &step);
			if (rc == 0 && upto >= 8) {
				rc = bt_identify(&l, "rom", &step) ? -step : 0;
			}
			bt_down();
		}
	}
	bt_mark(rc < 0 ? rc : 10);
	bt_say(&l, rc < 0 ? " FAIL step=%d\n" : " ok step=%d\n", step);
	pong_ramoops_diagnostic_write(line, l.k);
	strlcpy(reply, line, reply_cap);
	bt_give();
	return rc;
}

static bool bt_fw_ibs, bt_fw_fast, bt_sk_fast;

/* `btfw` body on its own thread (the download takes ~20 s at 115200): ROM identify, firmware, patched identify, off. */
static void
bt_fw_thread(void *arg, wait_result_t wr)
{
	struct bt_log l = { bt_last.line, sizeof(bt_last.line), 0 };
	int step = 1, rc;

	(void)arg;
	(void)wr;
	bt_say(&l, "btfw:");
	rc = bt_map() ? bt_up(&l, 7, &step) : -1;
	if (rc == 0) {
		rc = bt_identify(&l, "rom", &step) ? -step : 0;
	}
	if (rc == 0) {
		rc = bt_boot_fw(&l, bt_fw_ibs, bt_fw_fast, &step);
	}
	bt_down();
	if (rc) {
		bt_say(&l, " FAIL step=%d rc=%d\n", step, rc);
	} else {
		bt_say(&l, " ok step=%d\n", step);
	}
	pong_ramoops_diagnostic_write(bt_last.line, l.k);
	bt_last.state = rc ? 3 : 2;
	bt_give();
}

/* `btfw [ibs] [nocts] [3m]`: starts the firmware download (needs htbtfw20.tlv and htnv20.bin through fwput or fsput). */
int
pong_bt_fw_usb(char *reply, size_t reply_cap, const char *args)
{
	thread_t th = THREAD_NULL;

	if (!reply || reply_cap == 0) {
		return -1;
	}
	if (!bt_take(1)) {
		snprintf(reply, reply_cap, "btfw: busy (owner %u; 2 = the UART.SK worker)\n", bt_owner);
		return -1;
	}
	bt_fw_ibs = bt_fw_fast = false;
	bt_args(args, NULL, &bt_fw_ibs, &bt_fw_fast);
	bt_last.line[0] = '\0';
	bt_last.state = 1;
	if (kernel_thread_start(bt_fw_thread, NULL, &th) != KERN_SUCCESS) {
		bt_last.state = 3;
		bt_give();
		snprintf(reply, reply_cap, "btfw: thread failed\n");
		return -1;
	}
	thread_deallocate(th);
	snprintf(reply, reply_cap, "btfw: started (ibs %d cts %d 3m %d); read `btstat`\n", bt_fw_ibs, bt_cts, bt_fw_fast);
	return 0;
}

/* ---- UART.SK (step 4 of PLAN.md): boot argument pong_bt bit 0 ---- */
static volatile uint32_t bt_req;             /* power request from the pipe: 1 on, 2 off */
static volatile int bt_sk_state;             /* 0 off, 1 waiting, 2 serving, 3 bring-up failed, 4 off by request */

static int
bt_sk_power(void *context, bool on)
{
	uint32_t none = 0;

	(void)context;
	return __atomic_compare_exchange_n(&bt_req, &none, on ? 1u : 2u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? 0 : EBUSY;
}

static void bt_sk_wake(void *context) { (void)context; }   /* the worker polls */

static int
bt_sk_bringup(void)
{
	struct bt_log l = { bt_last.line, sizeof(bt_last.line), 0 };
	int step = 1, rc;

	bt_last.state = 1;
	bt_say(&l, "btsk:");
	rc = bt_map() ? bt_up(&l, 7, &step) : -1;
	if (rc == 0) {
		rc = bt_identify(&l, "rom", &step) ? -step : 0;
	}
	if (rc == 0) {
		rc = bt_boot_fw(&l, false, bt_sk_fast, &step);
	}
	if (rc) {
		bt_down();
	}
	if (rc) {
		bt_say(&l, " FAIL step=%d rc=%d\n", step, rc);
	} else {
		bt_say(&l, " ok step=%d\n", step);
	}
	pong_ramoops_diagnostic_write(bt_last.line, l.k);
	bt_last.state = rc ? 3 : 2;
	bt_sk_state = rc ? 3 : 2;
	return rc;
}

/* Brings the controller up after the delay, registers com.apple.uart.sk.bluetooth through qbt_transport (only on
 * success), then moves H4 bytes both ways and serves power requests. Polled: 1 ms while bytes move, else 2 / 20 ms. */
static void
bt_serve(void *arg, wait_result_t wr)
{
	uint8_t tx[256];
	int rc;

	(void)wr;
	bt_ms((uint32_t)(uintptr_t)arg * 1000u);
	while (!bt_take(2)) {
		bt_ms(1000);
	}
	rc = bt_sk_bringup();
	qbt_transport_power_result(true, rc ? EIO : 0, bt_fwname, bt_baud);
	for (;;) {
		const uint32_t r = __atomic_exchange_n(&bt_req, 0u, __ATOMIC_ACQ_REL);
		bool moved = false;

		if (r == 1) {
			rc = bt_powered ? 0 : bt_sk_bringup();
			qbt_transport_power_result(true, rc ? EIO : 0, bt_fwname, bt_baud);
		} else if (r == 2) {
			bt_down();
			bt_sk_state = 4;
			qbt_transport_power_result(false, 0, bt_fwname, bt_baud);
		}
		if (bt_powered) {
			uint32_t n;

			bt_rx_poll();
			if (bt_rx_n) {
				n = qbt_transport_receive(bt_rx, bt_rx_n);
				if (n) {
					bt_rx_drop(n);
					moved = true;
				}
			}
			n = qbt_transport_tx_take(tx, sizeof(tx));
			if (n) {
				(void)bt_tx_raw(tx, n);
				moved = true;
			}
		}
		bt_ms(moved ? 1u : (bt_powered && qbt_transport_active()) ? 2u : 20u);
	}
}

/* `btstat` */
int
pong_bt_stat_usb(char *reply, size_t reply_cap)
{
	if (!reply || reply_cap == 0) {
		return -1;
	}
	snprintf(reply, reply_cap, "btstat: owner=%u powered=%d baud=%u state=%d seg=%u/%u tx=%llu rx=%llu ev=%llu junk=%llu txfail=%llu "
	    "sk=%d act=%u/%u/%u/%u fw=%s | %s%s", bt_owner, bt_powered, bt_baud, bt_last.state, bt_seg, bt_segs, bt_count.tx, bt_count.rx,
	    bt_count.events, bt_count.junk, bt_count.txfail, bt_sk_state, qbt_transport_activity[0], qbt_transport_activity[1],
	    qbt_transport_activity[2], qbt_transport_activity[3], bt_fwname, bt_last.line[0] ? bt_last.line : "-",
	    bt_last.line[0] ? "" : "\n");
	return 0;
}

/*
 * Boot (pong_usb_ctl_init): pong_bt bit 0 starts (bit 1: at 3000000 baud, as `btfw 3m`) the UART.SK worker after pong_bt_delay seconds (default 60, after Wi-Fi's
 * start; at most 300) and leaves com.apple.bluetoothd out of the launch policy (pong_wifi_tools.c, effective the boot
 * after). Off by default: without the argument nothing here runs.
 */
void
pong_bt_init(void)
{
	static const struct qbt_transport_ops ops = { NULL, bt_sk_wake, bt_sk_power };
	uint32_t mode = 0, delay = 60;
	thread_t th = THREAD_NULL;

	if (!PE_parse_boot_argn("pong_bt", &mode, sizeof(mode)) || !(mode & 1u)) {
		return;
	}
	(void)PE_parse_boot_argn("pong_bt_delay", &delay, sizeof(delay));
	if (delay > 300) {
		delay = 300;
	}
	bt_sk_fast = (mode & 2u) != 0;
	if (qbt_transport_init(&ops)) {
		return;
	}
	bt_sk_state = 1;
	if (kernel_thread_start(bt_serve, (void *)(uintptr_t)delay, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	} else {
		bt_sk_state = 3;
	}
}
#endif /* PONG */
