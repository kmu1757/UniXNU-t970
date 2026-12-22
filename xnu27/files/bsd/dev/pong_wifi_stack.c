/*
 * SM-T970 (QCA6390 on PCIe0): the board side of the ath11k / MHI / QMI stack that is linked into this kernel
 * (CONFIG_XNU_T970_ATH11K_LINK, libT970Ath11k.a). Nothing here runs at boot: the USB command `wifistack` starts one
 * worker thread, `wifistat` reports where it is.
 *
 * The worker
 *   1. brings the chip up with the stages the tablet has passed (pong_wifi_link.c): rails, WLAN_EN, PCIe0 link,
 *      BAR0, the apps SMMU bank for streams 0x1c00/0x7f. Only the bank's translation table is another one: the
 *      stack's own DMA window, WS_IOVA .. + 64 MiB: wired kernel memory that is contiguous for the CPU and, page
 *      by page through the table, for the endpoint;
 *   2. hands the module its two tables of callbacks (struct lx_platform, struct nw_board: the layout of
 *      include/nw_abi.h in UniXNU/Ath12kWifi f6bf561) and calls nw_wifi_start();
 *   3. calls nw_wifi_step() for ever. The module raises its interrupt handlers itself once per millisecond
 *      (shim/src/lx_rt.c), so no MSI receiver is needed: the endpoint's MSI writes land in the window's first page.
 *
 * `wifistack` and the hand-driven stages `wifis3c` .. `wifis4` exclude each other within one boot: Linux MHI
 * starts from the PBL and cannot take over a chip that already runs the SBL or the firmware.
 * The firmware files come from the USB `fwput` slots (amss20.bin, m3.bin, the board file, regdb.bin): put them
 * before `wifistack`. Every name the module asks for is recorded and shown by `wifistat`.
 *
 * The window's pages are made write-combining for the CPU (pmap_set_cache_attributes, as the Nothing Phone's board
 * file does for the same module), so what the CPU writes is in DRAM when the endpoint reads it and the other way
 * round; the hand-driven stages needed `dc civac` around every access because their memory was cached.
 */
#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <stdarg.h>
#include <IOKit/IOLib.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void *IOMallocContiguous(vm_size_t size, vm_size_t alignment, IOPhysicalAddress *physicalAddress);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern int pong_dark_idle(void);        /* bsd/dev/pong_backlight_t970.c: the panel is off (z134) */
extern uint64_t mach_absolute_time(void);
extern uint64_t kvtophys(vm_offset_t va);
extern boolean_t pmap_valid_page(ppnum_t pn);
extern void pmap_set_cache_attributes(ppnum_t pn, unsigned int cacheattr);
extern unsigned int pmap_cache_attributes(ppnum_t pn);
extern int pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len);

/* pong_wifi_link.c */
extern int pong_wifi_link_up(char *reply, size_t reply_len);
extern int pong_wifi_mhi_read(char *reply, size_t reply_len);
extern int pong_wifi_stage3b(char *reply, size_t reply_len, int what);
extern volatile void *pong_wifi_ep_cfg(unsigned int off);
extern int pong_wifi_link_ok(char *why, size_t cap);
extern void pong_wifi_stack_table(uint64_t table_pa);

int pong_wifi_stack_usb(char *reply, size_t reply_cap, int what);

/* ---- the module's board interface (layout of include/nw_abi.h) ------------------------------------------- */
struct lx_platform {
	uint64_t (*now_ms)(void);
	void (*sleep_ms)(unsigned int ms);
	void (*poll)(void);
	void (*log)(int level, const char *line);
	void (*halt)(void);
	void *(*alloc)(size_t n);
	void (*free)(void *p);
	void *(*dma_alloc)(size_t n, uint64_t *bus);
	void (*dma_free)(size_t n, void *p, uint64_t bus);
	uint64_t (*dma_map)(void *p, size_t n, int dir);
	void (*dma_sync)(uint64_t bus, size_t n, int dir);
	int (*fw_get)(const char *name, const uint8_t **data, size_t *size);
};
struct nw_board {
	void *bar;
	size_t bar_len;
	uint16_t device_id, msi_cap;
	int irq_base;
	int (*cfg_read)(int off, int size, uint32_t *v);
	int (*cfg_write)(int off, int size, uint32_t v);
	int (*msi_target)(uint32_t *lo, uint32_t *hi, uint32_t *data);
	void *(*map_phys)(uint64_t pa, size_t n);
};
struct nw_wifi_stats { uint32_t stage, scans, frames, beacons, bss_seen; int last_err; };
struct nw_wifi_status {
	uint32_t state;
	int32_t result;
	uint8_t bssid[6];
	uint8_t ssid_len;
	uint8_t ssid[32];
	uint32_t freq_mhz;
	int8_t signal_dbm;
	uint8_t mac[6];
	uint32_t channels;
};
/* Defined by the archive. With CONFIG_XNU_T970_ATH11K_LINK off the kernel does not link: this file needs it. */
extern int nw_wifi_start(const struct lx_platform *p, const struct nw_board *b);
extern int nw_wifi_step(void);
extern int nw_wifi_scan(const uint8_t *ssid, size_t len);
/* drivers/T970Wifi/T970WifiNetGlue.cpp, in the same archive: the en0 interface of PongWifiNet.cpp */
extern int t970_wifi_net_prepare(void);
extern int t970_wifi_net_up(const uint8_t mac[6]);
extern void pong_wifi_net_traffic(void);                        /* PongWifiNet.cpp's counters, into the log */
void pong_wifi_wake(void);
void native_wifi_logf(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
extern void nw_wifi_status_get(struct nw_wifi_status *st);
extern struct nw_wifi_stats nw_wifi_stats;
extern volatile uint64_t nw_wifi_where[4];
extern void nw_wifi_tx_reasons(char *text, int size);          /* handshake frames acknowledged / not / dropped */
/* The key handshake frames go out as Ethernet frames (1, the default: the firmware builds the 802.11 frame, as it
 * does for every other frame of this station) or as 802.11 frames (0, what the module does on the Nothing Phone).
 * With 0 this tablet's firmware took the association and then never accepted handshake message 2 (11-14). */
extern volatile int nw_wifi_t970_eapol_eth;
extern void nw_wifi_t970_rx_stats(char *text, int size, int which);   /* 0: receive drops, 1: transmit results, 2: by reason */
extern int pong_fw_store_lookup(const char *name, const uint8_t **data, uint32_t *len);   /* pong_wifi_tools.c */

/* ---- constants ------------------------------------------------------------------------------------------- */
#define WS_IOVA          0xa0000000ull           /* as the hand-driven stages and both reference ports */
#define WS_ARENA_MAX     (64u << 20)             /* the Nothing Phone's and rui's size */
#define WS_ARENA_MIN     (16u << 20)
#define WS_HEAD          4096u                   /* the window's first page: MSI target, never handed out */
#define WS_TABLE_BYTES   0x40000u                /* level 1 at +0, level 2 at +4096, 32 level-3 pages from +8192 */
#define WS_LEAF          0x0060000000000f43ull   /* S3B_LEAF of pong_wifi_link.c: a 4 KiB page */
/* One block per live allocation. ath11k alone keeps 4096 receive buffers (and as many monitor buffers) alive:
 * with 4096 blocks the list was full after the receive ring was filled, and the next allocation failed
 * ("failed to configure rx_refill_buf_ring -12", 11-13). The Nothing Phone's board file has 16384. */
#define WS_BLOCKS        32768u
#define WS_BAR_BYTES     0x100000u               /* QCA6390 BAR0 (wifimhi: mask fff00004) */
#define WS_DEVICE_ID     0x1101u
#define WS_IRQ_BASE      800                     /* any number: the vectors are polled */
#define WS_WIMG_MASK     0xffu                   /* VM_WIMG_MASK */
#define WS_WIMG_WCOMB    0x6u                    /* VM_WIMG_WCOMB on arm: not cacheable | coherent */
#define WS_LOG_LINES     1024u                   /* `wifilog N` hands them out from line N on, so a reader loses none */
#define WS_LOG_CHARS     160u                    /* the network side writes lines of up to 160 bytes */
#define WS_FW_NAMES      10u

struct ws_block { uint32_t at, bytes; uint32_t used; };

static struct {
	volatile uint32_t started;
	volatile int stage;               /* 1 link, 2 bar, 3..6 smmu, 7 arena, 8 cfg, 9 start called, 10 running, <0 failed there */
	int rc;                           /* what the failing call returned; nw_wifi_start's result at stage 9 */
	int step_rc;
	uint32_t steps;
	volatile uint32_t wake;           /* pong_wifi_wake(): a frame waits, step now */
	uint64_t traffic_at;              /* when the traffic counters were last logged, ms */
	int net, net_rc;                  /* the network side was started; what t970_wifi_net_up() returned */
	uint8_t *arena;                   /* CPU address of WS_IOVA */
	uint64_t arena_pa;
	uint32_t arena_bytes;
	uint64_t table_pa;
	uint32_t wimg;                    /* cache attribute of the window's first page as read back */
	uint8_t *bar;
	uint64_t bar_pa;
	uint32_t pcie_cap, msi_cap;
	uint32_t used, peak;
	struct ws_block blocks[WS_BLOCKS];
	uint32_t nblocks;
	char fw[WS_FW_NAMES][28];
	int8_t fw_rc[WS_FW_NAMES];
	uint32_t fw_n;
	char log[WS_LOG_LINES][WS_LOG_CHARS];
	uint32_t log_n;
	char stage_line[200];             /* the failing stage's own report */
	char mac_line[40];
} ws;

/* ---- lx_platform ----------------------------------------------------------------------------------------- */
static uint64_t
ws_now_ms(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ull;
}

static void
ws_log(int level, const char *line)
{
	char out[200];
	int n;

	if (level >= 7 || !line) {
		return;
	}
	{
		char *s = ws.log[ws.log_n % WS_LOG_LINES];
		size_t k;

		strlcpy(s, line, WS_LOG_CHARS);
		for (k = strlen(s); k && (s[k - 1] == '\n' || s[k - 1] == '\r'); ) {
			s[--k] = '\0';              /* the USB reply stays one line */
		}
	}
	ws.log_n++;
	n = snprintf(out, sizeof(out), "[PONG_WS] %d %s\n", level, line);
	if (n > 0) {
		pong_ramoops_diagnostic_write(out, n < (int)sizeof(out) ? n : (int)sizeof(out) - 1);
	}
}

/* The network side asks for the next step now (a frame to send), and logs through the same lines. */
void
pong_wifi_wake(void)
{
	__atomic_store_n(&ws.wake, 1, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&ws.wake);
}

void
native_wifi_logf(int level, const char *fmt, ...)
{
	char line[200];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	ws_log(level, line);
}

/*
 * The network stack's own counters, every ten seconds while en0 is up (11-14: the tablet re-asks the router's ARP
 * every second although a reply comes back each time, and Safari loads forever). The structures are globals of
 * in_arp.c, ip_input.c, tcp_input.c and udp_usrreq.c; read here as 32-bit words at the field positions of this XNU's
 * if_arp.h, ip_var.h, tcp_var.h and udp_var.h (all fields before those used are 32-bit, none conditional), so this
 * file needs none of the netinet headers. A function of its own, not inlined, so the worker's frame stays as it was.
 */
extern const volatile uint32_t arpstat[16];
extern const volatile uint32_t ipstat[49];
extern const volatile uint32_t tcpstat[40];
extern const volatile uint32_t udpstat[22];

static void __attribute__((noinline))
ws_net_counters(void)
{
	native_wifi_logf(6, "net arp req-out %u rep-in %u req-in %u rep-out %u in %u drop %u held %u purge %u tmo %u dup %u inuse %u ureq %u",
	    arpstat[0], arpstat[4], arpstat[3], arpstat[1], arpstat[5], arpstat[9], arpstat[15], arpstat[10], arpstat[11],
	    arpstat[12], arpstat[13], arpstat[14]);
	native_wifi_logf(6, "net ip in %u badsum %u short %u badlen %u deliv %u noproto %u out %u odrop %u noroute %u badaddr %u",
	    ipstat[0], ipstat[1], ipstat[2], ipstat[5], ipstat[14], ipstat[13], ipstat[15], ipstat[16], ipstat[22], ipstat[28]);
	native_wifi_logf(6, "net tcp try %u conn %u drop %u cdrop %u tmodrop %u rexmto %u snd %u resnd %u rcv %u inseq %u badsum %u dup %u",
	    tcpstat[0], tcpstat[2], tcpstat[3], tcpstat[4], tcpstat[9], tcpstat[10], tcpstat[15], tcpstat[18], tcpstat[25],
	    tcpstat[26], tcpstat[28], tcpstat[32]);
	native_wifi_logf(6, "net udp in %u hdr %u badsum %u noport %u noport-bcast %u fullsock %u out %u",
	    udpstat[0], udpstat[1], udpstat[2], udpstat[4], udpstat[5], udpstat[6], udpstat[9]);
	/* the station's own receive drops by reason and transmit results by length (build-pong-ath11k.py edit 7) */
	{
		static char line[160];

		for (int which = 0; which < 3; which++) {
			line[0] = '\0';
			nw_wifi_t970_rx_stats(line, (int)sizeof(line), which);
			ws_log(6, line);
		}
	}
}

static void
ws_poll(void)
{
}

static void
ws_sleep_ms(unsigned int ms)
{
	delay_for_interval(ms ? ms : 1, 1000000u);
}

/* The module calls this when it cannot go on. The thread parks; iPadOS keeps running, the window stays mapped. */
static void
ws_halt(void)
{
	ws_log(3, "halt: the module stopped the worker");
	ws.stage = -10;
	for (;;) {
		delay_for_interval(1000, 1000000u);
	}
}

static void *
ws_alloc(size_t n)
{
	uint8_t *p;

	if (!n || n > (64u << 20)) {
		return NULL;
	}
	p = kalloc_data(n + 16, Z_WAITOK | Z_ZERO);
	if (!p) {
		return NULL;
	}
	*(uint64_t *)(void *)p = (uint64_t)n + 16;
	return p + 16;
}

static void
ws_free(void *p)
{
	if (p) {
		uint8_t *b = (uint8_t *)p - 16;

		kfree_data(b, (vm_size_t)*(uint64_t *)(void *)b);
	}
}

/* First fit over a sorted list of blocks; 64-byte alignment, a power of two from 4 KiB up (the module's rings and
 * the BHI image want naturally aligned bus addresses). Offsets count from WS_HEAD. Only the worker calls these. */
static void *
ws_dma_alloc(size_t n, uint64_t *bus)
{
	uint32_t align = 64;

	if (!bus || !n || !ws.arena || n > ws.arena_bytes - WS_HEAD) {
		return NULL;
	}
	n = (n + 63) & ~(size_t)63;
	if (n >= 4096) {
		n = (n + 4095) & ~(size_t)4095;
		for (align = 4096; align < n; align <<= 1) {
		}
	}
	for (uint32_t i = 0; i < ws.nblocks; i++) {
		const struct ws_block b = ws.blocks[i];
		const uint64_t addr = WS_IOVA + WS_HEAD + b.at;
		const uint32_t pad = (uint32_t)((0 - addr) & (align - 1));
		uint32_t extra, at = i;
		uint8_t *p;

		if (b.used || n > b.bytes || pad > b.bytes - (uint32_t)n) {
			continue;
		}
		extra = (pad ? 1u : 0u) + (b.bytes > pad + (uint32_t)n ? 1u : 0u);
		if (ws.nblocks + extra > WS_BLOCKS) {
			return NULL;
		}
		if (extra) {
			memmove(&ws.blocks[i + extra], &ws.blocks[i], (ws.nblocks - i) * sizeof(struct ws_block));
			ws.nblocks += extra;
		}
		if (pad) {
			ws.blocks[at++] = (struct ws_block){ b.at, pad, 0 };
		}
		ws.blocks[at] = (struct ws_block){ b.at + pad, (uint32_t)n, 1 };
		if (b.bytes > pad + (uint32_t)n) {
			ws.blocks[at + 1] = (struct ws_block){ b.at + pad + (uint32_t)n, b.bytes - pad - (uint32_t)n, 0 };
		}
		*bus = addr + pad;
		p = ws.arena + WS_HEAD + b.at + pad;
		bzero(p, n);
		ws.used += (uint32_t)n;
		if (ws.used > ws.peak) {
			ws.peak = ws.used;
		}
		return p;
	}
	return NULL;
}

static void
ws_dma_free(__unused size_t n, void *p, __unused uint64_t bus)
{
	const uintptr_t off = (uintptr_t)p - (uintptr_t)(ws.arena + WS_HEAD);

	for (uint32_t i = 0; i < ws.nblocks; i++) {
		if (ws.blocks[i].at != off || !ws.blocks[i].used) {
			continue;
		}
		ws.blocks[i].used = 0;
		ws.used -= ws.blocks[i].bytes;
		if (i + 1 < ws.nblocks && !ws.blocks[i + 1].used) {
			ws.blocks[i].bytes += ws.blocks[i + 1].bytes;
			memmove(&ws.blocks[i + 1], &ws.blocks[i + 2], (ws.nblocks - i - 2) * sizeof(struct ws_block));
			ws.nblocks--;
		}
		if (i && !ws.blocks[i - 1].used) {
			ws.blocks[i - 1].bytes += ws.blocks[i].bytes;
			memmove(&ws.blocks[i], &ws.blocks[i + 1], (ws.nblocks - i - 1) * sizeof(struct ws_block));
			ws.nblocks--;
		}
		return;
	}
}

/* Bus address of memory that lies in the window; 0 for anything else (the module then fails that request). */
static uint64_t
ws_dma_map(void *p, size_t n, __unused int dir)
{
	const uintptr_t off = (uintptr_t)p - (uintptr_t)ws.arena;

	return ws.arena && off >= WS_HEAD && off < ws.arena_bytes && n <= ws.arena_bytes - off ? WS_IOVA + off : 0;
}

static void
ws_dma_sync(__unused uint64_t bus, __unused size_t n, __unused int dir)
{
	__asm__ volatile ("dsb sy" ::: "memory");       /* write-combining pages: nothing is cached */
}

/* Firmware by the last path component, from the USB `fwput` slots. ath11k asks for amss.bin; this tablet's file is
 * amss20.bin (QCA6390 hw2.0 as Samsung ships it). wlan_mac.bin is made here: one line with a locally administered
 * address (ponytail: the same address on every tablet; derive it from the serial number once two of them meet). */
static int
ws_fw_get(const char *path, const uint8_t **data, size_t *size)
{
	static const char mac[] = "Intf0MacAddress=02A1970C6390\n";
	const char *name = path;
	uint32_t len = 0;
	int rc;

	if (!path || !data || !size) {
		return -1;
	}
	for (const char *p = path; *p; p++) {
		if (*p == '/') {
			name = p + 1;
		}
	}
	if (strcmp(name, "wlan_mac.bin") == 0) {
		*data = (const uint8_t *)mac;
		*size = sizeof(mac) - 1;
		rc = 0;
	} else {
		const char *want = strcmp(name, "amss.bin") == 0 ? "amss20.bin" : name;

		/* an image uploaded in this boot (fwput) first, else the copy saved on the Data volume (pong_wifi_tools.c) */
		rc = pong_fw_lookup(want, data, &len);
		if (rc != 0 || !*data || !len) {
			rc = pong_fw_store_lookup(want, data, &len);
		}
		if (rc == 0 && *data && len) {
			*size = len;
		} else {
			rc = rc ? rc : -1;
		}
	}
	if (ws.fw_n < WS_FW_NAMES) {
		strlcpy(ws.fw[ws.fw_n], name, sizeof(ws.fw[0]));
		ws.fw_rc[ws.fw_n] = (int8_t)(rc ? -1 : 0);
		ws.fw_n++;
	}
	return rc;
}

/* ---- nw_board -------------------------------------------------------------------------------------------- */
/* Offsets with bit 31 set are inside the PCI Express capability. */
static int
ws_cfg_read(int o, int n, uint32_t *v)
{
	unsigned int off = (unsigned int)o;
	volatile void *p;

	if (off & 0x80000000u) {
		off = (off & 0x7fffffffu) + ws.pcie_cap;
	}
	if (!v || (n != 1 && n != 2 && n != 4) || off > 4096u - (unsigned int)n || (off & ((unsigned int)n - 1u))) {
		return -1;
	}
	p = pong_wifi_ep_cfg(off);
	if (!p) {
		return -1;
	}
	*v = n == 1 ? *(volatile uint8_t *)p : n == 2 ? *(volatile uint16_t *)p : *(volatile uint32_t *)p;
	return 0;
}

static int
ws_cfg_write(int o, int n, uint32_t v)
{
	unsigned int off = (unsigned int)o;
	volatile void *p;

	if (off & 0x80000000u) {
		off = (off & 0x7fffffffu) + ws.pcie_cap;
	}
	if ((n != 1 && n != 2 && n != 4) || off > 4096u - (unsigned int)n || (off & ((unsigned int)n - 1u))) {
		return -1;
	}
	p = pong_wifi_ep_cfg(off);
	if (!p) {
		return -1;
	}
	if (n == 1) {
		*(volatile uint8_t *)p = (uint8_t)v;
	} else if (n == 2) {
		*(volatile uint16_t *)p = (uint16_t)v;
	} else {
		*(volatile uint32_t *)p = v;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

static int
ws_msi_target(uint32_t *lo, uint32_t *hi, uint32_t *data)
{
	if (!ws.arena || !lo || !hi || !data) {
		return -1;
	}
	*lo = (uint32_t)(WS_IOVA + 0x40);               /* inside the page that is never handed out */
	*hi = 0;
	*data = 0;
	return 0;
}

static void *
ws_map_phys(uint64_t pa, size_t n)
{
	return ws.bar && pa >= ws.bar_pa && pa < ws.bar_pa + WS_BAR_BYTES && n <= ws.bar_pa + WS_BAR_BYTES - pa ?
	       ws.bar + (pa - ws.bar_pa) : NULL;
}

/* ---- the DMA window -------------------------------------------------------------------------------------- */
static bool
ws_window(void)
{
	IOPhysicalAddress tpa = 0;
	uint64_t *t;
	uint8_t *va = NULL;
	uint32_t bytes;

	/* Wired kernel memory, contiguous for the CPU only: the endpoint needs contiguous bus addresses, and the
	 * table gives it those page by page (as the Nothing Phone's board file; one block of 64 MiB below 4 GiB,
	 * which is what IOMallocContiguous would have to find, is not a safe bet minutes after boot). */
	for (bytes = WS_ARENA_MAX; bytes >= WS_ARENA_MIN; bytes >>= 1) {
		va = kalloc_data(bytes, Z_WAITOK | Z_ZERO);
		if (va) {
			break;
		}
	}
	if (!va || ((uintptr_t)va & (PAGE_SIZE - 1))) {
		return false;
	}
	t = IOMallocContiguous(WS_TABLE_BYTES, 0x4000, &tpa);
	if (!t || !tpa || (tpa & 0xfffu) || tpa + WS_TABLE_BYTES > (1ull << 36)) {
		return false;
	}
	bzero(t, WS_TABLE_BYTES);
	t[(WS_IOVA >> 30) & 3u] = (tpa + 4096) | 3;
	for (uint32_t k = 0; k < bytes >> 21; k++) {
		t[512 + (((WS_IOVA >> 21) + k) & 511u)] = (tpa + 8192 + 4096ull * k) | 3;
	}
	/* The zeroes go to DRAM first; then each kernel page gets its 4 KiB entries and becomes write-combining for
	 * every mapping the kernel has of it. The table stays cached: it is written once and cleaned below. */
	for (uintptr_t p = (uintptr_t)va; p < (uintptr_t)va + bytes; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (uint32_t off = 0; off < bytes; off += (uint32_t)PAGE_SIZE) {
		const uint64_t pa = kvtophys((vm_offset_t)(va + off));
		const ppnum_t pn = (ppnum_t)atop_64(pa);

		if (!pa || (pa & (PAGE_SIZE - 1)) || pa + PAGE_SIZE > (1ull << 36) || !pmap_valid_page(pn)) {
			return false;
		}
		for (uint32_t sub = 0; sub < (uint32_t)PAGE_SIZE; sub += 4096) {
			t[1024 + (off + sub) / 4096] = ((pa + sub) & 0x0000fffffffff000ull) | WS_LEAF;
		}
		pmap_set_cache_attributes(pn, WS_WIMG_WCOMB);
		if (off == 0) {
			ws.arena_pa = pa;
		}
		ws.wimg = pmap_cache_attributes(pn) & WS_WIMG_MASK;   /* the last page's, after all were set */
		if (ws.wimg != WS_WIMG_WCOMB) {
			return false;
		}
	}
	for (uintptr_t p = (uintptr_t)t; p < (uintptr_t)t + WS_TABLE_BYTES; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	ws.arena = va;
	ws.arena_bytes = bytes;
	ws.table_pa = tpa;
	ws.blocks[0] = (struct ws_block){ 0, bytes - WS_HEAD, 0 };
	ws.nblocks = 1;
	return true;
}

/* The endpoint's capability list: MSI (5) and PCI Express (0x10). */
static bool
ws_caps(void)
{
	uint32_t v = 0, ptr = 0;

	if (ws_cfg_read(0x04, 4, &v) || !(v & (1u << 20)) || ws_cfg_read(0x34, 1, &ptr)) {
		return false;
	}
	for (unsigned int guard = 0; guard < 48 && ptr >= 0x40 && ptr < 0x100; guard++) {
		ptr &= ~3u;
		if (ws_cfg_read((int)ptr, 2, &v)) {
			return false;
		}
		if ((v & 0xffu) == 0x05u) {
			ws.msi_cap = ptr;
		} else if ((v & 0xffu) == 0x10u) {
			ws.pcie_cap = ptr;
		}
		ptr = (v >> 8) & 0xffu;
	}
	return ws.msi_cap && ws.pcie_cap;
}

/* ---- the worker ------------------------------------------------------------------------------------------ */
#define WS_STAGE(n, call)                                         \
	do {                                                      \
		ws.stage = (n);                                   \
		ws.rc = (call);                                   \
		if (ws.rc) {                                      \
			ws.stage = -(n);                          \
			return;                                   \
		}                                                 \
	} while (0)

static const struct lx_platform ws_platform = {
	ws_now_ms, ws_sleep_ms, ws_poll, ws_log, ws_halt, ws_alloc, ws_free,
	ws_dma_alloc, ws_dma_free, ws_dma_map, ws_dma_sync, ws_fw_get,
};
static struct nw_board ws_board;

static void
ws_run(void)
{
	uint32_t v = 0;

	/* pmsg marks before each stage (11-19 half100m: a stop around the start with nothing in pstore to say where) */
	ws_log(6, "w1a w1a link");
	WS_STAGE(1, pong_wifi_link_up(ws.stage_line, sizeof(ws.stage_line)));
	delay_for_interval(3000, 1000000u);             /* as the hand-driven runs: `wifimhi` 3 s after `wifiup` */
	ws_log(6, "w2a w2a mhi");
	WS_STAGE(2, pong_wifi_mhi_read(ws.stage_line, sizeof(ws.stage_line)));
	ws_log(6, "w3a w3a smmu");
	WS_STAGE(3, pong_wifi_stage3b(ws.stage_line, sizeof(ws.stage_line), 0));
	WS_STAGE(4, pong_wifi_stage3b(ws.stage_line, sizeof(ws.stage_line), 1));
	ws_log(6, "w7a w7a window");
	WS_STAGE(7, ws_window() ? 0 : -1);
	pong_wifi_stack_table(ws.table_pa);             /* `wifis3b bank` loads this table instead of its own */
	ws_log(6, "w5a w5a bank");
	WS_STAGE(5, pong_wifi_stage3b(ws.stage_line, sizeof(ws.stage_line), 2));
	WS_STAGE(6, pong_wifi_stage3b(ws.stage_line, sizeof(ws.stage_line), 3));
	ws.stage_line[0] = '\0';

	/*
	 * Marks between the steps (11-17 half95f1: the tablet stopped answering after `s3b w3`, no line of this part in
	 * pmsg). Short lines with the step twice, so a few flipped bits still leave it readable. They go through ws_log,
	 * so `wifilog` has them too. pong_wifi_ep_cfg() refuses config space without the link (pong_wifi_link.c).
	 */
	ws_log(6, "w8a w8a cfg");
	ws.stage = 8;
	if (ws_cfg_read(0x10, 4, &v) || !(v & ~0xfu) || !ws_caps()) {
		ws.stage = -8;
		ws_log(3, "w8x w8x no bar or caps");
		return;
	}
	ws.bar_pa = v & ~0xfu;
	native_wifi_logf(6, "w8b w8b bar %llx msi %x pcie %x", (unsigned long long)ws.bar_pa, ws.msi_cap, ws.pcie_cap);
	{
		const vm_offset_t bar = ml_io_map((vm_offset_t)ws.bar_pa, WS_BAR_BYTES);

		ws.bar = (uint8_t *)bar;
	}
	ws_log(6, ws.bar ? "w8c w8c mapped" : "w8x w8x map failed");
	if (!ws.bar || ws_cfg_write(0x04, 2, 0x6)) {    /* memory decoding and bus mastering, from here on untouched */
		ws.stage = -8;
		ws_log(3, "w8x w8x command");
		return;
	}
	v = 0;
	(void)ws_cfg_read(0x04, 4, &v);
	native_wifi_logf(6, "w8d w8d command %x", v);
	ws_board = (struct nw_board){
		.bar = ws.bar, .bar_len = WS_BAR_BYTES, .device_id = WS_DEVICE_ID, .msi_cap = (uint16_t)ws.msi_cap,
		.irq_base = WS_IRQ_BASE, .cfg_read = ws_cfg_read, .cfg_write = ws_cfg_write,
		.msi_target = ws_msi_target, .map_phys = ws_map_phys,
	};
	WS_STAGE(11, t970_wifi_net_prepare());         /* the station events get their handlers before the start */
	if (!pong_wifi_link_ok(ws.stage_line, sizeof(ws.stage_line))) {   /* the module reads BAR0 from its first steps */
		ws.stage = -9;
		ws_log(3, ws.stage_line);
		return;
	}
	ws_log(6, "w9a w9a start");                    /* next: the module's own lines, `pci: device control` first */
	WS_STAGE(9, nw_wifi_start(&ws_platform, &ws_board));
	ws_log(6, "w9b w9b started");
	ws.stage = 10;
	for (;;) {
		/*
		 * The step touches BAR0; with the link or its power gone that read is never answered and stalls the bus: a
		 * whole-tablet hang without panic (11-17 half98m, during ARP traffic after joining). Checked first on the root
		 * port's own registers; on a loss the worker logs what it saw and parks, the tablet keeps running.
		 */
		if (!pong_wifi_link_ok(ws.stage_line, sizeof(ws.stage_line))) {
			ws.stage = -12;
			ws_log(3, ws.stage_line);
			for (;;) {
				delay_for_interval(1000, 1000000u);
			}
		}
		const int busy = nw_wifi_step();

		ws.steps++;
		ws.step_rc = busy;
		if (!ws.net && busy >= 0) {
			/* The station is up and has a unicast hardware address: publish en0 once, then ask for a scan. */
			struct nw_wifi_status st;

			bzero(&st, sizeof(st));
			nw_wifi_status_get(&st);
			if (st.channels && st.state != 0 && nw_wifi_stats.stage >= 4 && !nw_wifi_stats.last_err && !(st.mac[0] & 1) &&
			    (st.mac[0] | st.mac[1] | st.mac[2] | st.mac[3] | st.mac[4] | st.mac[5])) {
				ws.net = 1;
				ws.net_rc = t970_wifi_net_up(st.mac);
				ws_log(6, ws.net_rc ? "the network side did not start" : "station ready: en0 published, first scan asked");
				if (!ws.net_rc) {
					(void)nw_wifi_scan(NULL, 0);
				}
			}
		}
		if (ws.net && !ws.net_rc && ws_now_ms() - ws.traffic_at >= 60000) {
			/* every minute: en0's address, packets in and out, what the stack took and refused. It was every ten
			 * seconds, and these lines pushed a failed network switch (11-16) out of the 1024-line log before it was
			 * read; `wifistat` has the live counters. */
			ws.traffic_at = ws_now_ms();
			pong_wifi_net_traffic();
			ws_net_counters();
		}
		if (busy < 0) {
			delay_for_interval(100, 1000000u);
		} else {
			/*
			 * 1 ms while frames move, else 10 ms (40 with the screen off) unless the network side has something to
			 * send. The idle wait is one timed sleep that pong_wifi_wake() cuts short; it was ten 1 ms sleeps, a
			 * thousand wake-ups a second with nothing to do (power analysis 11-17). The step still runs every 10 ms.
			 */
			if (!__atomic_exchange_n(&ws.wake, 0, __ATOMIC_ACQ_REL)) {
				assert_wait_timeout((event_t)&ws.wake, THREAD_UNINT, busy ? 1 : pong_dark_idle() ? 40 : 10, 1000000u);
				if (__atomic_load_n(&ws.wake, __ATOMIC_ACQUIRE)) {
					thread_wakeup((event_t)&ws.wake);   /* set before the wait was armed: do not sleep the period out */
				}
				(void)thread_block(THREAD_CONTINUE_NULL);
				__atomic_store_n(&ws.wake, 0, __ATOMIC_RELEASE);
			}
		}
	}
}

static void
ws_thread(__unused void *arg, __unused wait_result_t wait_result)
{
	ws_run();
	ws_log(3, "worker stopped before the module ran");
	for (;;) {
		delay_for_interval(1000, 1000000u);
	}
}

/* what 1: `wifistack` (start once per boot; 3: `wifistack nwifi`, handshake frames as 802.11 frames), what 0: `wifistat`,
 * what 2: `wifilog` (the last lines), what 1000 + N: `wifilog N` (from line N on). */
int
pong_wifi_stack_usb(char *reply, size_t reply_cap, int what)
{
	struct nw_wifi_status st;
	int n;

	if (!reply || reply_cap < 64) {
		return -1;
	}
	if (what == 1 || what == 3) {
		thread_t th = THREAD_NULL;

		if (what == 3 && !ws.started) {
			nw_wifi_t970_eapol_eth = 0;     /* `wifistack nwifi` */
		}
		if (__atomic_exchange_n(&ws.started, 1, __ATOMIC_ACQ_REL)) {
			strlcpy(reply, "wifistack: already started in this boot\n", reply_cap);
			return 0;
		}
		if (kernel_thread_start((thread_continue_t)ws_thread, NULL, &th) != KERN_SUCCESS) {
			strlcpy(reply, "wifistack: no thread\n", reply_cap);
			return -1;
		}
		thread_deallocate(th);
		strlcpy(reply, "wifistack: started\n", reply_cap);
		return 0;
	}
	if (what == 2 || what >= 1000) {
		/* `wifilog` = the last eight lines; `wifilog N` = from line N on, as many as fit. The head says how many
		 * lines there are and where this answer starts, so a reader asks next for start + what it got. */
		const uint32_t total = ws.log_n;
		uint32_t from = what >= 1000 ? (uint32_t)(what - 1000) : total > 8 ? total - 8 : 0;

		if (total > WS_LOG_LINES && from < total - WS_LOG_LINES) {
			from = total - WS_LOG_LINES;    /* older lines are gone */
		}
		if (from > total) {
			from = total;
		}
		n = snprintf(reply, reply_cap, "wifilog: %u lines from %u", total, from);
		for (uint32_t i = from; i < total && n > 0 && (size_t)n + WS_LOG_CHARS + 4 < reply_cap; i++) {
			n += snprintf(reply + n, reply_cap - (size_t)n, " | %s", ws.log[i % WS_LOG_LINES]);
		}
		if (n > 0 && (size_t)n < reply_cap - 1) {
			reply[n] = '\n';
			reply[n + 1] = '\0';
		}
		return 0;
	}
	bzero(&st, sizeof(st));
	if (ws.stage >= 10) {
		nw_wifi_status_get(&st);
	}
	n = snprintf(reply, reply_cap,
	    "wifistat: st %d rc %d net %d/%d steps %u/%d win %uM pa %llx wimg %x used %u peak %u blk %u bar %llx cap %x/%x | "
	    "nw stage %u err %d scans %u frames %u beacons %u bss %u | sta %u ch %u mac %02x%02x%02x%02x%02x%02x | "
	    "where %llx/%llx/%llx/%llx",
	    ws.stage, ws.rc, ws.net, ws.net_rc, ws.steps, ws.step_rc, ws.arena_bytes >> 20, (unsigned long long)ws.arena_pa,
	    ws.wimg,
	    ws.used, ws.peak, ws.nblocks, (unsigned long long)ws.bar_pa, ws.msi_cap, ws.pcie_cap,
	    nw_wifi_stats.stage, nw_wifi_stats.last_err, nw_wifi_stats.scans, nw_wifi_stats.frames,
	    nw_wifi_stats.beacons, nw_wifi_stats.bss_seen, st.state, st.channels,
	    st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5],
	    (unsigned long long)nw_wifi_where[0], (unsigned long long)nw_wifi_where[1],
	    (unsigned long long)nw_wifi_where[2], (unsigned long long)nw_wifi_where[3]);
	if (n > 0 && (size_t)n < reply_cap) {
		char tx[120];

		tx[0] = '\0';
		if (ws.stage >= 10) {
			nw_wifi_tx_reasons(tx, (int)sizeof(tx));
		}
		n += snprintf(reply + n, reply_cap - (size_t)n, " | eapol %s tx %s | fw", nw_wifi_t970_eapol_eth ? "eth" : "nwifi", tx);
	}
	for (uint32_t i = 0; i < ws.fw_n && n > 0 && (size_t)n < reply_cap; i++) {
		n += snprintf(reply + n, reply_cap - (size_t)n, " %s:%d", ws.fw[i], ws.fw_rc[i]);
	}
	if (ws.stage_line[0] && n > 0 && (size_t)n < reply_cap) {
		n += snprintf(reply + n, reply_cap - (size_t)n, " | %s", ws.stage_line);
	}
	if (n > 0 && (size_t)n < reply_cap - 1 && reply[n - 1] != '\n') {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	return 0;
}
#endif /* PONG */
