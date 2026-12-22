/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * SM-T970 (SM8250) PCIe0 power-up and link training to the QCA6390, up to reading the
 * endpoint's vendor/device ID from config space. Runs only when the USB command `wifiup` asks.
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/T970WifiProbe.cpp bringUp() steps 10..17 (rails, pins, GDSC, clocks, PARF, PHY,
 *   LTSSM, iATU config read) and the PERST#/WLAN_EN power-down at the end of wifiThread();
 *   package/T970Rpmh.inc (command DB lookup, one ACTIVE request on APPS RSC DRV2).
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 * Cross-checked against Linux gcc-sm8250.c / pinctrl-sm8250.c and the stock T970 DTS.
 *
 * Nothing here runs at boot. Entry points (to be called from a pong_usb_ctl.c command):
 *   int pong_wifi_link_up(char *reply, size_t reply_len);    0 = endpoint ID read
 *   int pong_wifi_link_down(char *reply, size_t reply_len);  PERST# low, then WLAN_EN low
 * Step numbers follow rui's `st` field so a reply can be put next to their boot-log row:
 *   1 mapped, 2 surveyed, 10 rails, 11 pins, 12 GDSC, 13 clocks, 14 PARF+PHY, 15 root port,
 *   16 link, 17 endpoint ID. A negative step is the step that failed; `why` names the check.
 * Before each step a short "[PONG_WIFI] L<step>" line goes to pmsg, so a silent SoC reset
 * still shows which step it happened in.
 *
 * Not done here on purpose: the PARF BDF->SID table, root-port bus mastering,
 * BAR assignment, MSI, SMMU. The endpoint cannot do DMA after this.
 */
#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <IOKit/IOLib.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void *IOMallocContiguous(vm_size_t size, vm_size_t alignment, IOPhysicalAddress *physicalAddress);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern uint64_t mach_absolute_time(void);

int pong_wifi_link_up(char *reply, size_t reply_len);
int pong_wifi_link_down(char *reply, size_t reply_len);
int pong_wifi_mhi_read(char *reply, size_t reply_len);
int pong_wifi_stage3a(char *reply, size_t reply_len, int banks);
int pong_wifi_stage3b(char *reply, size_t reply_len, int what);
int pong_wifi_stage3c(char *reply, size_t reply_len, int what);
int pong_wifi_stage3d(char *reply, size_t reply_len, int what);
int pong_wifi_stage4(char *reply, size_t reply_len, int what);

/* ---- tuning knobs ------------------------------------------------------------------------- */
#define WL_LINK_GEN        1u      /* LNKCTL2 target speed; stock DTS qcom,target-link-speed = 1 */
#define WL_LINK_MS         1000u   /* LTSSM wait (rui: 1000 x 1 ms; their link came up in 13 ms) */
#define WL_WLAN_OFF_MS     150u    /* WLAN_EN low before power-up (rui: cnss >= 100 ms) */
#define WL_WLAN_ON_MS      60u     /* WLAN_EN high -> chip ready */
#define WL_PERST_MS        100u    /* PERST# low after the PHY is ready */

/* ---- addresses ---------------------------------------------------------------------------- */
#define WL_PAGE            0x4000UL          /* one small window per register page, as the survey */

#define GCC                0x00100000UL
#define GCC_VOTE           (GCC + 0x52008)   /* APCS branch votes */
#define GCC_VOTE_BITS      0x3fu             /* 0 slv_axi 1 mstr_axi 2 cfg_ahb 3 aux 4 pipe 5 slv_q2a */
#define GCC_PCIE0_BCR      (GCC + 0x6b000)
#define GCC_PCIE0_GDSCR    (GCC + 0x6b004)
#define GCC_PCIE0_AUX_CMD  (GCC + 0x6b038)
#define GCC_PCIE0_AUX_CFG  (GCC + 0x6b03c)
#define GCC_PCIE0_PHY_BCR  (GCC + 0x6c01c)
#define GCC_REFGEN_CMD     (GCC + 0x6f014)
#define GCC_REFGEN_CFG     (GCC + 0x6f018)

/* halt bit (31) of: slv_axi, mstr_axi, cfg_ahb, aux, slv_q2a, pipe, refgen, aggre_noc_tbu, ddrss_sf_tbu */
static const uint32_t wl_branch[] = { 0x6b014, 0x6b01c, 0x6b024, 0x6b028, 0x6b010, 0x6b02c, 0x6f02c, 0x9000c, 0x8d058 };
#define WL_NBRANCH         (sizeof(wl_branch) / sizeof(wl_branch[0]))
#define WL_HALT_PARF       (0x0fu | 1u << 6) /* needed before PARF/PHY are touched (rui: 0xf; refgen added) */
#define WL_HALT_DBI        (1u << 4 | 1u << 5) /* slv_q2a and pipe: needed before DBI/iATU/config */
/* branches with their own enable bit 0: pcie0_phy_refgen, aggre_noc_pcie_tbu, ddrss_pcie_sf_tbu, pcie_wifi_clkref_en */
static const uint32_t wl_direct[] = { 0x6f02c, 0x9000c, 0x8d058, 0x8c004 };

/* TLMM: config at +0, in/out at +4 (in bit 0, out bit 1). GPIO 79/80 are on the north tile,
 * 90 on the south tile (pinctrl-sm8250.c, measured by the survey). A wrong tile resets the SoC.
 * Only these three pins are ever written. */
#define TLMM_NORTH         0x0f900000UL
#define TLMM_SOUTH         0x0f500000UL
#define PIN_PERST          (TLMM_NORTH + 79 * 0x1000UL)
#define PIN_CLKREQ         (TLMM_NORTH + 80 * 0x1000UL)
#define PIN_WLAN_EN        (TLMM_SOUTH + 90 * 0x1000UL)
/* config: pull bits 0-1 (1 down, 3 up), function 2-5, drive (mA / 2 - 1) 6-8, output enable bit 9 */
#define CFG_PERST          (1u | 1u << 9)             /* gpio, pull-down, 2 mA, output */
#define CFG_CLKREQ         (3u | 1u << 2)             /* function 1 = pci_e0, pull-up, 2 mA */
#define CFG_WLAN_EN        (3u | 7u << 6 | 1u << 9)   /* gpio, pull-up, 16 mA, output */

#define PARF               0x01c00000UL
#define PHY                0x01c06000UL
#define DBI                0x60000000UL
#define ATU                0x60001000UL
#define CFGSPACE           0x60100000UL
#define PARF_SYS_CTRL      (PARF + 0x000)
#define PARF_PM_CTRL       (PARF + 0x020)
#define PARF_PHY_CTRL      (PARF + 0x040)
#define PARF_MHI_CLK_RESET (PARF + 0x174)
#define PARF_AXI_HALT      (PARF + 0x1a8)
#define PARF_LTSSM         (PARF + 0x1b0)
#define PARF_DBI_BASE      (PARF + 0x350)
#define PARF_SLV_SPACE     (PARF + 0x358)
#define PARF_ATU_BASE      (PARF + 0x634)
#define PARF_DEVICE_TYPE   (PARF + 0x1000)
#define PHY_PCS_STATUS1    (PHY + 0x814)     /* bit 6 clear = ready (DTS qcom,phy-status-offset/bit) */
#define DBI_ID             (DBI + 0x000)
#define DBI_BUS            (DBI + 0x018)
#define DBI_LNKCTL         (DBI + 0x080)
#define DBI_LNKCTL2        (DBI + 0x0a0)
#define DBI_DEBUG0         (DBI + 0x728)     /* bits 5:0 LTSSM state, 0x11 = L0 */
#define DBI_DEBUG1         (DBI + 0x72c)     /* bit 4 link up */

/* RPMh: command DB the boot loader left, APPS RSC DRV2 (the one pong_fts.c already votes through) */
#define CMDDB              0x80860000UL
#define CMDDB_SIZE         0x20000UL
#define RSC                0x18220000UL
#define TCS_BASE           (RSC + 0xd00)
#define TCS_IRQ_STATUS     (TCS_BASE + 0x04)
#define TCS_IRQ_CLEAR      (TCS_BASE + 0x08)
#define TCS(n, reg)        (TCS_BASE + 0x2a0UL * (n) + (reg))
#define TCS_CMD_WAIT       0x10
#define TCS_CONTROL        0x14
#define TCS_STATUS         0x18              /* bit 0: idle */
#define TCS_CMD_ENABLE     0x1c
#define TCS_MSGID          0x30
#define TCS_ADDR           0x34
#define TCS_DATA           0x38
#define TCS_CMD_STATUS     0x3c              /* bit 8 issued, bit 16 completed */
#define AMC_ENABLE         (1u << 16)
#define AMC_TRIGGER        (1u << 24)
#define CMD_DONE           (1u << 8 | 1u << 16)

/* cnss rails of the stock DTS: io first, then the PMU inputs, then the antenna switch (rui's order) */
static const struct { const char *name; uint32_t mv; } wl_rail[] = {
	{ "smpa4", 1800 }, { "smpa6", 950 }, { "smpa5", 2040 }, { "smpc8", 1350 }, { "ldoc5", 1800 },
};
#define WL_NRAIL           (sizeof(wl_rail) / sizeof(wl_rail[0]))
#define WL_RAILS_NEEDED    0x0fu             /* ldoc5 (antenna switch) is voted but not required for a link */

/* qcom,phy-sequence of qcom,pcie@1c00000 in the stock DTS (99 entries, every delay 0): offset, value.
 * Starts with POWER_DOWN_CONTROL (0x840) = 3, ends with SW_RESET (0x800) = 0 and START (0x844) = 3. */
static const struct { uint16_t off; uint8_t val; } wl_phy_seq[] = {
	{0x840, 0x03}, {0x094, 0x08}, {0x154, 0x34}, {0x16c, 0x08}, {0x058, 0x0f}, {0x0a4, 0x42}, {0x110, 0x24}, {0x11c, 0x03}, {0x118, 0xb4},
	{0x10c, 0x02}, {0x1bc, 0x11}, {0x0bc, 0x82}, {0x0d4, 0x03}, {0x0d0, 0x55}, {0x0cc, 0x55}, {0x0b0, 0x1a}, {0x0ac, 0x0a}, {0x0c4, 0x68},
	{0x0e0, 0x02}, {0x0dc, 0xaa}, {0x0d8, 0xab}, {0x0b8, 0x34}, {0x0b4, 0x14}, {0x158, 0x01}, {0x074, 0x06}, {0x07c, 0x16}, {0x084, 0x36},
	{0x078, 0x06}, {0x080, 0x16}, {0x088, 0x36}, {0x1b0, 0x1e}, {0x1ac, 0xca}, {0x1b8, 0x18}, {0x1b4, 0xa2}, {0x050, 0x07}, {0x010, 0x01},
	{0x01c, 0x31}, {0x020, 0x01}, {0x024, 0xde}, {0x028, 0x07}, {0x030, 0x4c}, {0x034, 0x06}, {0x29c, 0x12}, {0x284, 0x35}, {0x23c, 0x11},
	{0x51c, 0x03}, {0x518, 0x1c}, {0x524, 0x1e}, {0x4e8, 0x00}, {0x4ec, 0x0e}, {0x4f0, 0x4a}, {0x4f4, 0x0f}, {0x5b4, 0x04}, {0x434, 0x7f},
	{0x444, 0x70}, {0x510, 0x17}, {0x4d4, 0x04}, {0x4d8, 0x07}, {0x598, 0xd4}, {0x59c, 0x54}, {0x5a0, 0xdb}, {0x5a4, 0x3b}, {0x5a8, 0x31},
	{0x584, 0x24}, {0x588, 0xe4}, {0x58c, 0xec}, {0x590, 0x3b}, {0x594, 0x36}, {0x570, 0x3f}, {0x574, 0x3f}, {0x578, 0xff}, {0x57c, 0x7f},
	{0x580, 0x14}, {0x4fc, 0x00}, {0x4f8, 0xc0}, {0x460, 0x30}, {0x464, 0x00}, {0x5bc, 0x0c}, {0x4dc, 0x1b}, {0x408, 0x0c}, {0x414, 0x03},
	{0x5b8, 0x30}, {0x9a4, 0x01}, {0xc90, 0x00}, {0xc40, 0x01}, {0xc48, 0x01}, {0xc50, 0x00}, {0xcb4, 0x33}, {0xcbc, 0x00}, {0xce0, 0x58},
	{0xca4, 0x0f}, {0x048, 0x90}, {0xc1c, 0xc1}, {0x988, 0x77}, {0x998, 0x0b}, {0x8dc, 0x0d}, {0x9ec, 0x12}, {0x800, 0x00}, {0x844, 0x03},
};
#define WL_NPHY            (sizeof(wl_phy_seq) / sizeof(wl_phy_seq[0]))

/* ---- state -------------------------------------------------------------------------------- */
struct wl {
	int step;                 /* last step completed, or -(step that failed) */
	const char *why;
	uint32_t rails, rail_rc;  /* bit i: wl_rail[i] voted; first failure: rail << 8 | vote << 4 | code
	                           * (vote 0 name not in the command DB, 1 voltage, 2 mode, 3 enable; code: wl_rpmh) */
	uint32_t gdsc, vote, rcg; /* rcg: bit 0 aux, bit 1 refgen update did not finish (reported only) */
	uint32_t halt0, halt1;    /* bit i: wl_branch[i] halted; before / latest */
	uint32_t pins;            /* in|out<<1 of PERST | CLKREQ << 8 | WLAN_EN << 16 */
	uint32_t pcs, polls;
	uint32_t rp, ltssm, lnk, dbg0, dbg1, ms;
	uint32_t ep, cls;
};

static struct { uint64_t pa; vm_offset_t va; } wl_page[32];
static vm_offset_t wl_cmddb;
static bool wl_is_up;             /* this file trained the link and has not taken it down since */
static volatile uint32_t wl_busy;

/* ---- small helpers ------------------------------------------------------------------------ */
static volatile uint32_t *
wl_ptr(uint64_t phys)
{
	uint64_t pa = phys & ~(uint64_t)(WL_PAGE - 1);
	unsigned i;

	for (i = 0; i < 32 && wl_page[i].va; i++) {
		if (wl_page[i].pa == pa) {
			return (volatile uint32_t *)(wl_page[i].va + (vm_offset_t)(phys - pa));
		}
	}
	if (i == 32) {
		return NULL;
	}
	vm_offset_t va = ml_io_map((vm_offset_t)pa, WL_PAGE);
	if (!va) {
		return NULL;
	}
	wl_page[i].pa = pa;
	wl_page[i].va = va;
	return (volatile uint32_t *)(va + (vm_offset_t)(phys - pa));
}

/* rd/wr are only used after wl_map() has mapped every page below. */
static inline uint32_t
rd(uint64_t phys)
{
	return *wl_ptr(phys);
}

static inline void
wr(uint64_t phys, uint32_t value)
{
	*wl_ptr(phys) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* Maps (does not touch) every register page this file uses. */
static bool
wl_map(void)
{
	static const uint64_t need[] = {
		GCC_VOTE, GCC_PCIE0_BCR, GCC_PCIE0_PHY_BCR, GCC_REFGEN_CMD, GCC + 0x8c004, GCC + 0x8d058, GCC + 0x9000c,
		PIN_PERST, PIN_CLKREQ, PIN_WLAN_EN, PARF, PARF_DEVICE_TYPE, PHY, DBI, ATU, CFGSPACE, RSC,
	};

	for (unsigned i = 0; i < sizeof(need) / sizeof(need[0]); i++) {
		if (!wl_ptr(need[i])) {
			return false;
		}
	}
	if (!wl_cmddb) {
		wl_cmddb = ml_io_map(CMDDB, CMDDB_SIZE);
	}
	return wl_cmddb != 0;
}

static uint64_t
wl_now_us(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

/* Spins: delay_for_interval() sleeps on a timer even for microseconds on this board (pong_fts.c). */
static void
wl_spin_us(uint32_t us)
{
	uint64_t end = wl_now_us() + us;

	while (wl_now_us() < end) {
	}
}

static void
wl_sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* Polls until (reg & mask) == want; at most tries x us. */
static bool
wl_wait(uint64_t phys, uint32_t mask, uint32_t want, unsigned tries, uint32_t us, uint32_t *used)
{
	unsigned i = 0;

	for (; i < tries && (rd(phys) & mask) != want; i++) {
		wl_spin_us(us);
	}
	if (used) {
		*used = i;
	}
	return (rd(phys) & mask) == want;
}

static void
wl_mark(int step)
{
	char line[24];
	int n = snprintf(line, sizeof(line), "[PONG_WIFI] L%d\n", step);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n);
	}
}

static uint32_t
wl_halt(void)
{
	uint32_t off = 0;

	for (unsigned i = 0; i < WL_NBRANCH; i++) {
		if (rd(GCC + wl_branch[i]) & (1u << 31)) {
			off |= 1u << i;
		}
	}
	return off;
}

/* Level first, then the config, then the level again (rui setPin). level < 0: config only. */
static void
wl_pin(uint64_t pin, uint32_t config, int level)
{
	if (level >= 0) {
		wr(pin + 4, level ? 2u : 0u);
	}
	wr(pin, config);
	if (level >= 0) {
		wr(pin + 4, level ? 2u : 0u);
	}
}

static uint32_t
wl_pins(void)
{
	return (rd(PIN_PERST + 4) & 3u) | (rd(PIN_CLKREQ + 4) & 3u) << 8 | (rd(PIN_WLAN_EN + 4) & 3u) << 16;
}

/* ---- RPMh --------------------------------------------------------------------------------- */
/*
 * VRM address of a regulator by its command DB name; 0 = bad DB or no such name.
 * Header: version 1, magic 0x0c0330db, 8 groups of 16 bytes from +8 (slave u16, entry offset u16
 * at +2, count u16 at +6); entries of 24 bytes at 0x90 + offset (8-byte name, address at +16).
 * The T970 DB lists smpa4/5/6 and smpc8 twice; the first match is used, as Linux does.
 * Read word by word through volatile accesses: no memcpy/memcmp on this mapping.
 */
static uint32_t
wl_cmddb_addr(const char *name)
{
	const volatile uint32_t *db = (const volatile uint32_t *)wl_cmddb;
	uint32_t key[2] = { 0, 0 };

	for (unsigned i = 0; i < 8 && name[i]; i++) {
		key[i / 4] |= (uint32_t)(uint8_t)name[i] << (8 * (i % 4));
	}
	if (db[0] != 1 || db[1] != 0x0c0330dbu) {
		return 0;
	}
	for (unsigned g = 0; g < 8; g++) {
		uint32_t h0 = db[(8 + g * 16) / 4], h1 = db[(8 + g * 16 + 4) / 4];
		uint32_t slave = h0 & 0xffff, offset = h0 >> 16, count = h1 >> 16;

		if (!slave) {
			break;
		}
		if ((offset & 3) || offset > CMDDB_SIZE - 0x90 || count > (CMDDB_SIZE - 0x90 - offset) / 24) {
			return 0;
		}
		for (uint32_t e = 0; e < count; e++) {
			uint32_t o = (0x90 + offset + e * 24) / 4;

			if (db[o] == key[0] && db[o + 1] == key[1]) {
				uint32_t address = db[o + 4];

				/* VRM is slave 4; the address carries the slave in bits 18:16 */
				if (slave != 4 || address > 0x7ffff || (address & 3) || ((address >> 16) & 7) != 4) {
					return 0;
				}
				return address;
			}
		}
	}
	return 0;
}

/*
 * One ACTIVE write on APPS RSC DRV2, TCS 0 or 1, waited for. 0 = done; 2 = no idle TCS;
 * 3 = no completion in 50 ms (the TCS is then left alone, as rui); 5 = completed with an error.
 * Completion is the TCS's IRQ status bit (cleared just before the trigger, so it cannot be a
 * stale one) with the TCS idle again; pong_fts.c's votes show that bit set on this kernel.
 */
static int
wl_rpmh(uint32_t address, uint32_t value)
{
	uint32_t ctl = 0, status;
	unsigned t, i;

	for (t = 0; t < 2; t++) {
		ctl = rd(TCS(t, TCS_CONTROL));
		if ((rd(TCS(t, TCS_STATUS)) & 1u) && !(ctl & AMC_TRIGGER) && rd(TCS(t, TCS_CMD_ENABLE)) == 0) {
			break;
		}
	}
	if (t == 2) {
		return 2;
	}
	ctl &= ~(AMC_ENABLE | AMC_TRIGGER);
	wr(TCS(t, TCS_CONTROL), ctl);
	wr(TCS_IRQ_CLEAR, 1u << t);
	wr(TCS(t, TCS_MSGID), 8u | 1u << 8 | 1u << 16);      /* 8-byte write, response wanted */
	wr(TCS(t, TCS_ADDR), address);
	wr(TCS(t, TCS_DATA), value);
	wr(TCS(t, TCS_CMD_WAIT), 1);
	wr(TCS(t, TCS_CMD_ENABLE), 1);
	wr(TCS(t, TCS_CONTROL), ctl | AMC_ENABLE);
	wr(TCS(t, TCS_CONTROL), ctl | AMC_ENABLE | AMC_TRIGGER);
	for (i = 0; i < 1000; i++) {
		if ((rd(TCS_IRQ_STATUS) & (1u << t)) && (rd(TCS(t, TCS_STATUS)) & 1u)) {
			break;
		}
		wl_spin_us(50);
	}
	if (i == 1000) {
		return 3;
	}
	status = rd(TCS(t, TCS_CMD_STATUS));
	/* trigger off before mode off (rui ClearAmcControl), then the slot is empty again */
	wr(TCS(t, TCS_CONTROL), ctl | AMC_ENABLE);
	wr(TCS(t, TCS_CONTROL), ctl);
	wr(TCS(t, TCS_CMD_ENABLE), 0);
	wr(TCS_IRQ_CLEAR, 1u << t);
	return (status & CMD_DONE) == CMD_DONE ? 0 : 5;
}

/* Voltage (word 0, mV), mode (word 8, 7 = HPM/PWM), enable (word 4) for every rail. */
static void
wl_rails(struct wl *w)
{
	static const struct { uint32_t word, value; } vote[3] = { { 0, 0 }, { 8, 7 }, { 4, 1 } };

	for (unsigned i = 0; i < WL_NRAIL; i++) {
		uint32_t address = wl_cmddb_addr(wl_rail[i].name);
		int rc = address ? 0 : 1;
		unsigned k = 0;
		{
			/* which vote was last before a stop: the RSC's other writers (haptic, slpi, fts) share these TCSes */
			char line[40];
			int n = snprintf(line, sizeof(line), "[PONG_WIFI] L10r%u L10r%u %s\n", i, i, wl_rail[i].name);

			if (n > 0) {
				pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
			}
		}

		for (; !rc && k < 3; k++) {
			rc = wl_rpmh(address + vote[k].word, k ? vote[k].value : wl_rail[i].mv);
		}
		if (rc) {
			if (!w->rail_rc) {
				w->rail_rc = i << 8 | k << 4 | (uint32_t)rc;
			}
			if (rc == 3) {
				return;         /* a request is still in flight: no further votes */
			}
			continue;
		}
		w->rails |= 1u << i;
		wl_sleep_ms(2);
	}
}

/*
 * The same votes for Bluetooth (bsd/dev/pong_bt.c `bthci`): the QCA6390's BT side runs from the PMU these rails feed
 * (stock DTS bt_qca6390; JeyKul gts7xl-mainline qca6390-pmu). Never released, as for Wi-Fi; repeating a vote is
 * idempotent. Maps only the RSC page and the command DB. Returns the voted rails (bit i = wl_rail[i]);
 * *rc = rail_rc of the first failure (see struct wl), 0xb5 = Wi-Fi is mid-command, 0xfa = a mapping failed.
 */
uint32_t pong_wcn_rails(uint32_t *rc);
uint32_t
pong_wcn_rails(uint32_t *rc)
{
	struct wl w = { 0 };

	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		*rc = 0xb5;
		return 0;
	}
	if (!wl_cmddb) {
		wl_cmddb = ml_io_map(CMDDB, CMDDB_SIZE);
	}
	if (!wl_ptr(RSC) || !wl_cmddb) {
		w.rail_rc = 0xfa;
	} else {
		wl_rails(&w);
	}
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	*rc = w.rail_rc;
	return w.rails;
}

/* ---- the sequence ------------------------------------------------------------------------- */
#define WL_FAIL(n, reason) do { w->step = -(n); w->why = (reason); return false; } while (0)

/* Steps 10..16: from everything off to L0. Safe to run again from any state: it power-cycles
 * the chip (WLAN_EN low) and resets the controller and PHY (BCRs) on the way. */
static bool
wl_train(struct wl *w)
{
	uint32_t polls = 0;

	wl_is_up = false;

	/* 10: rails. Prerequisite: the command DB and the RSC are mapped (step 1). */
	wl_mark(10);
	wl_rails(w);
	if ((w->rails & WL_RAILS_NEEDED) != WL_RAILS_NEEDED) {
		WL_FAIL(10, "rail");
	}
	wl_sleep_ms(5);
	w->step = 10;

	/* 11: PERST# low, CLKREQ# to pci_e0, WLAN_EN low then high. Prerequisite: rails voted. */
	wl_mark(11);
	wl_pin(PIN_PERST, CFG_PERST, 0);
	wl_pin(PIN_CLKREQ, CFG_CLKREQ, -1);
	wl_pin(PIN_WLAN_EN, CFG_WLAN_EN, 0);
	wl_sleep_ms(WL_WLAN_OFF_MS);
	wl_pin(PIN_WLAN_EN, CFG_WLAN_EN, 1);
	wl_sleep_ms(WL_WLAN_ON_MS);
	w->pins = wl_pins();
	if ((w->pins & 3u) != 0 || ((w->pins >> 16) & 3u) != 3u) {
		WL_FAIL(11, "pin-readback");    /* PERST must read low, WLAN_EN high (rui's final row: pins 30003) */
	}
	w->step = 11;

	/* 12: GDSC on: SW_COLLAPSE (bit 0) clear, wait for PWR_ON (bit 31). Survey: 0020f001 = off. */
	wl_mark(12);
	wr(GCC_PCIE0_GDSCR, rd(GCC_PCIE0_GDSCR) & ~1u);
	(void)wl_wait(GCC_PCIE0_GDSCR, 1u << 31, 1u << 31, 1000, 10, NULL);
	w->gdsc = rd(GCC_PCIE0_GDSCR);
	if (!(w->gdsc & (1u << 31))) {
		WL_FAIL(12, "gdsc");
	}
	w->step = 12;

	/* 13: clock sources, branch votes, direct branches, then both block resets.
	 * Prerequisite: GDSC on. The RCG update results are reported, the halt bits decide. */
	wl_mark(13);
	wr(GCC_PCIE0_AUX_CFG, 0);                       /* TCXO, divider bypass: 19.2 MHz */
	wr(GCC_PCIE0_AUX_CMD, rd(GCC_PCIE0_AUX_CMD) | 1u);
	wr(GCC_REFGEN_CFG, 1u << 8 | 11u);              /* GPLL0 main / 6: 100 MHz */
	wr(GCC_REFGEN_CMD, rd(GCC_REFGEN_CMD) | 1u);
	w->rcg = (wl_wait(GCC_PCIE0_AUX_CMD, 1u, 0, 100, 100, NULL) ? 0 : 1u) |
	    (wl_wait(GCC_REFGEN_CMD, 1u, 0, 100, 100, NULL) ? 0 : 2u);
	wr(GCC_VOTE, rd(GCC_VOTE) | GCC_VOTE_BITS);     /* shared register: only these six bits are set */
	for (unsigned i = 0; i < sizeof(wl_direct) / sizeof(wl_direct[0]); i++) {
		wr(GCC + wl_direct[i], rd(GCC + wl_direct[i]) | 1u);
	}
	for (unsigned i = 0; i < 50 && (wl_halt() & WL_HALT_PARF); i++) {
		wl_spin_us(100);
	}
	w->halt1 = wl_halt();
	w->vote = rd(GCC_VOTE);
	if (w->halt1 & WL_HALT_PARF) {
		WL_FAIL(13, "clk-halt");                    /* PARF/PHY would bus-error: stop before touching them */
	}
	wr(GCC_PCIE0_BCR, rd(GCC_PCIE0_BCR) | 1u);
	wl_spin_us(1000);
	wr(GCC_PCIE0_BCR, rd(GCC_PCIE0_BCR) & ~1u);
	wl_spin_us(1000);
	wr(GCC_PCIE0_PHY_BCR, rd(GCC_PCIE0_PHY_BCR) | 1u);
	wl_spin_us(1000);
	wr(GCC_PCIE0_PHY_BCR, rd(GCC_PCIE0_PHY_BCR) & ~1u);
	wl_spin_us(1000);
	w->step = 13;

	/* 14: PARF as a root complex, PHY table, PHY ready. Prerequisite: GDSC on, cfg_ahb/axi/aux/refgen running.
	 * First access to PARF and the PHY. */
	wl_mark(14);
	wr(PARF_DEVICE_TYPE, 4);                        /* root complex */
	wr(PARF_PHY_CTRL, rd(PARF_PHY_CTRL) & ~1u);     /* PHY out of power-down */
	wr(PARF_DBI_BASE, (uint32_t)DBI);
	wr(PARF_DBI_BASE + 4, 0);
	wr(PARF_ATU_BASE, (uint32_t)ATU);
	wr(PARF_ATU_BASE + 4, 0);
	wr(PARF_SLV_SPACE, 0);
	wr(PARF_SLV_SPACE + 4, 0x80000000u);
	wr(PARF_SYS_CTRL, rd(PARF_SYS_CTRL) & ~(1u << 29));
	wr(PARF_MHI_CLK_RESET, rd(PARF_MHI_CLK_RESET) | 1u << 4);
	wr(PARF_PM_CTRL, rd(PARF_PM_CTRL) & ~(1u << 5));
	wr(PARF_AXI_HALT, rd(PARF_AXI_HALT) | 1u << 31);
	for (unsigned i = 0; i < WL_NPHY; i++) {
		wr(PHY + wl_phy_seq[i].off, wl_phy_seq[i].val);
	}
	wl_spin_us(1000);
	bool ready = wl_wait(PHY_PCS_STATUS1, 1u << 6, 0, 500, 100, &polls);
	w->pcs = rd(PHY_PCS_STATUS1) & 0xffffu;
	w->polls = polls;
	w->halt1 = wl_halt();
	if (!ready) {
		WL_FAIL(14, "phy-not-ready");
	}
	w->step = 14;

	/* 15: root port. Prerequisite: PHY ready and the slave/pipe clocks running (first DBI access). */
	wl_mark(15);
	for (unsigned i = 0; i < 100 && (wl_halt() & WL_HALT_DBI); i++) {
		wl_spin_us(100);
	}
	w->halt1 = wl_halt();
	if (w->halt1 & WL_HALT_DBI) {
		WL_FAIL(15, "pipe-clk-halt");
	}
	w->rp = rd(DBI_ID);
	if ((w->rp & 0xffffu) != 0x17cbu) {
		WL_FAIL(15, "rootport-id");                 /* rui read 010b17cb here */
	}
	wr(DBI_BUS, 0x00010100);                        /* primary 0, secondary 1, subordinate 1 */
	wr(DBI_LNKCTL2, (rd(DBI_LNKCTL2) & ~0xfu) | WL_LINK_GEN);
	w->step = 15;

	/* 16: PERST# low >= 100 ms with the PHY up, release, LTSSM enable, wait for L0. */
	wl_mark(16);
	wl_sleep_ms(WL_PERST_MS);
	wl_pin(PIN_PERST, CFG_PERST, 1);
	wl_spin_us(1000);
	wr(PARF_LTSSM, rd(PARF_LTSSM) | 1u << 8);
	uint64_t start = wl_now_us();
	bool up = false;
	for (unsigned i = 0; i < WL_LINK_MS && wl_now_us() - start < WL_LINK_MS * 1000ull; i++) {
		if ((rd(DBI_DEBUG1) & (1u << 4)) && (rd(DBI_DEBUG0) & 0x3fu) == 0x11u) {
			up = true;
			break;
		}
		wl_sleep_ms(1);
	}
	w->ms = (uint32_t)((wl_now_us() - start) / 1000);
	w->dbg0 = rd(DBI_DEBUG0);
	w->dbg1 = rd(DBI_DEBUG1);
	w->ltssm = rd(PARF_LTSSM);
	w->lnk = rd(DBI_LNKCTL);
	w->pins = wl_pins();
	if (!up) {
		WL_FAIL(16, "no-link");                     /* dbg0 bits 5:0 = the LTSSM state it stopped in */
	}
	w->step = 16;
	return true;
}

/* True when this file trained the link earlier and the hardware still shows it up.
 * PARF/DBI are read only after GDSC and the clocks are seen running. */
static bool
wl_alive(struct wl *w)
{
	if (!wl_is_up || !(rd(GCC_PCIE0_GDSCR) & (1u << 31)) || (wl_halt() & (WL_HALT_PARF | WL_HALT_DBI))) {
		return false;
	}
	w->ltssm = rd(PARF_LTSSM);
	w->dbg0 = rd(DBI_DEBUG0);
	w->dbg1 = rd(DBI_DEBUG1);
	if (!(w->ltssm & (1u << 8)) || !(w->dbg1 & (1u << 4)) || (w->dbg0 & 0x3fu) != 0x11u) {
		return false;
	}
	w->rp = rd(DBI_ID);
	w->lnk = rd(DBI_LNKCTL);
	w->halt1 = wl_halt();
	return true;
}

/* 17: outbound iATU region 0 = type 0 config accesses to bus 1, then the endpoint's ID.
 * Prerequisite: link up (a config read with no link does not come back cleanly). */
static bool
wl_endpoint(struct wl *w)
{
	wl_mark(17);
	if (!(rd(DBI_DEBUG1) & (1u << 4))) {
		WL_FAIL(17, "link-dropped");
	}
	wr(ATU + 0x08, (uint32_t)CFGSPACE);             /* base */
	wr(ATU + 0x0c, 0);
	wr(ATU + 0x10, (uint32_t)(CFGSPACE + 0xfffff)); /* limit */
	wr(ATU + 0x20, 0);
	wr(ATU + 0x14, 1u << 24);                       /* target: bus 1, device 0, function 0 */
	wr(ATU + 0x18, 0);
	wr(ATU + 0x00, 0x4);                            /* CFG0 */
	wr(ATU + 0x04, 1u << 31);                       /* enable */
	if (!wl_wait(ATU + 0x04, 1u << 31, 1u << 31, 5, 10, NULL)) {
		WL_FAIL(17, "iatu");
	}
	/* The chip had WLAN_EN high for >= 160 ms by now; a few bounded retries cover a late answer
	 * (all ones, or vendor 0001 = configuration retry status). */
	for (unsigned i = 0; i < 5; i++) {
		w->ep = rd(CFGSPACE);
		if (w->ep != 0xffffffffu && (w->ep & 0xffffu) != 0x0001u) {
			break;
		}
		wl_sleep_ms(10);
	}
	w->cls = rd(CFGSPACE + 8);
	if ((w->ep & 0xffffu) != 0x17cbu) {
		WL_FAIL(17, "ep-id");                       /* expected 110117cb (QCA6390) */
	}
	w->step = 17;
	wl_is_up = true;
	return true;
}

/* One line to pmsg and to the caller. Field order follows rui's "[t970 wifi] st .." row. */
static int
wl_report(const struct wl *w, const char *verb, char *reply, size_t reply_len)
{
	char line[400];
	int n = snprintf(line, sizeof(line),
	    "[PONG_WIFI] link %s st %d %s rails %x/%x gdsc %08x vote %x rcg %x halt %03x/%03x pins %x pcs %x/%u "
	    "rp %08x ltssm %x lnk %08x dbg %x/%x %ums ep %08x cls %08x\n",
	    verb, w->step, w->why ? w->why : "?", w->rails, w->rail_rc, w->gdsc, w->vote, w->rcg, w->halt0, w->halt1,
	    w->pins, w->pcs, w->polls, w->rp, w->ltssm, w->lnk, w->dbg0, w->dbg1, w->ms, w->ep, w->cls);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
	}
	if (reply && reply_len) {
		strlcpy(reply, line, reply_len);
	}
	return w->step < 0 ? w->step : 0;
}

/* ---- entry points ------------------------------------------------------------------------- */
int
pong_wifi_link_up(char *reply, size_t reply_len)
{
	struct wl w = { .step = 0, .why = "OK" };
	int rc;

	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] link busy\n", reply_len);
		}
		return -100;
	}
	/* 1: map everything (no register is touched). */
	wl_mark(1);
	if (!wl_map()) {
		w.step = -1;
		w.why = "map";
	} else {
		/* 2: the survey's read-only registers: GDSC, votes, halt bits, pins. */
		w.step = 1;
		w.vote = rd(GCC_VOTE);
		w.gdsc = rd(GCC_PCIE0_GDSCR);
		w.halt0 = w.halt1 = wl_halt();
		w.pins = wl_pins();
		w.step = 2;
		if (wl_alive(&w)) {
			w.why = "OK-already-up";    /* second call: only the ID is read again */
			(void)wl_endpoint(&w);
		} else if (wl_train(&w)) {
			(void)wl_endpoint(&w);
		}
		w.gdsc = rd(GCC_PCIE0_GDSCR);
	}
	rc = wl_report(&w, "up", reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * Holds the chip in reset: PERST# low, 10 ms, WLAN_EN low (the only power-down rui has).
 * GDSC, clocks and the RPMh votes stay as they are; pong_wifi_link_up() starts over from there.
 * Steps: 30 PERST# low, 31 WLAN_EN low.
 */
int
pong_wifi_link_down(char *reply, size_t reply_len)
{
	struct wl w = { .step = 0, .why = "OK" };
	int rc;

	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] link busy\n", reply_len);
		}
		return -100;
	}
	wl_mark(30);
	if (!wl_map()) {
		w.step = -1;
		w.why = "map";
	} else {
		wl_is_up = false;
		wl_pin(PIN_PERST, CFG_PERST, 0);
		w.step = 30;
		wl_sleep_ms(10);
		wl_pin(PIN_WLAN_EN, CFG_WLAN_EN, 0);
		w.pins = wl_pins();
		w.gdsc = rd(GCC_PCIE0_GDSCR);
		w.vote = rd(GCC_VOTE);
		w.halt0 = w.halt1 = wl_halt();
		if ((w.pins & 2u) || ((w.pins >> 16) & 2u)) {
			w.step = -31;
			w.why = "pin-readback";
		} else {
			w.step = 31;
		}
	}
	rc = wl_report(&w, "down", reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * Stage 2 of the SM-T970 Wi-Fi bring-up: with the PCIe0 link up
 * (USB command `wifiup`), give the QCA6390's BAR0 an address inside the pcie0 memory window, turn
 * on memory decoding ONLY, and READ the MHI/BHI registers the BAR starts with.
 * No DMA, no MSI, no SMMU, no firmware. The endpoint's bus mastering stays off; the root port gets
 * memory decoding and bus mastering, as the three reference ports set it before their first BAR read.
 *
 * It uses these pieces of the code above unchanged:
 *   rd(), wr(), wl_ptr(), wl_map(), wl_wait(), wl_alive(), WL_FAIL(), struct wl, wl_busy, WL_PAGE,
 *   PARF, DBI, ATU, CFGSPACE, DBI_LNKCTL, DBI_DEBUG0, DBI_DEBUG1, pong_ramoops_diagnostic_write().
 * wl_alive() is true only after a successful pong_wifi_link_up() in this boot, so the call order
 * is `wifiup` first; without it this stops at step 17 with "link-not-up" and touches nothing.
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/T970WifiProbe.cpp endpointProbe() (memory window, BAR0 sizing and assignment, the MHI
 *   and BHI register reads) and the field order of package/BootLog.c's "[t970 wifi ep]" row.
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 * Cross-checked against the stock T970 DTS (pcie0 `ranges`) and two other SM8250/SM8475 ports.
 *
 * Entry point (to be called from a pong_usb_ctl.c command, e.g. `wifimhi`):
 *   int pong_wifi_mhi_read(char *reply, size_t reply_len);   0 = all registers read
 * Steps (rui's `st` numbers where they exist: 18 window, 19 BAR + command, 20 registers read):
 *   1 mapped, 17 link/endpoint checked, 18 memory window, 19 BAR0 sized and assigned,
 *   20 endpoint memory decoding on, 21 MHI registers read, 22 BHI registers read.
 * A negative step is the step that failed; `why` names the check. Before each step a short
 * "[PONG_WIFI] M<step>" line goes to pmsg, so a silent SoC reset still shows the step.
 */


/* ---- tuning knob -------------------------------------------------------------------------- */
/* Root port Command bits set here: memory decoding and bus mastering, as rui (T970WifiProbe.cpp:387),
 * pong-wifi and the S20+ port set them before the first BAR read. The endpoint's own Command gets
 * Memory Space only (step 20), so the chip still cannot start a transfer. */
#define WM_RP_CMD          0x6u

/* ---- addresses ---------------------------------------------------------------------------- */
/* stock DTS qcom,pcie@1c00000 `ranges`, second entry: 32-bit memory, bus 0x60300000 = CPU 0x60300000, 0x3d00000 bytes */
#define WM_MEM_BASE        0x60300000UL
#define WM_MEM_SIZE        0x03d00000UL
#define WM_MEM_LAST        (WM_MEM_BASE + WM_MEM_SIZE - 1)
#define ATU_MEM            (ATU + 0x200)     /* outbound region 1 (region 0 is the config window) */
#define DBI_COMMAND        (DBI + 0x004)     /* root port */
#define DBI_CLASS          (DBI + 0x008)
#define DBI_MEM_WINDOW     (DBI + 0x020)     /* base [15:4], limit [31:20] */
#define EP_ID              (CFGSPACE + 0x00) /* endpoint, through the CFG0 window `wifiup` left */
#define EP_COMMAND         (CFGSPACE + 0x04) /* bit 1 memory space, bit 2 bus master */
#define EP_CLASS           (CFGSPACE + 0x08)
#define EP_BAR0            (CFGSPACE + 0x10)
#define EP_BAR1            (CFGSPACE + 0x14)
/* Read only, never written here: the BDF->SID table slot rui used (crc8 of 01 00 = 0x15) and the table's bypass register */
#define PARF_SID_SLOT      (PARF + 0x2000 + 4 * 0x15)
#define PARF_SID_CFG       (PARF + 0x2c00)

/* MHIREGLEN, MHIVER, MHICFG, BHIOFF, MHICTRL, MHISTATUS: offsets in BAR0 */
static const uint16_t wm_mhi_reg[6] = { 0x00, 0x08, 0x10, 0x28, 0x38, 0x48 };
#define WM_BHIOFF          3                 /* index of BHIOFF in wm_mhi_reg */
#define BHI_EXECENV        0x28              /* offsets from BHIOFF */
#define BHI_STATUS         0x2c
#define BHI_ERRCODE        0x30

struct wm {
	int step;                 /* last step completed, or -(step that failed) */
	const char *why;
	uint32_t ep;
	uint32_t cls0, cls1;      /* endpoint class/revision: on entry / after memory decoding is on */
	uint32_t rpcls;           /* the root port's own class/revision (control for the endpoint's) */
	uint32_t rpcmd, memwin;   /* root port Command/Status and memory window, read back */
	uint32_t mask, bar, cmd;  /* BAR0 sizing mask, BAR0 read back, endpoint Command/Status read back */
	uint32_t mhi[6];
	uint32_t ee, bhi_status, bhi_err;
	uint32_t sid, sidcfg;
};

static void
wm_mark(int step)
{
	char line[24];
	int n = snprintf(line, sizeof(line), "[PONG_WIFI] M%d\n", step);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n);
	}
}

/* Link up, in L0, data link layer active: the root port's own registers, no request on the wire.
 * A request sent with no link is not answered (rui T970WifiStack.cpp: it stalls the bus). */
static bool
wm_link(void)
{
	return (rd(DBI_DEBUG1) & (1u << 4)) && (rd(DBI_DEBUG0) & 0x3fu) == 0x11u && (rd(DBI_LNKCTL) & (1u << 29));
}

static bool
wm_run(struct wm *w)
{
	struct wl l = { .step = 0 };
	uint32_t cmd, saved, size, address, bhi;

	/* 17: prerequisites. wl_alive() reads GDSC and the clock halt bits before any PARF/DBI register. */
	wm_mark(17);
	if (!wl_alive(&l)) {
		WL_FAIL(17, "link-not-up");                 /* run `wifiup` first */
	}
	if (!wm_link()) {
		WL_FAIL(17, "dll-down");
	}
	if (!(rd(ATU + 0x04) & (1u << 31))) {
		WL_FAIL(17, "cfg-window");                  /* region 0 (CFG0 to bus 1) is not enabled */
	}
	w->sid = rd(PARF_SID_SLOT);
	w->sidcfg = rd(PARF_SID_CFG);
	w->rpcls = rd(DBI_CLASS);
	w->ep = rd(EP_ID);
	w->cls0 = rd(EP_CLASS);                         /* seconds after the link came up, not 14 ms */
	if ((w->ep & 0xffffu) != 0x17cbu) {
		WL_FAIL(17, "ep-id");
	}
	w->step = 17;

	/* A second call once the endpoint's bus mastering is on (stage 3c and later): the firmware is running, and
	 * steps 18-20 would turn memory decoding and bus mastering off, re-size BAR0 and leave bus mastering off.
	 * 11-13: after exactly that the firmware stayed in SBL past a complete BHIe transfer and went to SYS_ERR.
	 * From here the call only reads. */
	cmd = rd(EP_COMMAND);
	if (cmd & 0x4u) {
		w->rpcmd = rd(DBI_COMMAND);
		w->memwin = rd(DBI_MEM_WINDOW);
		w->mask = 0;
		w->bar = rd(EP_BAR0);
		w->cmd = cmd;
		w->cls1 = w->cls0;
		address = w->bar & ~0xfu;
		w->why = "OK read-only";
		goto mapped;
	}

	/* 18: outbound iATU region 1 = memory, identity, the whole DTS window; root port window and
	 * Memory Space. Prerequisite: DBI/iATU reachable (step 17). Nothing goes on the wire here. */
	wm_mark(18);
	wr(ATU_MEM + 0x08, (uint32_t)WM_MEM_BASE);      /* base */
	wr(ATU_MEM + 0x0c, 0);
	wr(ATU_MEM + 0x10, (uint32_t)WM_MEM_LAST);      /* limit */
	wr(ATU_MEM + 0x20, 0);
	wr(ATU_MEM + 0x14, (uint32_t)WM_MEM_BASE);      /* target: the same address on the bus */
	wr(ATU_MEM + 0x18, 0);
	wr(ATU_MEM + 0x00, 0x0);                        /* MEM */
	wr(ATU_MEM + 0x04, 1u << 31);                   /* enable */
	if (!wl_wait(ATU_MEM + 0x04, 1u << 31, 1u << 31, 5, 10, NULL)) {
		WL_FAIL(18, "iatu-mem");
	}
	wr(DBI_MEM_WINDOW, ((uint32_t)WM_MEM_LAST & 0xfff00000u) | ((uint32_t)(WM_MEM_BASE >> 16) & 0xfff0u));
	wr(DBI_COMMAND, (rd(DBI_COMMAND) & 0xffffu) | WM_RP_CMD);   /* status half written as 0: nothing cleared */
	w->memwin = rd(DBI_MEM_WINDOW);
	w->rpcmd = rd(DBI_COMMAND);
	if ((w->rpcmd & WM_RP_CMD) != WM_RP_CMD) {
		WL_FAIL(18, "rp-cmd");
	}
	w->step = 18;

	/* 19: BAR0 size and address. Prerequisite: link still up; the endpoint's memory decoding and
	 * bus mastering off while the BAR is changed (they are after a power cycle; a second call
	 * finds memory decoding on and turns it off first). Config writes only. */
	wm_mark(19);
	if (!wm_link()) {
		WL_FAIL(19, "link-dropped");
	}
	cmd = rd(EP_COMMAND);
	if (cmd & 0x6u) {
		wr(EP_COMMAND, cmd & 0xffffu & ~0x6u);
		if (rd(EP_COMMAND) & 0x6u) {
			WL_FAIL(19, "cmd-clear");
		}
	}
	saved = rd(EP_BAR0);
	wr(EP_BAR0, 0xffffffffu);
	w->mask = rd(EP_BAR0);
	wr(EP_BAR0, saved);
	if (w->mask == 0xffffffffu || (w->mask & 1u)) {
		WL_FAIL(19, "bar-mask");                    /* no answer, or an I/O BAR (rui read fff00004) */
	}
	size = ~(w->mask & ~0xfu) + 1;
	if (!(w->mask & ~0xfu) || size < WL_PAGE || size > WM_MEM_SIZE) {
		WL_FAIL(19, "bar-size");                    /* rui: 0x100000 */
	}
	address = (uint32_t)((WM_MEM_BASE + size - 1) & ~(uint64_t)(size - 1));   /* first aligned address of the window */
	if ((uint64_t)address + size - 1 > WM_MEM_LAST) {
		WL_FAIL(19, "bar-fit");
	}
	wr(EP_BAR0, address | (w->mask & 0xfu));
	if ((w->mask & 6u) == 4u) {
		wr(EP_BAR1, 0);                             /* 64-bit BAR: upper half */
	}
	w->bar = rd(EP_BAR0);
	if ((w->bar & ~0xfu) != address || ((w->mask & 6u) == 4u && rd(EP_BAR1) != 0)) {
		WL_FAIL(19, "bar-readback");
	}
	w->step = 19;

	/* 20: endpoint Command = Memory Space on, Bus Master off (rui sets both; this stage must not
	 * let the chip start a transfer). Prerequisite: BAR0 read back as written. */
	wm_mark(20);
	wr(EP_COMMAND, (rd(EP_COMMAND) & 0xffffu & ~0x4u) | 0x2u);
	w->cmd = rd(EP_COMMAND);
	if ((w->cmd & 0x6u) != 0x2u) {
		WL_FAIL(20, "cmd-readback");
	}
	w->cls1 = rd(EP_CLASS);
	w->step = 20;

mapped:
	/* 21: the first memory request to the chip: one 16K page at BAR0, MHI registers, reads only.
	 * Prerequisite: link up and data link active right now, window + BAR + decoding in place. */
	wm_mark(21);
	if (!wm_link()) {
		WL_FAIL(21, "link-dropped");
	}
	if (!wl_ptr(address)) {
		WL_FAIL(21, "bar-map");
	}
	w->mhi[0] = rd(address + wm_mhi_reg[0]);
	if (w->mhi[0] == 0xffffffffu) {
		WL_FAIL(21, "bar-read-ones");               /* not answered by the chip: no further reads (rui: 100) */
	}
	for (unsigned i = 1; i < 6; i++) {
		w->mhi[i] = rd(address + wm_mhi_reg[i]);
	}
	w->step = 21;

	/* 22: BHI block. Prerequisite: BHIOFF is word aligned and its registers lie in the mapped page. */
	wm_mark(22);
	bhi = w->mhi[WM_BHIOFF];
	if (!bhi || (bhi & 3u) || bhi >= WL_PAGE - 0x40) {
		WL_FAIL(22, "bhi-off");                     /* rui: 0x100 */
	}
	w->ee = rd(address + bhi + BHI_EXECENV);
	w->bhi_status = rd(address + bhi + BHI_STATUS);
	w->bhi_err = rd(address + bhi + BHI_ERRCODE);
	w->step = 22;
	return true;
}

/* One line to pmsg and to the caller. From "bar" on, the fields are rui's "[t970 wifi ep]" row
 * (sid differs: rui printed the slot it wrote; this prints the slot and the bypass register as found). */
static int
wm_report(const struct wm *w, char *reply, size_t reply_len)
{
	char line[400];
	int n = snprintf(line, sizeof(line),
	    "[PONG_WIFI] mhi st %d %s ep %08x cls %08x/%08x rpcls %08x rp %x/%08x bar %x/%x cmd %x "
	    "mhi len %x ver %x cfg %x bhi %x ctrl %x status %x | ee %x st %x err %x sid %x/%x\n",
	    w->step, w->why ? w->why : "?", w->ep, w->cls0, w->cls1, w->rpcls, w->rpcmd, w->memwin, w->mask, w->bar, w->cmd,
	    w->mhi[0], w->mhi[1], w->mhi[2], w->mhi[3], w->mhi[4], w->mhi[5], w->ee, w->bhi_status, w->bhi_err,
	    w->sid, w->sidcfg);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
	}
	if (reply && reply_len) {
		strlcpy(reply, line, reply_len);
	}
	return w->step < 0 ? w->step : 0;
}

int
pong_wifi_mhi_read(char *reply, size_t reply_len)
{
	struct wm m = { .step = 0, .why = "OK" };
	int rc;

	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] mhi busy\n", reply_len);
		}
		return -100;
	}
	/* 1: the pages `wifiup` mapped (no register is touched); the BAR page is mapped in step 21. */
	wm_mark(1);
	if (!wl_map()) {
		m.step = -1;
		m.why = "map";
	} else {
		m.step = 1;
		(void)wm_run(&m);
	}
	rc = wm_report(&m, reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * Stage 3a of the SM-T970 Wi-Fi bring-up: a READ-ONLY survey of everything the first DMA (the BHI
 * load of the QCA6390's boot loader) will depend on. No hardware register is written here; the
 * only side effects are ml_io_map() windows and pmsg lines.
 *
 * It uses these pieces of the code above unchanged:
 *   rd(), wl_ptr(), wl_map(), wl_alive(), wm_link(), WL_FAIL(), struct wl, wl_busy, WL_PAGE,
 *   PARF, DBI, ATU, CFGSPACE, DBI_COMMAND, EP_ID, EP_COMMAND, EP_BAR0, WM_MEM_BASE, WM_MEM_LAST,
 *   PARF_SID_CFG, wm_mhi_reg[], WM_BHIOFF, BHI_EXECENV, BHI_STATUS, BHI_ERRCODE,
 *   pong_ramoops_diagnostic_write().
 * wl_ptr() has 32 window slots; `wifiup` + `wifimhi` use 14, this adds 2 or more (the SMMU's
 * global page, one per group of four context banks looked at).
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/T970WifiProbe.cpp smmuSurvey() (SMR/S2CR scan for streams 0x1c00/0x1c01),
 *   wdom::install() steps 2..5 (ID registers, geometry, free SMR, free context bank; the reads
 *   only), the capability walk of endpointProbe() (reads only), the SID table slot of bringUp();
 *   package/T970WifiStack.cpp sdom::install() (bank choice by SCTLR/FSR only), smrMatches().
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 * Cross-checked against the stock T970 DTS (apps-smmu@15000000, pcie0 iommu-map) and this
 * kernel's own UFS takeover (drivers/NativeUfs: stream 0xe0, measured in SMR 3 -> bank 73).
 *
 * Entry point (USB commands `wifis3a` and `wifis3a bank`, after `wifiup` and `wifimhi`):
 *   int pong_wifi_stage3a(char *reply, size_t reply_len, int banks);   0 = everything read; reply >= 640 bytes
 * Without `banks` it stops after step 46: step 47 reads context bank registers this kernel has never
 * read (a hypervisor-owned bank may not answer), so it only runs when asked for, after the rest of the
 * line has been seen once.
 * Steps (a negative step is the one that failed, `why` names the check):
 *   1 mapped, 41 SMMU ID and global fault registers, 42 SMR/S2CR scan, 43 link and endpoint
 *   present, 44 PARF BDF->SID table, 45 endpoint capabilities (MSI, PCIe), 46 chip state through
 *   BAR0 (MHISTATUS, BHI EE/status/error), 47 the context bank stage 3b would take.
 * Before each step "[PONG_WIFI] S<step>" goes to pmsg ("S47 b<n>" before bank n is read), and the
 * result so far goes to pmsg before step 47, so a stalled bank read still leaves the rest.
 */

/* ---- tuning knobs ------------------------------------------------------------------------- */
#define S3_BANK_FROM       0u      /* lowest context bank considered (never below NUMS2CB) */
#define S3_BANK_TRIES      4u      /* banks whose SCTLR/FSR are read, at most */

/* ---- addresses ---------------------------------------------------------------------------- */
/* stock DTS apps-smmu@15000000: reg 0x15000000, 0x100000 bytes. SMMUv2 global space 0. */
#define SMMU               0x15000000UL
#define SMMU_SIZE          0x100000UL
#define SMMU_SCR0          0x000   /* bit 0 CLIENTPD, bit 3 EXIDENABLE, bit 10 USFCFG (unmatched streams fault) */
#define SMMU_IDR0          0x020   /* bits 7:0 NUMSMRG */
#define SMMU_IDR1          0x024   /* bit 31 64K pages, 30:28 NUMPAGENDXB, 23:16 NUMS2CB, 7:0 NUMCB */
#define SMMU_IDR2          0x028
#define SMMU_SGFSR         0x048
#define SMMU_SGFSYNR0      0x050   /* +4 SGFSYNR1 (stream ID of an unmatched access), +8 SGFSYNR2 */
#define SMMU_SMR(n)        (0x800 + 4 * (n))   /* bit 31 valid, 30:16 mask, 14:0 stream */
#define SMMU_S2CR(n)       (0xc00 + 4 * (n))   /* 17:16 type (0 translate, 1 bypass, 2 fault), 7:0 bank */
#define SMMU_CBAR(n)       (4 * (n))           /* in global space 1 (one SMMU page up); CBA2R at +0x800 */
#define SMMU_CB_SCTLR      0x000   /* bit 0 M */
#define SMMU_CB_FSR        0x058
#define SMMU_FSR_FAULT     0xc00001feu
/* stock DTS pcie0 iommu-map: requester 0 -> 0x1c00 (root port), 0x100 -> 0x1c01 (endpoint).
 * rui routes 0x1c00 mask 0x7f; the UFS takeover of this kernel owns 0xe0. */
#define S3_SID_RC          0x1c00u
#define S3_SID_EP          0x1c01u
#define S3_SID_MASK        0x7fu
#define S3_SID_UFS         0xe0u
#define PARF_SID_TABLE     (PARF + 0x2000)     /* 256 words; slot = crc8 of the requester ID */
#define S3_SID_SLOT_EP     0x15u               /* crc8(01 00): the endpoint's slot (rui's row: sid 80000015) */

struct s3 {
	int step;                 /* last step completed, or -(step that failed) */
	const char *why;
	uint32_t cr0, id0, id1, id2, gfsr, gsyn[3];
	uint32_t groups, banks, valid, overlap;       /* overlap: valid SMRs touching 0x1c00..0x1c7f */
	int free_smr;                                 /* first invalid SMR, -1 none */
	int ep_i, rc_i, ufs_i;                        /* first valid SMR matching the stream, -1 none */
	uint32_t ep_smr, ep_s2cr, rc_smr, rc_s2cr, ufs_smr, ufs_s2cr;
	uint32_t sid0, sid15, sidn, sidcfg;           /* table slots 0 and 0x15, non-zero slots, bypass register */
	uint32_t pcap, mcap, msi, msia, msib, lnk, dev;   /* capability offsets; MSI words 0, +4, +8; LNKCTL; DEVCTL */
	uint32_t cmd, bar, rpcmd;
	uint32_t mhist, ee, bhi_status, bhi_err;
	int bank;                                     /* the bank stage 3b would take, -1 none */
	uint32_t tried, last, sctlr, fsr, cbar, cba2r;    /* last: the last bank read; sctlr/fsr are that bank's */
};

static void
s3_mark(int step, int bank)
{
	char line[32];
	int n = bank < 0 ? snprintf(line, sizeof(line), "[PONG_WIFI] S%d\n", step) :
	    snprintf(line, sizeof(line), "[PONG_WIFI] S%d b%d\n", step, bank);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
	}
}

/* True when a valid SMR covers `stream`, or any stream of stream..stream|span (rui install()). */
static bool
s3_match(uint32_t smr, uint32_t stream, uint32_t span)
{
	return ((stream ^ smr) & ~((smr >> 16) | span) & 0x7fffu) == 0;
}

/* One line to pmsg and, when a reply buffer is given, to the caller. */
static int
s3_report(const struct s3 *w, char *reply, size_t reply_len)
{
	char line[640];
	int n = snprintf(line, sizeof(line),
	    "[PONG_WIFI] s3a st %d %s scr0 %x id %x/%x/%x gf %x/%x/%x/%x smr %u/%u free %d ep %d:%x/%x rc %d:%x/%x "
	    "ovl %u ufs %d:%x/%x sid %x/%x/%u cfg %x cap %x/%x msi %x a %x/%x lnk %x dev %x cmd %x bar %x rp %x "
	    "mhi %x ee %x bhi %x/%x bank %d/%u last %u sctlr %x fsr %x cbar %x a2r %x\n",
	    w->step, w->why ? w->why : "?", w->cr0, w->id0, w->id1, w->id2, w->gfsr, w->gsyn[0], w->gsyn[1], w->gsyn[2],
	    w->valid, w->groups, w->free_smr, w->ep_i, w->ep_smr, w->ep_s2cr, w->rc_i, w->rc_smr, w->rc_s2cr,
	    w->overlap, w->ufs_i, w->ufs_smr, w->ufs_s2cr, w->sid0, w->sid15, w->sidn, w->sidcfg, w->pcap, w->mcap,
	    w->msi, w->msia, w->msib, w->lnk, w->dev, w->cmd, w->bar, w->rpcmd,
	    w->mhist, w->ee, w->bhi_status, w->bhi_err, w->bank, w->tried, w->last, w->sctlr, w->fsr, w->cbar, w->cba2r);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
	}
	if (reply && reply_len) {
		strlcpy(reply, line, reply_len);
	}
	return w->step < 0 ? w->step : 0;
}

static bool
s3_run(struct s3 *w, bool banks)
{
	struct wl l = { .step = 0 };
	uint64_t routed[2] = { 0, 0 };            /* bit n: a valid translating SMR points at bank n */
	uint32_t shift, pages, ns2, gr1, cap, bar, bhi;

	/* 41: ID and global fault registers. Prerequisite: the SMMU's first page is mapped (step 1).
	 * This kernel already reads them at boot (pong_usb_ctl.c step 3, the UFS takeover). */
	s3_mark(41, -1);
	w->cr0 = rd(SMMU + SMMU_SCR0);
	w->id0 = rd(SMMU + SMMU_IDR0);
	w->id1 = rd(SMMU + SMMU_IDR1);
	w->id2 = rd(SMMU + SMMU_IDR2);
	w->gfsr = rd(SMMU + SMMU_SGFSR);
	for (unsigned i = 0; i < 3; i++) {
		w->gsyn[i] = rd(SMMU + SMMU_SGFSYNR0 + 4 * i);
	}
	w->groups = w->id0 & 0xffu;
	w->banks = w->id1 & 0xffu;
	ns2 = (w->id1 >> 16) & 0xffu;
	shift = (w->id1 >> 31) ? 16 : 12;
	pages = 2u << ((w->id1 >> 28) & 7u);
	if ((w->cr0 & (1u << 3)) || !w->groups || w->groups > 128 || !w->banks || w->banks > 128 ||
	    ((uint64_t)(pages + w->banks) << shift) > SMMU_SIZE) {
		WL_FAIL(41, "smmu-geometry");               /* rui: 87 groups, 74 banks, 4K pages, 128 global pages */
	}
	gr1 = 1u << shift;
	if (!wl_ptr(SMMU + gr1) || !wl_ptr(SMMU + gr1 + 0x800)) {
		WL_FAIL(41, "gr1-map");
	}
	w->step = 41;

	/* 42: every stream match register. Prerequisite: geometry checked (groups <= 128, so the
	 * SMRs and S2CRs lie in the page mapped in step 1). */
	s3_mark(42, -1);
	for (uint32_t i = 0; i < w->groups; i++) {
		uint32_t smr = rd(SMMU + SMMU_SMR(i)), s2cr, b;

		if (!(smr & (1u << 31))) {
			if (w->free_smr < 0) {
				w->free_smr = (int)i;
			}
			continue;
		}
		s2cr = rd(SMMU + SMMU_S2CR(i));
		b = s2cr & 0xffu;
		w->valid++;
		if (((s2cr >> 16) & 3u) == 0 && b < w->banks) {
			routed[b / 64] |= 1ull << (b % 64);
		}
		if (s3_match(smr, S3_SID_RC, S3_SID_MASK)) {
			w->overlap++;
		}
		if (w->ep_i < 0 && s3_match(smr, S3_SID_EP, 0)) {
			w->ep_i = (int)i;
			w->ep_smr = smr;
			w->ep_s2cr = s2cr;
		}
		if (w->rc_i < 0 && s3_match(smr, S3_SID_RC, 0)) {
			w->rc_i = (int)i;
			w->rc_smr = smr;
			w->rc_s2cr = s2cr;
		}
		if (w->ufs_i < 0 && s3_match(smr, S3_SID_UFS, 0)) {
			w->ufs_i = (int)i;
			w->ufs_smr = smr;
			w->ufs_s2cr = s2cr;
		}
	}
	w->step = 42;

	/* 43: the link and the endpoint, as `wifimhi` step 17. wl_alive() reads GDSC and the clock
	 * halt bits before any PARF/DBI register; nothing below may run without it. */
	s3_mark(43, -1);
	if (!wl_alive(&l)) {
		WL_FAIL(43, "link-not-up");                 /* run `wifiup` first */
	}
	if (!wm_link()) {
		WL_FAIL(43, "dll-down");
	}
	if (!(rd(ATU + 0x04) & (1u << 31))) {
		WL_FAIL(43, "cfg-window");
	}
	if ((rd(EP_ID) & 0xffffu) != 0x17cbu) {
		WL_FAIL(43, "ep-id");
	}
	w->step = 43;

	/* 44: the controller's BDF->SID table as it is now. Prerequisite: PARF clocked (step 43).
	 * `wifimhi` read slot 0x15 and the bypass register on 11-11 (cb8274ba / 0). */
	s3_mark(44, -1);
	w->sidcfg = rd(PARF_SID_CFG);
	for (uint32_t i = 0; i < 256; i++) {
		uint32_t v = rd(PARF_SID_TABLE + 4 * i);

		if (v) {
			w->sidn++;
		}
		if (i == 0) {
			w->sid0 = v;
		} else if (i == S3_SID_SLOT_EP) {
			w->sid15 = v;
		}
	}
	w->step = 44;

	/* 45: endpoint Command, BAR0, capability list (configuration reads only). Prerequisite:
	 * link up and data link active right now, CFG0 window enabled (step 43). */
	s3_mark(45, -1);
	if (!wm_link()) {
		WL_FAIL(45, "link-dropped");
	}
	w->rpcmd = rd(DBI_COMMAND);
	w->cmd = rd(EP_COMMAND);
	w->bar = rd(EP_BAR0);
	if (!(w->cmd & (1u << 20))) {
		WL_FAIL(45, "no-cap-list");                 /* Status bit 4 */
	}
	cap = rd(CFGSPACE + 0x34) & 0xfcu;
	for (unsigned guard = 0; cap >= 0x40 && guard < 48; guard++) {
		uint32_t v = rd(CFGSPACE + cap);

		if ((v & 0xffu) == 0x10u) {
			w->pcap = cap;
		} else if ((v & 0xffu) == 0x05u) {
			w->mcap = cap;
		}
		cap = (v >> 8) & 0xfcu;
	}
	if (!w->pcap || !w->mcap) {
		WL_FAIL(45, "no-msi-cap");                  /* stage 3c cannot enable MSI */
	}
	w->msi = rd(CFGSPACE + w->mcap);                /* control in the upper half: bit 16 enable, 19:17 capable, 22:20 enabled, 23 64-bit */
	w->msia = rd(CFGSPACE + w->mcap + 4);
	w->msib = rd(CFGSPACE + w->mcap + 8);
	w->dev = rd(CFGSPACE + w->pcap + 0x08);         /* DEVCTL */
	w->lnk = rd(CFGSPACE + w->pcap + 0x10);         /* LNKCTL: bits 1:0 ASPM */
	w->step = 45;

	/* 46: is the chip still in its boot ROM? Prerequisite: `wifimhi` left BAR0 inside the window
	 * with memory decoding on; link up right now. Reads only, the registers `wifimhi` read. */
	s3_mark(46, -1);
	bar = w->bar & ~0xfu;
	if (!(w->cmd & 0x2u) || bar < WM_MEM_BASE || bar > WM_MEM_LAST) {
		WL_FAIL(46, "no-bar");                      /* run `wifimhi` first */
	}
	if (!wm_link()) {
		WL_FAIL(46, "link-dropped");
	}
	if (!wl_ptr(bar)) {
		WL_FAIL(46, "bar-map");
	}
	w->mhist = rd(bar + wm_mhi_reg[5]);
	if (w->mhist == 0xffffffffu) {
		WL_FAIL(46, "bar-read-ones");
	}
	bhi = rd(bar + wm_mhi_reg[WM_BHIOFF]);
	if (!bhi || (bhi & 3u) || bhi >= WL_PAGE - 0x40) {
		WL_FAIL(46, "bhi-off");
	}
	w->ee = rd(bar + bhi + BHI_EXECENV);
	w->bhi_status = rd(bar + bhi + BHI_STATUS);
	w->bhi_err = rd(bar + bhi + BHI_ERRCODE);
	w->step = 46;
	if (!banks) {
		return true;
	}
	(void)s3_report(w, NULL, 0);

	/* 47: the context bank stage 3b would take, by rui's rule: the first bank from NUMS2CB up
	 * that no valid translating SMR points at, with translation off and no recorded fault. Only
	 * SCTLR and FSR of such a bank are read (rui's stage 6 froze while reading CBAR/TTBR of every
	 * bank; its SCTLR/FSR reads never did). Prerequisite: the scan of step 42. */
	s3_mark(47, -1);
	for (uint32_t i = ns2 > S3_BANK_FROM ? ns2 : S3_BANK_FROM; i < w->banks && w->tried < S3_BANK_TRIES; i++) {
		uint64_t cb = SMMU + ((uint64_t)(pages + i) << shift);

		if (routed[i / 64] & (1ull << (i % 64))) {
			continue;
		}
		s3_mark(47, (int)i);
		if (!wl_ptr(cb)) {
			WL_FAIL(47, "bank-map");                /* out of wl_page[] slots */
		}
		w->tried++;
		w->last = i;
		w->sctlr = rd(cb + SMMU_CB_SCTLR);
		w->fsr = rd(cb + SMMU_CB_FSR);
		if (!(w->sctlr & 1u) && !(w->fsr & SMMU_FSR_FAULT)) {
			w->bank = (int)i;
			break;
		}
	}
	if (w->bank < 0) {
		WL_FAIL(47, "no-free-bank");
	}
	w->cbar = rd(SMMU + gr1 + SMMU_CBAR((uint32_t)w->bank));
	w->cba2r = rd(SMMU + gr1 + 0x800 + SMMU_CBAR((uint32_t)w->bank));
	w->step = 47;
	return true;
}

int
pong_wifi_stage3a(char *reply, size_t reply_len, int banks)
{
	struct s3 s = { .step = 0, .why = "OK", .free_smr = -1, .ep_i = -1, .rc_i = -1, .ufs_i = -1, .bank = -1 };
	int rc;

	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s3a busy\n", reply_len);
		}
		return -100;
	}
	/* 1: the pages `wifiup` mapped plus the SMMU's first page (no register is touched). */
	s3_mark(1, -1);
	if (!wl_map() || !wl_ptr(SMMU)) {
		s.step = -1;
		s.why = "map";
	} else {
		s.step = 1;
		(void)s3_run(&s, banks != 0);
	}
	rc = s3_report(&s, reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * Stage 3b of the SM-T970 Wi-Fi bring-up: the PCIe0 BDF->SID table slot of the endpoint, a private
 * stage-1 context bank of the apps SMMU for IOVA 0xa0000000..0xa03fffff, and the stream match entry
 * that routes PCIe0's streams into it. The endpoint's bus mastering, MSI and BHI are NOT touched here
 * (stages 3c/3d): after this stage the chip still cannot send a request.
 *
 * It uses these pieces of the code above unchanged:
 *   rd(), wr(), wl_ptr(), wl_map(), wl_alive(), wl_halt(), wl_spin_us(), wm_link(), WL_FAIL(), struct wl,
 *   wl_busy, WL_PAGE, PARF, PARF_SID_CFG, s3_mark(), s3_match(), SMMU, SMMU_SIZE, SMMU_SCR0, SMMU_IDR0..2,
 *   SMMU_SGFSR, SMMU_SGFSYNR0, SMMU_SMR(), SMMU_S2CR(), SMMU_CBAR(), SMMU_CB_SCTLR, SMMU_CB_FSR,
 *   SMMU_FSR_FAULT, S3_SID_RC, S3_SID_EP, S3_SID_MASK, S3_SID_UFS, PARF_SID_TABLE, S3_SID_SLOT_EP,
 *   pong_ramoops_diagnostic_write().
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/T970WifiProbe.cpp bringUp() step 15 (the SID table slot, lines 372-385) and wdom::install()
 *   (lines 485-611: page tables, context bank registers, S2CR then SMR);
 *   package/T970WifiStack.cpp sdom::install() (lines 128-299: bank choice by SCTLR/FSR only, ASID 0xfb00,
 *   VMID 0xfb, TLBIALL, dc civac cache maintenance, the claim check before programming).
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 * The fallback stream match 0x80001c01 is the G986N (y2q) port's (ref/G986N-iOS docs/y2q-wifi.md:71-74).
 *
 * Entry point (USB commands, after `wifiup`, `wifimhi`, `wifis3a`):
 *   int pong_wifi_stage3b(char *reply, size_t reply_len, int what);   0 = done; reply >= 640 bytes
 *     what 0 `wifis3b`       read only: survey, choose the bank, show every value the writes would use
 *     what 1 `wifis3b sid`   one PARF SID table word (slot 0x15), read back
 *     what 2 `wifis3b bank`  page tables + 4 MiB arena (once per boot), program the chosen bank, SCTLR last
 *     what 3 `wifis3b smr`   S2CR[n] then SMR[n] (only after `wifis3b bank`), read back, fallback once
 *     what 9 `wifis3b undo`  SMR[n] invalid, S2CR[n] as it was, bank SCTLR 0 (memory is kept)
 * Steps (a negative step is the one that failed, `why` names the check):
 *   1 mapped, 51 SMMU ID/geometry/global faults, 52 SMR/S2CR scan, 53 link and clocks, 54 SID table read,
 *   55 bank choice (reads SCTLR/FSR of candidates), 61 SID write, 62 memory, 63 bank program,
 *   64 S2CR/SMR write, 65 checks after the SMR write, 69 undo.
 * pmsg: "[PONG_WIFI] S<step>" before each step, "S55 b<n>" before bank n is read, and
 * "[PONG_WIFI] S<step> W<n>" just before write n of a step (the reply lists which register W<n> is).
 */

/* ---- tuning knobs ------------------------------------------------------------------------- */
#define S3B_BANK_FROM      6u      /* lowest context bank considered: rui's bank (log17 `bank 6`); 3 was UFS's */
#define S3B_BANK_TRIES     4u      /* candidate banks whose SCTLR/FSR are read, at most (as 3a) */
#define S3B_ASID           0xfb00u /* stack:153-156 default (stage 5 used 0xfc00, rui:543) */
#define S3B_VMID           0xfbu   /* stack:274-280: a VMID of its own, so no other VMID-0 bank's TLB entry matches */
#define S3B_MAIR0          0xffu   /* attr 0 Normal write-back (rui:587-592, periph27; notes:69-70 "Normal-NC is fine") */
#define S3B_TLB_POLLS      1000u   /* TLBSTATUS polls of 1 us (rui:599, stack:292) */

/* ---- values (each from the precedent named) ------------------------------------------------ */
#define S3B_SID_VAL        (0x100u << 16 | 1u << 8)  /* rui:382, pong:266 0x01000100: BDF 0x100 [31:16], SID offset 1 [15:8], next 0 [7:0] */
#define S3B_SID_ADDR       (PARF_SID_TABLE + 4 * S3_SID_SLOT_EP)   /* 0x01c02054 */
#define S3B_SMR_VAL        (1u << 31 | S3_SID_MASK << 16 | S3_SID_RC)   /* rui:607 0x807f1c00 */
#define S3B_SMR_ALT        (1u << 31 | S3_SID_EP)                       /* y2q:72-74 0x80001c01 */
#define S3B_CBA2R          1u                        /* rui:581 VA64 */
#define S3B_CBAR           (0x1f300u | S3B_VMID)     /* rui:582 0x1f300 (S1 translate, S2 bypass); VMID stack:280 */
#define S3B_TCR2_CLR       0x38017u                  /* rui:583 */
#define S3B_TCR2_SET       0x38010u                  /* rui:583 SEP, 16-bit ASID; | PASize = IDR2[3:0] */
#define S3B_TCR            0x803520u                 /* rui:584 T0SZ 32, WBWA inner-shareable walks, EPD1 */
#define S3B_SCTLR          0x27u                     /* rui:602 CFRE AFE TRE M (CFIE 0, CFCFG 0: terminate) */
#define S3B_CB_TCR2        0x010
#define S3B_CB_TTBR0       0x020
#define S3B_CB_TTBR1       0x028
#define S3B_CB_TCR         0x030
#define S3B_CB_CONTEXTIDR  0x034
#define S3B_CB_MAIR0       0x038
#define S3B_CB_MAIR1       0x03c
#define S3B_CB_TLBIASID    0x610
#define S3B_CB_TLBIALL     0x618
#define S3B_CB_TLBSYNC     0x7f0
#define S3B_CB_TLBSTATUS   0x7f4
#define S3B_HALT_TBU       (1u << 7 | 1u << 8)       /* wl_branch[7] aggre_noc_pcie_tbu, [8] ddrss_pcie_sf_tbu */
/* memory: rui wdom (rui:485-487): 4 MiB arena at IOVA 0xa0000000, 2 L3 tables, 4 table pages; sink = last page (rui:78) */
#define S3B_IOVA           0xa0000000u
#define S3B_ARENA          (8u << 20)                /* stage 4: the whole image (4.39 MB) and the MHI contexts */
#define S3B_SINK           (S3B_IOVA + S3B_ARENA - 4096u)
#define S3B_L3             (S3B_ARENA >> 21)
#define S3B_TABLE_BYTES    0x8000u                   /* L1, L2 and the L3 pages (24 KiB) in two 16 KiB kernel pages */
_Static_assert((2u + S3B_L3) * 4096u <= S3B_TABLE_BYTES, "the page tables do not fit");
#define S3B_CHUNK          0x10000u                  /* the arena in physically contiguous 64 KiB pieces */
#define S3B_CHUNKS         (S3B_ARENA / S3B_CHUNK)
#define S3B_LEAF           0x0060000000000f43ull     /* rui:487, stack:83: AF, inner shareable, nG, AP, UXN/PXN, page, attr 0 */
#define S3B_LINE           64u                       /* dc civac stride, as stack:203 and stack:682 */

#define S3B_F_SID          1u      /* slot 0x15 read back as S3B_SID_VAL in this boot */
#define S3B_F_MEM          2u      /* tables and arena allocated and filled */
#define S3B_F_BANK         4u      /* s3b.cb programmed, SCTLR read back S3B_SCTLR */
#define S3B_F_SMR          8u      /* s3b.smr written and read back non-zero */

/* What this file did to the SMMU in this boot: the only memory of it (it survives between commands). */
static struct {
	uint32_t flags;
	uint32_t cb;                                  /* the bank `wifis3b bank` programmed */
	uint32_t smr, smr_val, s2cr_orig;             /* the SMR `wifis3b smr` wrote, its read back, S2CR before */
	uint64_t *tables;                             /* cached kernel VA of the table pages */
	IOPhysicalAddress tpa;
	void *chunk[S3B_CHUNKS];
	IOPhysicalAddress chunk_pa[S3B_CHUNKS];
	uint32_t chunks;                              /* chunks allocated so far (a failed run keeps them) */
} s3b;

static uint64_t s3b_stack_tpa;                     /* pong_wifi_stack_table(): 0 = the test arena's tables */

struct s3b_run {
	int step;                                     /* last step completed, or -(step that failed) */
	const char *why;
	int what;
	/* survey */
	uint32_t cr0, id1, id2, gfsr, gsyn1, groups, banks, ns2, shift, pages, gr1;
	uint32_t valid, overlap, own;                 /* own: our SMR's value when S3B_F_SMR */
	int free_smr;
	uint32_t free_s2cr;
	int ufs_i;
	uint32_t ufs_smr, ufs_s2cr;
	uint64_t routed[2];                           /* bit n: a valid translating SMR (not ours) points at bank n */
	uint32_t halt, sid, sidcfg;
	int bank;
	uint32_t tried, last, sctlr, fsr, cbar, cba2r, tcr2;
	/* results of the write steps: o = before, n = read back after */
	uint32_t o[8], n[8];
	uint32_t ttbr0_lo, ttbr0_hi, tlb, dram, alt, sidx, sidx2;
};

static void
s3b_wmark(int step, unsigned n)
{
	char line[32];
	int k = snprintf(line, sizeof(line), "[PONG_WIFI] S%d W%u\n", step, n);

	if (k > 0) {
		pong_ramoops_diagnostic_write(line, k < (int)sizeof(line) ? k : (int)sizeof(line) - 1);
	}
}

/* Marker, write, read back. Only for registers that read back what was written. */
static uint32_t
s3b_put(int step, unsigned n, uint64_t pa, uint32_t value)
{
	s3b_wmark(step, n);
	wr(pa, value);
	return rd(pa);
}

static uint64_t
s3b_cb(const struct s3b_run *w, uint32_t i)
{
	return SMMU + ((uint64_t)(w->pages + i) << w->shift);
}

static uint32_t
s3b_tcr2(const struct s3b_run *w)
{
	return (w->tcr2 & ~S3B_TCR2_CLR) | S3B_TCR2_SET | (w->id2 & 15u);
}

/* Clean and invalidate to the point of coherency by VA (stack:203, 682; PongUfsTransport.cpp:99-104). */
static void
s3b_clean(const void *va, size_t bytes)
{
	uintptr_t p = (uintptr_t)va & ~(uintptr_t)(S3B_LINE - 1), end = (uintptr_t)va + bytes;

	for (; p < end; p += S3B_LINE) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* ---- the survey: reads only, run first by every `what` --------------------------------------- */
static bool
s3b_survey(struct s3b_run *w, bool need_link)
{
	struct wl l = { .step = 0 };

	/* 51: ID and global fault registers, geometry (as 3a step 41). Prerequisite: SMMU page mapped (step 1). */
	s3_mark(51, -1);
	w->cr0 = rd(SMMU + SMMU_SCR0);
	w->id1 = rd(SMMU + SMMU_IDR1);
	w->id2 = rd(SMMU + SMMU_IDR2);
	w->gfsr = rd(SMMU + SMMU_SGFSR);
	w->gsyn1 = rd(SMMU + SMMU_SGFSYNR0 + 4);
	w->groups = rd(SMMU + SMMU_IDR0) & 0xffu;
	w->banks = w->id1 & 0xffu;
	w->ns2 = (w->id1 >> 16) & 0xffu;
	w->shift = (w->id1 >> 31) ? 16 : 12;
	w->pages = 2u << ((w->id1 >> 28) & 7u);
	if ((w->cr0 & (1u << 3)) || !w->groups || w->groups > 128 || !w->banks || w->banks > 128 ||
	    ((uint64_t)(w->pages + w->banks) << w->shift) > SMMU_SIZE || w->shift != 12) {
		WL_FAIL(51, "smmu-geometry");               /* 3a measured 87 SMRs, 74 banks, 4K pages */
	}
	w->gr1 = 1u << w->shift;
	if (!wl_ptr(SMMU + w->gr1) || !wl_ptr(SMMU + w->gr1 + 0x800)) {
		WL_FAIL(51, "gr1-map");
	}
	w->step = 51;

	/* 52: every SMR. Our own SMR (S3B_F_SMR) is reported apart and neither counted as an overlap nor
	 * as routing. Prerequisite: geometry checked. */
	s3_mark(52, -1);
	for (uint32_t i = 0; i < w->groups; i++) {
		uint32_t smr = rd(SMMU + SMMU_SMR(i)), s2cr, b;

		if ((s3b.flags & S3B_F_SMR) && i == s3b.smr) {
			w->own = smr;
			continue;
		}
		if (!(smr & (1u << 31))) {
			if (w->free_smr < 0) {
				w->free_smr = (int)i;
				w->free_s2cr = rd(SMMU + SMMU_S2CR(i));
			}
			continue;
		}
		s2cr = rd(SMMU + SMMU_S2CR(i));
		b = s2cr & 0xffu;
		w->valid++;
		if (((s2cr >> 16) & 3u) == 0 && b < w->banks) {
			w->routed[b / 64] |= 1ull << (b % 64);
		}
		if (s3_match(smr, S3_SID_RC, S3_SID_MASK)) {
			w->overlap++;
		}
		if (w->ufs_i < 0 && s3_match(smr, S3_SID_UFS, 0)) {
			w->ufs_i = (int)i;
			w->ufs_smr = smr;
			w->ufs_s2cr = s2cr;
		}
	}
	w->step = 52;

	/* 53: the link and the clocks. wl_alive() reads GDSC and the clock halt bits before any PARF/DBI
	 * register. The two TBU branches carry PCIe0's SMMU traffic (NOTES.md 2.2). `undo` skips this. */
	if (need_link) {
		s3_mark(53, -1);
		if (!wl_alive(&l)) {
			WL_FAIL(53, "link-not-up");             /* run `wifiup` first */
		}
		if (!wm_link()) {
			WL_FAIL(53, "dll-down");
		}
		w->halt = wl_halt();
		if (w->halt & S3B_HALT_TBU) {
			WL_FAIL(53, "tbu-clock-off");
		}
		w->step = 53;

		/* 54: the endpoint's SID table slot and the table's bypass register. Prerequisite: PARF clocked (53). */
		s3_mark(54, -1);
		w->sid = rd(S3B_SID_ADDR);
		w->sidcfg = rd(PARF_SID_CFG);
		w->step = 54;
	}

	/* 55: the bank. Once programmed it is s3b.cb (only its SCTLR/FSR are read). Otherwise rui's rule from
	 * S3B_BANK_FROM up: not routed to by a valid translating SMR, SCTLR.M clear, no fault in FSR
	 * (stack:162-167; only SCTLR and FSR of a candidate are read: stack:151-153). */
	if (s3b.flags & S3B_F_BANK) {
		uint64_t cb = s3b_cb(w, s3b.cb);

		s3_mark(55, (int)s3b.cb);
		if (!wl_ptr(cb)) {
			WL_FAIL(55, "bank-map");
		}
		w->bank = (int)s3b.cb;
		w->last = s3b.cb;
		w->sctlr = rd(cb + SMMU_CB_SCTLR);
		w->fsr = rd(cb + SMMU_CB_FSR);
	} else {
		s3_mark(55, -1);
		for (uint32_t i = w->ns2 > S3B_BANK_FROM ? w->ns2 : S3B_BANK_FROM; i < w->banks && w->tried < S3B_BANK_TRIES; i++) {
			uint64_t cb = s3b_cb(w, i);

			if (w->routed[i / 64] & (1ull << (i % 64))) {
				continue;
			}
			s3_mark(55, (int)i);
			if (!wl_ptr(cb)) {
				WL_FAIL(55, "bank-map");            /* out of wl_page[] slots */
			}
			w->tried++;
			w->last = i;
			w->sctlr = rd(cb + SMMU_CB_SCTLR);
			w->fsr = rd(cb + SMMU_CB_FSR);
			if (!(w->sctlr & 1u) && !(w->fsr & SMMU_FSR_FAULT)) {
				w->bank = (int)i;
				break;
			}
		}
		if (w->bank < 0) {
			WL_FAIL(55, "no-free-bank");
		}
	}
	w->cbar = rd(SMMU + w->gr1 + SMMU_CBAR((uint32_t)w->bank));
	w->cba2r = rd(SMMU + w->gr1 + 0x800 + SMMU_CBAR((uint32_t)w->bank));
	w->tcr2 = rd(s3b_cb(w, (uint32_t)w->bank) + S3B_CB_TCR2);
	w->step = 55;
	return true;
}

/* ---- what 1: the endpoint's SID table slot ------------------------------------------------ */
/* XOR of every slot but 0x15: must not change across the write (the other 255 words are left alone). */
static uint32_t
s3b_sid_others(void)
{
	uint32_t x = 0;

	for (uint32_t i = 0; i < 256; i++) {
		if (i != S3_SID_SLOT_EP) {
			x ^= rd(PARF_SID_TABLE + 4 * i) + i * 0x9e3779b9u;
		}
	}
	return x;
}

static bool
s3b_sid(struct s3b_run *w)
{
	/* 61. Prerequisite: survey through 54 (PARF clocked, link up). The bypass bit (PARF 0x2c00 bit 0) must
	 * already be clear (rui:375 clears it; measured 0 on 11-11): it is never written here. */
	s3_mark(61, -1);
	if (w->sidcfg & 1u) {
		WL_FAIL(61, "sid-bypass-set");
	}
	w->o[0] = w->sid;
	w->sidx = s3b_sid_others();
	if (w->sid != S3B_SID_VAL) {
		if (!wm_link()) {
			WL_FAIL(61, "link-dropped");
		}
		w->n[0] = s3b_put(61, 1, S3B_SID_ADDR, S3B_SID_VAL);
	} else {
		w->n[0] = w->sid;                           /* already there: no write */
	}
	w->sidx2 = s3b_sid_others();
	if (w->n[0] != S3B_SID_VAL) {
		WL_FAIL(61, "sid-rb");
	}
	if (w->sidx2 != w->sidx) {
		WL_FAIL(61, "sid-others-moved");
	}
	s3b.flags |= S3B_F_SID;
	w->step = 61;
	return true;
}

/* ---- what 2: memory and the bank ----------------------------------------------------------- */
/* 62: 4 table pages (one physically contiguous 16 KiB piece) and the 4 MiB arena (64 KiB pieces), once per
 * boot; tables filled as rui:564-571 (L1[2] -> L2, L2[0x100 + k] -> L3 k, L3 leaves = arena pages), zeroed
 * arena, dc civac of both, then the tables are read back from DRAM through an uncached window. */
static bool
s3b_memory(struct s3b_run *w)
{
	uint64_t pa_limit = 1ull << ((w->id2 & 15u) == 0 ? 32 : (w->id2 & 15u) == 1 ? 36 : 40);
	volatile uint32_t *dram;
	uint64_t *t;
	static const uint32_t check[5] = { (S3B_IOVA >> 30) & 3u, 512u + ((S3B_IOVA >> 21) & 511u),
		                           512u + ((S3B_IOVA >> 21) & 511u) + S3B_L3 - 1u, 1024u, 1024u + S3B_ARENA / 4096u - 1u };

	s3_mark(62, -1);
	if (!s3b.tables) {
		IOPhysicalAddress pa = 0;
		void *va = IOMallocContiguous(S3B_TABLE_BYTES, S3B_TABLE_BYTES, &pa);

		if (!va || !pa || (pa & (S3B_TABLE_BYTES - 1))) {
			WL_FAIL(62, "alloc-tables");            /* a failed piece is not freed: never reused */
		}
		s3b.tables = (uint64_t *)va;
		s3b.tpa = pa;
	}
	for (; s3b.chunks < S3B_CHUNKS; s3b.chunks++) {
		IOPhysicalAddress pa = 0;
		void *va = IOMallocContiguous(S3B_CHUNK, 0x4000, &pa);

		if (!va || !pa || (pa & 0xfffu)) {
			WL_FAIL(62, "alloc-arena");             /* the pieces so far are kept; run again */
		}
		s3b.chunk[s3b.chunks] = va;
		s3b.chunk_pa[s3b.chunks] = pa;
	}
	t = s3b.tables;
	if (s3b.tpa + S3B_TABLE_BYTES > pa_limit) {
		WL_FAIL(62, "tables-pa-range");
	}
	if (!(s3b.flags & S3B_F_MEM)) {
		for (uint32_t i = 0; i < S3B_TABLE_BYTES / 8; i++) {
			t[i] = 0;
		}
		t[(S3B_IOVA >> 30) & 3u] = (s3b.tpa + 4096) | 3;                                  /* rui:565 */
		for (uint32_t k = 0; k < S3B_L3; k++) {
			t[512 + (((S3B_IOVA >> 21) + k) & 511u)] = (s3b.tpa + 8192 + 4096ull * k) | 3;   /* rui:566 */
		}
		for (uint32_t c = 0; c < S3B_CHUNKS; c++) {
			uint64_t *a = (uint64_t *)s3b.chunk[c];

			if (s3b.chunk_pa[c] + S3B_CHUNK > pa_limit) {
				WL_FAIL(62, "arena-pa-range");
			}
			for (uint32_t i = 0; i < S3B_CHUNK / 8; i++) {
				a[i] = 0;
			}
			s3b_clean(a, S3B_CHUNK);                                                  /* stack:187-192 */
			for (uint32_t p = 0; p < S3B_CHUNK / 4096; p++) {
				t[1024 + c * (S3B_CHUNK / 4096) + p] =
				    ((s3b.chunk_pa[c] + 4096ull * p) & 0x0000fffffffff000ull) | S3B_LEAF;      /* rui:570 */
			}
		}
		s3b_clean(t, S3B_TABLE_BYTES);                                                    /* rui:577 (by PA there) */
	}
	/* DRAM, not the cache: an uncached (ml_io_map) window over the table page, read word by word (rui:657-679
	 * does the same for the boot loader through IODeviceMemory). */
	w->dram = 0;
	for (unsigned k = 0; k < 5; k++) {
		uint32_t e = check[k];

		dram = wl_ptr(s3b.tpa + 8ull * e);          /* a 16 KiB window per kernel page of the tables */
		if (!dram) {
			WL_FAIL(62, "tables-map");
		}
		if (dram[0] != (uint32_t)t[e] || dram[1] != (uint32_t)(t[e] >> 32) || !t[e]) {
			w->dram |= 1u << k;
		}
	}
	if (w->dram) {
		WL_FAIL(62, "tables-dram");
	}
	s3b.flags |= S3B_F_MEM;
	w->step = 62;
	return true;
}

static bool
s3b_bank(struct s3b_run *w)
{
	const uint64_t tpa = s3b_stack_tpa ? s3b_stack_tpa : s3b.tpa;   /* the ath11k stack's window, or the test arena */
	uint32_t cbi = (uint32_t)w->bank, asid_hi = S3B_ASID << 16;
	uint64_t cb = s3b_cb(w, cbi), a2r = SMMU + w->gr1 + 0x800 + SMMU_CBAR(cbi), cbar = SMMU + w->gr1 + SMMU_CBAR(cbi);
	uint32_t tcr2;

	/* 63. Prerequisites: survey through 55 with a bank that no SMR routes to, SCTLR.M clear and no fault;
	 * memory ready (62); no SMR of ours live. While SCTLR.M is 0 and no SMR points here, these writes
	 * reach no device. Order and values as rui:580-602 (+ TLBIALL, VMID: stack:280, 289). */
	s3_mark(63, -1);
	if ((w->sctlr & 1u) || (w->fsr & SMMU_FSR_FAULT) || (w->routed[cbi / 64] & (1ull << (cbi % 64)))) {
		WL_FAIL(63, "bank-taken");
	}
	/* claim check just before programming (stack:252-259): SCTLR read again */
	if (rd(cb + SMMU_CB_SCTLR) & 1u) {
		WL_FAIL(63, "bank-claimed");
	}
	w->o[0] = w->cba2r;
	w->o[1] = w->cbar;
	w->o[2] = w->tcr2;
	w->o[3] = w->sctlr;
	tcr2 = s3b_tcr2(w);
	w->n[0] = s3b_put(63, 1, a2r, S3B_CBA2R);                                  /* rui:581 CBA2R */
	if (w->n[0] != S3B_CBA2R) {
		WL_FAIL(63, "rb-cba2r");
	}
	w->n[1] = s3b_put(63, 2, cbar, S3B_CBAR);                                  /* rui:582, stack:280 CBAR */
	if (w->n[1] != S3B_CBAR) {
		WL_FAIL(63, "rb-cbar");
	}
	w->n[2] = s3b_put(63, 3, cb + S3B_CB_TCR2, tcr2);                          /* rui:583 TCR2 */
	if (w->n[2] != tcr2) {
		WL_FAIL(63, "rb-tcr2");
	}
	w->n[4] = s3b_put(63, 4, cb + S3B_CB_TCR, S3B_TCR);                        /* rui:584 TCR */
	if (w->n[4] != S3B_TCR) {
		WL_FAIL(63, "rb-tcr");
	}
	/* 64-bit registers as two 32-bit writes, low word first (rui:497-498) */
	w->ttbr0_lo = s3b_put(63, 5, cb + S3B_CB_TTBR0, (uint32_t)tpa);            /* rui:585 TTBR0 */
	w->ttbr0_hi = s3b_put(63, 6, cb + S3B_CB_TTBR0 + 4, (uint32_t)(tpa >> 32) | asid_hi);
	if (w->ttbr0_lo != (uint32_t)tpa || w->ttbr0_hi != ((uint32_t)(tpa >> 32) | asid_hi)) {
		WL_FAIL(63, "rb-ttbr0");
	}
	w->n[5] = s3b_put(63, 7, cb + S3B_CB_TTBR1, 0);                            /* rui:586 TTBR1 */
	w->n[6] = s3b_put(63, 8, cb + S3B_CB_TTBR1 + 4, asid_hi);
	if (w->n[5] != 0 || w->n[6] != asid_hi) {
		WL_FAIL(63, "rb-ttbr1");
	}
	w->n[7] = s3b_put(63, 9, cb + S3B_CB_MAIR0, S3B_MAIR0);                    /* rui:592 MAIR0, MAIR1 */
	if (w->n[7] != S3B_MAIR0 || s3b_put(63, 10, cb + S3B_CB_MAIR1, 0) != 0) {
		WL_FAIL(63, "rb-mair");
	}
	if (s3b_put(63, 11, cb + S3B_CB_CONTEXTIDR, 0) != 0) {                      /* rui:594 CONTEXTIDR */
		WL_FAIL(63, "rb-contextidr");
	}
	/* write-only TLB maintenance: no read back (rui:596-600, stack:288-293) */
	s3b_wmark(63, 12);
	wr(cb + S3B_CB_TLBIASID, S3B_ASID);
	s3b_wmark(63, 13);
	wr(cb + S3B_CB_TLBIALL, 0);
	s3b_wmark(63, 14);
	wr(cb + S3B_CB_TLBSYNC, 0xffffffffu);
	for (w->tlb = 0; w->tlb < S3B_TLB_POLLS && (rd(cb + S3B_CB_TLBSTATUS) & 1u); w->tlb++) {
		wl_spin_us(1);
	}
	if (w->tlb == S3B_TLB_POLLS) {
		WL_FAIL(63, "tlb-sync");                    /* SCTLR stays 0: the bank is still off */
	}
	w->n[3] = s3b_put(63, 15, cb + SMMU_CB_SCTLR, S3B_SCTLR);                 /* rui:602 SCTLR, last */
	w->fsr = rd(cb + SMMU_CB_FSR);
	if (w->n[3] != S3B_SCTLR) {
		WL_FAIL(63, "rb-sctlr");                    /* undo (what 9) puts SCTLR back to 0 */
	}
	s3b.cb = cbi;
	s3b.flags |= S3B_F_BANK;
	if (w->fsr & SMMU_FSR_FAULT) {
		WL_FAIL(63, "fsr-fault");
	}
	w->step = 63;
	return true;
}

/* ---- what 3: S2CR, then SMR ---------------------------------------------------------------- */
static bool
s3b_smr(struct s3b_run *w)
{
	uint32_t n, smr;
	uint64_t cb;

	/* 64. Prerequisites: `wifis3b bank` done in this boot and its SCTLR still reads S3B_SCTLR with no fault;
	 * a free SMR; no valid SMR already covering 0x1c00..0x1c7f; no other SMR routing to our bank. */
	s3_mark(64, -1);
	if (!(s3b.flags & S3B_F_BANK) || w->bank != (int)s3b.cb || w->sctlr != S3B_SCTLR || (w->fsr & SMMU_FSR_FAULT)) {
		WL_FAIL(64, "bank-not-ready");              /* run `wifis3b bank` first */
	}
	if (w->free_smr < 0) {
		WL_FAIL(64, "no-free-smr");
	}
	if (w->overlap) {
		WL_FAIL(64, "stream-taken");
	}
	if (w->routed[s3b.cb / 64] & (1ull << (s3b.cb % 64))) {
		WL_FAIL(64, "bank-routed");
	}
	n = (uint32_t)w->free_smr;
	cb = s3b_cb(w, s3b.cb);
	w->o[0] = w->free_s2cr;                         /* S2CR before */
	w->o[1] = rd(SMMU + SMMU_SMR(n));               /* SMR before (bit 31 clear: free) */
	w->o[2] = w->gfsr;
	w->o[3] = w->fsr;
	w->o[4] = w->ufs_i >= 0 ? w->ufs_smr : 0;
	w->o[5] = w->ufs_i >= 0 ? w->ufs_s2cr : 0;
	if (w->o[1] & (1u << 31)) {
		WL_FAIL(64, "smr-claimed");
	}
	/* rui:604 S2CR first: translate (type 0) through our bank; harmless while SMR[n] is invalid */
	w->n[0] = s3b_put(64, 1, SMMU + SMMU_S2CR(n), s3b.cb);
	if (w->n[0] != s3b.cb) {
		(void)s3b_put(64, 2, SMMU + SMMU_S2CR(n), w->o[0]);
		WL_FAIL(64, "s2cr-rb");
	}
	/* rui:607 SMR valid, stream 0x1c00 mask 0x7f; y2q:71-74: a dropped write reads back 0 -> 0x80001c01 once */
	smr = S3B_SMR_VAL;
	w->n[1] = s3b_put(64, 3, SMMU + SMMU_SMR(n), smr);
	if (w->n[1] == 0) {
		w->alt = 1;
		smr = S3B_SMR_ALT;
		w->n[1] = s3b_put(64, 4, SMMU + SMMU_SMR(n), smr);
	}
	if (w->n[1] == 0) {
		w->n[0] = s3b_put(64, 5, SMMU + SMMU_S2CR(n), w->o[0]);
		WL_FAIL(64, "smr-dropped");
	}
	if (w->n[1] != smr) {
		/* accepted, but not as written: take it out again (SMR first, then S2CR, as undo) */
		(void)s3b_put(64, 6, SMMU + SMMU_SMR(n), 0);
		w->n[0] = s3b_put(64, 7, SMMU + SMMU_S2CR(n), w->o[0]);
		WL_FAIL(64, "smr-rb");
	}
	s3b.smr = n;
	s3b.smr_val = w->n[1];
	s3b.s2cr_orig = w->o[0];
	s3b.flags |= S3B_F_SMR;
	w->step = 64;

	/* 65: nothing else moved. Global fault, our bank's FSR, UFS's SMR/S2CR (stream 0xe0, the root volume). */
	s3_mark(65, -1);
	w->n[2] = rd(SMMU + SMMU_SGFSR);
	w->n[3] = rd(cb + SMMU_CB_FSR);
	if (w->ufs_i >= 0) {
		w->n[4] = rd(SMMU + SMMU_SMR((uint32_t)w->ufs_i));
		w->n[5] = rd(SMMU + SMMU_S2CR((uint32_t)w->ufs_i));
	}
	if (w->n[2] != w->o[2] || (w->n[3] & SMMU_FSR_FAULT)) {
		WL_FAIL(65, "fault-after");                 /* left in place: read the line, then `wifis3b undo` */
	}
	if (w->ufs_i < 0 || w->n[4] != w->o[4] || w->n[5] != w->o[5]) {
		WL_FAIL(65, "ufs-moved");
	}
	w->step = 65;
	return true;
}

/* ---- what 9: undo, in the order SMR, S2CR, SCTLR ------------------------------------------- */
static bool
s3b_undo(struct s3b_run *w)
{
	s3_mark(69, -1);
	if (!(s3b.flags & (S3B_F_SMR | S3B_F_BANK))) {
		WL_FAIL(69, "nothing");
	}
	if (s3b.flags & S3B_F_SMR) {
		w->o[0] = rd(SMMU + SMMU_SMR(s3b.smr));
		w->o[1] = rd(SMMU + SMMU_S2CR(s3b.smr));
		if (w->o[0] != s3b.smr_val || w->o[1] != s3b.cb) {
			WL_FAIL(69, "smr-changed");             /* not ours any more: left alone */
		}
		w->n[0] = s3b_put(69, 1, SMMU + SMMU_SMR(s3b.smr), 0);
		w->n[1] = s3b_put(69, 2, SMMU + SMMU_S2CR(s3b.smr), s3b.s2cr_orig);
		if (w->n[0] & (1u << 31)) {
			WL_FAIL(69, "smr-still-valid");
		}
		s3b.flags &= ~S3B_F_SMR;
	}
	if (s3b.flags & S3B_F_BANK) {
		uint64_t cb = s3b_cb(w, s3b.cb);

		if (!wl_ptr(cb)) {
			WL_FAIL(69, "bank-map");
		}
		w->o[2] = rd(cb + SMMU_CB_SCTLR);
		w->n[2] = s3b_put(69, 3, cb + SMMU_CB_SCTLR, 0);
		if (w->n[2] & 1u) {
			WL_FAIL(69, "sctlr-still-on");
		}
		s3b.flags &= ~S3B_F_BANK;
	}
	w->step = 69;
	return true;
}

/* ---- the reply ----------------------------------------------------------------------------- */
static int
s3b_report(const struct s3b_run *w, char *reply, size_t reply_len)
{
	char line[640];
	int k, m = 0;

	k = snprintf(line, sizeof(line),
	    "[PONG_WIFI] s3b w%d st %d %s fl %x gf %x/%x smr %u/%u free %d ovl %u own %x ufs %d:%x/%x "
	    "bank %d/%u last %u sctlr %x fsr %x ",
	    w->what, w->step, w->why ? w->why : "?", s3b.flags, w->gfsr, w->gsyn1, w->valid, w->groups, w->free_smr,
	    w->overlap, w->own, w->ufs_i, w->ufs_smr, w->ufs_s2cr, w->bank, w->tried, w->last, w->sctlr, w->fsr);
	if (k > 0 && k < (int)sizeof(line)) {
		m = k;
	}
	switch (w->what) {
	case 0:
		k = snprintf(line + m, sizeof(line) - (size_t)m,
		    "sid %x>%x@%x cfg %x s2cr %x>%x smrv %x|%x a2r %x>%x cbar %x>%x tcr2 %x>%x tcr %x mair %x asid %x "
		    "iova %x-%x sink %x tpa %llx\n",
		    w->sid, S3B_SID_VAL, (uint32_t)S3B_SID_ADDR, w->sidcfg, w->free_s2cr, w->bank, S3B_SMR_VAL, S3B_SMR_ALT,
		    w->cba2r, S3B_CBA2R, w->cbar, S3B_CBAR, w->tcr2, w->bank >= 0 ? s3b_tcr2(w) : 0u, S3B_TCR, S3B_MAIR0,
		    S3B_ASID, S3B_IOVA, S3B_IOVA + S3B_ARENA - 1u, S3B_SINK, (unsigned long long)s3b.tpa);
		break;
	case 1:
		k = snprintf(line + m, sizeof(line) - (size_t)m, "sid@%x %x>%x cfg %x others %x>%x\n",
		    (uint32_t)S3B_SID_ADDR, w->o[0], w->n[0], w->sidcfg, w->sidx, w->sidx2);
		break;
	case 2:
		k = snprintf(line + m, sizeof(line) - (size_t)m,
		    "tpa %llx chunks %u dram %x a2r %x>%x cbar %x>%x tcr2 %x>%x tcr %x ttbr0 %x:%x ttbr1 %x:%x mair %x tlb %u "
		    "sctlr %x>%x\n",
		    (unsigned long long)s3b.tpa, s3b.chunks, w->dram, w->o[0], w->n[0], w->o[1], w->n[1], w->o[2], w->n[2],
		    w->n[4], w->ttbr0_hi, w->ttbr0_lo, w->n[6], w->n[5], w->n[7], w->tlb, w->o[3], w->n[3]);
		break;
	case 3:
		k = snprintf(line + m, sizeof(line) - (size_t)m,
		    "n %d s2cr %x>%x smr %x>%x alt %u gf %x>%x cbfsr %x>%x ufs %x/%x>%x/%x\n",
		    w->free_smr, w->o[0], w->n[0], w->o[1], w->n[1], w->alt, w->o[2], w->n[2], w->o[3], w->n[3],
		    w->o[4], w->o[5], w->n[4], w->n[5]);
		break;
	default:
		k = snprintf(line + m, sizeof(line) - (size_t)m, "n %u smr %x>%x s2cr %x>%x sctlr %x>%x\n",
		    s3b.smr, w->o[0], w->n[0], w->o[1], w->n[1], w->o[2], w->n[2]);
		break;
	}
	if (k > 0) {
		m += k < (int)sizeof(line) - m ? k : (int)sizeof(line) - m - 1;       /* snprintf() cut the line */
	}
	pong_ramoops_diagnostic_write(line, m);
	if (reply && reply_len) {
		strlcpy(reply, line, reply_len);
	}
	return w->step < 0 ? w->step : 0;
}

int
pong_wifi_stage3b(char *reply, size_t reply_len, int what)
{
	struct s3b_run s = { .step = 0, .why = "OK", .what = what, .free_smr = -1, .ufs_i = -1, .bank = -1 };
	int rc;

	if (what != 0 && what != 1 && what != 2 && what != 3 && what != 9) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s3b bad what\n", reply_len);
		}
		return -101;
	}
	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s3b busy\n", reply_len);
		}
		return -100;
	}
	/* 1: the pages `wifiup` mapped plus the SMMU's first page (no register is touched). */
	s3_mark(1, -1);
	if (!wl_map() || !wl_ptr(SMMU)) {
		s.step = -1;
		s.why = "map";
	} else {
		s.step = 1;
		if (s3b_survey(&s, what != 9)) {
			switch (what) {
			case 1:
				(void)s3b_sid(&s);
				break;
			case 2:
				if (s3b.flags & S3B_F_SMR) {
					s.step = -63;
					s.why = "smr-live";             /* `wifis3b undo` first */
				} else if (s3b.flags & S3B_F_BANK) {
					s.why = "already";              /* no write; the survey line shows the bank */
				} else if (s3b_memory(&s)) {
					(void)s3b_bank(&s);
				}
				break;
			case 3:
				if (s3b.flags & S3B_F_SMR) {
					s.why = "already";
				} else {
					(void)s3b_smr(&s);
				}
				break;
			case 9:
				(void)s3b_undo(&s);
				break;
			default:
				break;                              /* what 0: the survey is all */
			}
		}
	}
	rc = s3b_report(&s, reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * Stage 3c of the SM-T970 Wi-Fi bring-up: ASPM off, MSI capability on (address = sink IOVA,
 * data = 0, 4 vectors), endpoint bus mastering on. The sink page is the arena's last 4 KiB
 * (IOVA 0xa03ff000), zeroed and cleaned in stage 3b. MSI writes are DMA writes the chip does
 * through the SMMU into RAM; nobody needs to receive them — polling works down to mission mode
 * (wifi-sources.md:145). This stage observes the bank for 2 s after bus mastering is enabled
 * and immediately disables both if a fault appears.
 *
 * It uses these pieces of the code above unchanged:
 *   rd(), wr(), wl_ptr(), wl_map(), wl_alive(), wm_link(), wl_spin_us(), WL_FAIL(), struct wl,
 *   wl_busy, WL_PAGE, PARF, DBI, CFGSPACE, DBI_COMMAND, EP_ID, EP_COMMAND, EP_BAR0,
 *   WM_MEM_BASE, WM_MEM_LAST,
 *   s3b (the global state: flags, cb, smr, smr_val, s2cr_orig, tables, tpa, chunk[], chunk_pa[],
 *   chunks),
 *   s3b_cb(), s3b_wmark(), s3b_clean(), S3B_F_SMR, S3B_F_BANK, S3B_SINK, S3B_IOVA, S3B_ARENA,
 *   S3B_CHUNK, S3B_SCTLR, S3B_LEAF, S3B_LINE,
 *   SMMU, SMMU_SGFSR, SMMU_SGFSYNR0, SMMU_CB_SCTLR, SMMU_CB_FSR, SMMU_FSR_FAULT,
 *   pong_ramoops_diagnostic_write().
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/T970WifiProbe.cpp endpointLinkSetup() lines 262-286 (ASPM off and MSI on, periph27),
 *   and endpointProbe() lines 261 (bus master, already in `wm_run` step 20 comment).
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 * Cross-checked against the stock T970 DTS (pcie0 qcom,target-link-speed = 1) and the 11-11
 * half20 log (MSI cap at 0x50, 64-bit, 32 vectors, currently off).
 *
 * Entry points (USB commands after `wifiup`, `wifimhi`, `wifis3a`, `wifis3b`):
 *   int pong_wifi_stage3c(char *reply, size_t reply_len, int what);
 *     what 0 `wifis3c`       read only: 3b state, link, endpoint Command/MSI cap/DEVCTL/LNKCTL,
 *                             and every value that would be written
 *     what 1 `wifis3c msi`    ASPM off (only if on) + MSI capability → sink IOVA, read back
 *     what 2 `wifis3c bm`     bus master on, poll bank FSR/FAR/sGFSR/link/BHI 20x@100ms, disable on fault
 *     what 9 `wifis3c undo`   bus master off → MSI off (enable bit cleared)
 * Steps (a negative step is the one that failed, `why` names the check):
 *   1 mapped, 71 survey (3b + link + endpoint), 72 ASPM off, 73 MSI write + read back,
 *   74 bus master on, 75 observation (20 polls), 79 undo.
 * pmsg: "[PONG_WIFI] S<step>" before each step, and for writes "[PONG_WIFI] S<step> W<n>".
 */

/* ---- tuning knobs ------------------------------------------------------------------------- */
#define S3C_POLL_MS         100u   /* observation interval after bus master, ms */
#define S3C_POLL_N          20u    /* polls (2 s) — rui saw the PBL reject in ~300 ms (periph17) */

/* ---- values from the precedent ------------------------------------------------------------ */
/* rui:272 LNKCTL bits 1:0 clear = ASPM off (ASPM is already off on this tablet: 11-11 lnk 10110000) */
#define S3C_LNK_ASPM_MASK   3u
/* rui:276 MSI address = sink IOVA; rui:78 kMsiSink = arena last page */
#define S3C_MSI_ADDR        S3B_SINK
/* rui:278 MSI control: clear Multiple Message Enable (bits 22:20), set 4 vectors (bit 21 = 0x20), enable (bit 16 = 1) */
#define S3C_MSI_CTL_CLR     0x70u
#define S3C_MSI_CTL_SET     (0x20u | 1u)
/* rui:261 endpoint Command bit 2 = bus master */
#define S3C_CMD_BM          0x4u

/* ---- endpoint config-space helpers -------------------------------------------------------- */
/* The iATU CFG0 window (at CFGSPACE) was left enabled by `wifimhi` / stage 3a. Endpoint
 * config registers are at CFGSPACE + offset, word-aligned. */
#define S3_CFG(o)           (CFGSPACE + (o))

/* ---- state -------------------------------------------------------------------------------- */
#define S3C_F_ASPM_OFF      1u    /* LNKCTL bits 1:0 cleared in this boot */
#define S3C_F_MSI           2u    /* MSI capability written and read back */
#define S3C_F_BM            4u    /* bus master enabled in this boot */
#define S3C_F_OBSERVED      8u    /* the 2 s observation poll has run */

static struct {
	uint32_t flags;
	uint32_t lnk_orig, msi_orig, msia_orig, msia2_orig, msid_orig;   /* values before the write */
	uint32_t cmd_orig;
	uint32_t mcap;                                 /* MSI capability offset, once `wifis3c msi` wrote it */
} s3c;

struct s3c_run {
	int step;
	const char *why;
	int what;
	uint32_t fl;                                   /* s3b.flags */
	uint32_t cb, smr, smr_val, sctlr, fsr;          /* s3b's bank and SMR */
	uint32_t cmd, bar, rpcmd;                       /* endpoint Command, BAR0, root port Command */
	uint32_t lnk, dev;                              /* endpoint LNKCTL, DEVCTL */
	uint32_t pcap, mcap, msi;                       /* PCIe/MSI capability offsets, MSI control word */
	uint32_t msia, msia2, msid;                     /* MSI addr low/high, data (taken from mcap+4,+8,+c or +8) */
	uint32_t gfsr, gsyn1;                           /* sGFSR and sGFSYNR1 */
	uint32_t polls;                                 /* observation polls completed */
	uint32_t obs[20];                               /* observation poll results: bit 0=fsr-clean, bit1=gfsr-clean,
	                                                 *   bit2=link-up, bit3=bhi-not-all-ones, bit4=bm-still-on */
	uint32_t ek;                                    /* error kind when observation stopped: 1 fsr, 2 gfsr, 3 link, 4 bhi, 5 bm-off */
	uint32_t obs_fsr, obs_far_lo, obs_far_hi;       /* latched at the first fault */
	uint32_t obs_bhi;
};

/* ---- the survey: reads only, run before every write step -------------------------------- */
static bool
s3c_survey(struct s3c_run *w)
{
	struct wl l = { .step = 0 };
	uint32_t cap;

	/* 71. Prerequisites: 3b has its SMR live and the bank programmed (3b flags SMR|BANK);
	 * link up; the CFG0 window enabled. Read every register this stage would touch. */
	s3b_wmark(71, 0);
	w->fl = s3b.flags;
	w->cb = s3b.cb;
	w->smr = s3b.smr;
	w->smr_val = s3b.smr_val;
	if ((w->fl & (S3B_F_SMR | S3B_F_BANK)) != (S3B_F_SMR | S3B_F_BANK) || w->cb >= 128) {
		WL_FAIL(71, "no-3b");                       /* run `wifis3b smr` first */
	}
	if (!wl_alive(&l)) {
		WL_FAIL(71, "link-not-up");
	}
	if (!wm_link()) {
		WL_FAIL(71, "dll-down");
	}
	if (!(rd(ATU + 0x04) & (1u << 31))) {
		WL_FAIL(71, "cfg-window");
	}
	if ((rd(EP_ID) & 0xffffu) != 0x17cbu) {
		WL_FAIL(71, "ep-id");
	}
	/* compute bank base from the SMMU geometry (read locally, same as 3b step 51) */
	{
		uint32_t id1 = rd(SMMU + SMMU_IDR1);
		uint32_t shift = (id1 >> 31) ? 16 : 12;
		uint32_t pages = 2u << ((id1 >> 28) & 7u);
		uint64_t cb = SMMU + ((uint64_t)(pages + w->cb) << shift);

		if (!wl_ptr(cb)) {
			WL_FAIL(71, "bank-map");
		}
		w->sctlr = rd(cb + SMMU_CB_SCTLR);
		w->fsr = rd(cb + SMMU_CB_FSR);
	}
	if (w->sctlr != S3B_SCTLR || (w->fsr & SMMU_FSR_FAULT)) {
		WL_FAIL(71, "bank-gone");                   /* our bank changed or faulted */
	}
	w->gfsr = rd(SMMU + SMMU_SGFSR);
	w->gsyn1 = rd(SMMU + SMMU_SGFSYNR0 + 4);
	w->cmd = rd(EP_COMMAND);
	w->bar = rd(EP_BAR0) & ~0xfu;
	w->rpcmd = rd(DBI_COMMAND);
	if (!(w->cmd & 0x2u) || w->bar < WM_MEM_BASE || w->bar > WM_MEM_LAST || !wl_ptr(w->bar)) {
		WL_FAIL(71, "no-bar");                      /* run `wifimhi` first */
	}
	if (!(w->cmd & (1u << 20))) {
		WL_FAIL(71, "no-cap-list");
	}
	cap = rd(S3_CFG(0x34)) & 0xfcu;
	w->pcap = 0;
	w->mcap = 0;
	for (unsigned guard = 0; cap >= 0x40 && guard < 48; guard++) {
		uint32_t v = rd(S3_CFG(cap));

		if ((v & 0xffu) == 0x10u) {
			w->pcap = cap;
		} else if ((v & 0xffu) == 0x05u) {
			w->mcap = cap;
		}
		cap = (v >> 8) & 0xfcu;
	}
	if (!w->pcap || !w->mcap) {
		WL_FAIL(71, "no-msi-cap");
	}
	w->msi = rd(S3_CFG(w->mcap));                    /* upper half: bit16 enable, 19:17 capable, 22:20 enabled, 23 64-bit */
	w->msia = rd(S3_CFG(w->mcap + 4));
	w->msia2 = rd(S3_CFG(w->mcap + 8));
	w->msid = w->msi & (1u << 23) ? rd(S3_CFG(w->mcap + 0xc)) : w->msia2;
	w->dev = rd(S3_CFG(w->pcap + 0x08));             /* DEVCTL */
	w->lnk = rd(S3_CFG(w->pcap + 0x10));             /* LNKCTL: bits 1:0 ASPM */
	w->step = 71;
	return true;
}

/* ---- what 1: ASPM off + MSI on ---------------------------------------------------------- */
static bool
s3c_msi(struct s3c_run *w)
{
	uint32_t v;

	/* 72: ASPM off in the endpoint's LNKCTL. rui:270-272. Only needed when it is on
	 * (11-11: lnk 10110000 = already off, bit 1:0 = 0). */
	s3b_wmark(72, 0);
	if (w->lnk & S3C_LNK_ASPM_MASK) {
		s3b_wmark(72, 1);
		s3c.lnk_orig = w->lnk;
		wr(S3_CFG(w->pcap + 0x10), w->lnk & ~S3C_LNK_ASPM_MASK);
		w->lnk = rd(S3_CFG(w->pcap + 0x10));
		if (w->lnk & S3C_LNK_ASPM_MASK) {
			WL_FAIL(72, "aspm-stuck");
		}
		s3c.flags |= S3C_F_ASPM_OFF;
	}
	w->step = 72;

	/* 73: MSI capability: address = sink IOVA, data = 0, control = 4 vectors + enable.
	 * Order: address first, then control, as rui:275-278. */
	s3b_wmark(73, 0);
	if (!wm_link()) {
		WL_FAIL(73, "link-dropped");
	}
	s3c.msi_orig = w->msi;
	s3c.msia_orig = w->msia;
	s3c.msia2_orig = w->msia2;
	s3c.msid_orig = w->msid;
	if (w->msi & (1u << 16)) {
		WL_FAIL(73, "msi-already-on");              /* does not undo: it was already on (likely a second call) */
	}
	s3b_wmark(73, 1);
	wr(S3_CFG(w->mcap + 4), (uint32_t)S3C_MSI_ADDR);
	if (w->msi & (1u << 23)) {                       /* 64-bit capable (11-11: msi 10a7005 → bit 23 = 1) */
		s3b_wmark(73, 2);
		wr(S3_CFG(w->mcap + 8), 0);               /* addr high = 0 (S3C_MSI_ADDR is below 4 GiB) */
		s3b_wmark(73, 3);
		wr(S3_CFG(w->mcap + 0xc), 0);               /* data = 0 (rui:277) */
	} else {
		s3b_wmark(73, 2);
		wr(S3_CFG(w->mcap + 8), 0);                 /* data = 0 (rui:278) */
	}
	v = (w->msi & 0xffffu) | (((w->msi >> 16) & ~S3C_MSI_CTL_CLR) | S3C_MSI_CTL_SET) << 16;
	s3b_wmark(73, 4);
	wr(S3_CFG(w->mcap), v);
	w->msi = rd(S3_CFG(w->mcap));
	w->msia = rd(S3_CFG(w->mcap + 4));
	if (w->msi & (1u << 23)) {
		w->msia2 = rd(S3_CFG(w->mcap + 8));
		w->msid = rd(S3_CFG(w->mcap + 0xc));
	} else {
		w->msia2 = 0;
		w->msid = rd(S3_CFG(w->mcap + 8));
	}
	if (!(w->msi & (1u << 16))) {
		WL_FAIL(73, "msi-not-on");
	}
	if (w->msia != (uint32_t)S3C_MSI_ADDR) {
		WL_FAIL(73, "msi-addr-rb");
	}
	s3c.mcap = w->mcap;
	s3c.flags |= S3C_F_MSI;
	w->step = 73;
	return true;
}

/* ---- what 2: bus master on, then observe ------------------------------------------------ */
static bool
s3c_bm(struct s3c_run *w)
{
	uint32_t n;
	uint64_t cb;

	/* 74. Prerequisite: survey + MSI on (S3C_F_MSI). Bus master on the endpoint: bit 2
	 * of Command. rui:261. The root port's bus master is already set (wm_step 18). */
	s3b_wmark(74, 0);
	if (!(s3c.flags & S3C_F_MSI)) {
		WL_FAIL(74, "msi-not-done");                 /* run `wifis3c msi` first */
	}
	if (!wm_link()) {
		WL_FAIL(74, "link-dropped");
	}
	s3c.cmd_orig = w->cmd;
	s3b_wmark(74, 1);
	wr(S3_CFG(0x04), (w->cmd & 0xffffu) | S3C_CMD_BM);
	w->cmd = rd(S3_CFG(0x04));
	if (!(w->cmd & S3C_CMD_BM)) {
		WL_FAIL(74, "bm-not-on");
	}
	if (!wm_link()) {
		/* link dropped on the first config write: leave BM on and stop */
		WL_FAIL(74, "link-dropped-after");
	}
	s3c.flags |= S3C_F_BM;
	w->step = 74;

	/* 75: observe the bank for 2 s (20 polls at 100 ms). The chip can now send DMA requests
	 * (MSI writes to the sink, BHI reads from the arena). rui's PBL rejects in ~300 ms
	 * (periph17), so 2 s covers the first reaction. For each poll: read bank FSR/FAR,
	 * sGFSR, link state, BHI STATUS; if a fault appears, stop immediately and turn off BM.
	 * rui:14: after a failed start, MSI + BM on → ~55 s reset; this avoids that. */
	s3b_wmark(75, 0);
	{
		uint32_t id1 = rd(SMMU + SMMU_IDR1);
		uint32_t shift = (id1 >> 31) ? 16 : 12;
		uint32_t pages = 2u << ((id1 >> 28) & 7u);

		cb = SMMU + ((uint64_t)(pages + w->cb) << shift);
	}
	for (n = 0; n < S3C_POLL_N; n++) {
		uint32_t fl = 0, fsr, gfsr;

		wl_sleep_ms(S3C_POLL_MS);
		fsr = rd(cb + SMMU_CB_FSR);
		gfsr = rd(SMMU + SMMU_SGFSR);
		if (!(fsr & SMMU_FSR_FAULT)) {
			fl |= 1u;                                /* bit 0: bank FSR clean */
		} else {
			w->obs_fsr = fsr;
			w->obs_far_lo = rd(cb + 0x60);
			w->obs_far_hi = rd(cb + 0x64);
			w->ek = 1;
		}
		if (!gfsr) {
			fl |= 2u;                                /* bit 1: global fault register clean */
		} else if (!w->ek) {
			w->ek = 2;
		}
		if (wm_link()) {
			fl |= 4u;                                /* bit 2: link up */
		} else if (!w->ek) {
			w->ek = 3;
		}
		{
			uint32_t bi = rd(w->bar + 0x28u);        /* BHIOFF */
			uint32_t bs = 0;

			if (bi && !(bi & 3u) && bi < WL_PAGE - 0x40) {
				bs = rd(w->bar + bi + 0x2cu);        /* BHI STATUS */
			}
			if (bs != 0xffffffffu) {
				fl |= 8u;                            /* bit 3: BHI answers (not dead link) */
			}
			if (bs == 0xffffffffu && !w->ek) {
				w->ek = 4;
			}
			if (n == 0) {
				w->obs_bhi = bs;
			}
		}
		if (rd(S3_CFG(0x04)) & S3C_CMD_BM) {
			fl |= 16u;                               /* bit 4: BM still on */
		} else if (!w->ek) {
			w->ek = 5;
		}
		w->obs[n] = fl;
		if (w->ek) {
			break;                                   /* fault detected: stop the poll and turn BM off */
		}
	}
	w->polls = n + 1;
	if (w->ek) {
		/* fault seen: turn bus master off immediately */
		s3b_wmark(75, 1);
		wr(S3_CFG(0x04), rd(S3_CFG(0x04)) & ~S3C_CMD_BM);
		WL_FAIL(75, "fault");
	}
	s3c.flags |= S3C_F_OBSERVED;
	w->step = 75;
	return true;
}

/* Take the chip off the bus: bus master off, then MSI off. Stage 3d calls this when the boot loader load fails
 * (the precedent reset ~55 s after a failed start with MSI and bus mastering left on). Caller holds wl_busy and
 * has checked the link. */
static void
s3c_stop_dma(void)
{
	if (s3c.flags & S3C_F_BM) {
		s3b_wmark(79, 11);
		wr(S3_CFG(0x04), (rd(S3_CFG(0x04)) & 0xffffu) & ~S3C_CMD_BM);
		s3c.flags &= ~(S3C_F_BM | S3C_F_OBSERVED);
	}
	if ((s3c.flags & S3C_F_MSI) && s3c.mcap) {
		s3b_wmark(79, 12);
		wr(S3_CFG(s3c.mcap), s3c.msi_orig);          /* the control word as it was: MSI disabled */
		s3c.flags &= ~S3C_F_MSI;
	}
}

/* ---- what 9: undo ----------------------------------------------------------------------- */
/* Bus master off first (stops DMA), then MSI off (rui:1095-1099 stack shutdown order). */
static bool
s3c_undo(struct s3c_run *w)
{
	s3b_wmark(79, 0);
	if (!(s3c.flags & (S3C_F_BM | S3C_F_MSI))) {
		WL_FAIL(79, "nothing");
	}
	if (s3c.flags & S3C_F_BM) {
		s3b_wmark(79, 1);
		wr(S3_CFG(0x04), (rd(S3_CFG(0x04)) & 0xffffu) & ~S3C_CMD_BM);
		s3c.flags &= ~S3C_F_BM;
	}
	if (s3c.flags & S3C_F_MSI) {
		if (s3c.flags & S3C_F_ASPM_OFF) {
			s3b_wmark(79, 2);
			wr(S3_CFG(w->pcap + 0x10), s3c.lnk_orig);
			s3c.flags &= ~S3C_F_ASPM_OFF;
		}
		s3b_wmark(79, 3);
		wr(S3_CFG(w->mcap), s3c.msi_orig);
		s3b_wmark(79, 4);
		wr(S3_CFG(w->mcap + 4), s3c.msia_orig);
		if (s3c.msi_orig & (1u << 23)) {
			s3b_wmark(79, 5);
			wr(S3_CFG(w->mcap + 8), s3c.msia2_orig);
			s3b_wmark(79, 6);
			wr(S3_CFG(w->mcap + 0xc), s3c.msid_orig);
		} else {
			s3b_wmark(79, 5);
			wr(S3_CFG(w->mcap + 8), s3c.msid_orig);
		}
		s3c.flags &= ~S3C_F_MSI;
	}
	s3c.flags &= ~S3C_F_OBSERVED;
	w->step = 79;
	return true;
}

/* Append to line[] (the report functions): never writes outside it, k stays below sizeof(line). */
#ifndef S3_ADD
#define S3_ADD(...) do { \
	if (k < 0) { k = 0; } \
	if (k < (int)sizeof(line) - 1) { \
		int a_ = snprintf(line + k, sizeof(line) - (size_t)k, __VA_ARGS__); \
		if (a_ > 0) { k += a_; } \
	} \
	if (k > (int)sizeof(line) - 1) { k = (int)sizeof(line) - 1; } \
} while (0)
#endif

/* ---- the reply -------------------------------------------------------------------------- */
static int
s3c_report(const struct s3c_run *w, char *reply, size_t reply_len)
{
	char line[640];
	int k = 0;
	unsigned i;

	k = snprintf(line, sizeof(line),
	    "[PONG_WIFI] s3c w%d st %d %s fl %x/%x cb %u smr %u:%x sctlr %x fsr %x "
	    "gfsr %x/%x cmd %x bar %x rp %x cap %x/%x ",
	    w->what, w->step, w->why ? w->why : "?", w->fl, s3c.flags, w->cb, w->smr, w->smr_val, w->sctlr, w->fsr,
	    w->gfsr, w->gsyn1, w->cmd, w->bar, w->rpcmd, w->pcap, w->mcap);
	if (k < 0) {
		k = 0;
	}
	if (k > (int)sizeof(line) - 1) {
		k = (int)sizeof(line) - 1;
	}
	switch (w->what) {
	case 0:
		S3_ADD(
		    "msi %x a %x/%x d %x lnk %x dev %x\n",
		    w->msi, w->msia, w->msia2, w->msid, w->lnk, w->dev);
		break;
	case 1:
		S3_ADD(
		    "msi %x>%x a %x>%x d %x>%x\n",
		    s3c.msi_orig, w->msi, s3c.msia_orig, w->msia, s3c.msid_orig, w->msid);
		break;
	case 2:
		S3_ADD(
		    "cmd %x>%x polls %u ek %u fsr %x far %x:%x bhi %x obs",
		    s3c.cmd_orig, w->cmd, w->polls, w->ek, w->obs_fsr, w->obs_far_lo, w->obs_far_hi, w->obs_bhi);
		if (k < 0) {
			k = 0;
		}
		for (i = 0; i < w->polls && i < S3C_POLL_N; i++) {
			S3_ADD(
			    " %x", w->obs[i]);
		}
		S3_ADD(
		    "\n");
		break;
	default:
		S3_ADD(
		    "cmd %x msi %x lnk %x\n", w->cmd, w->msi, w->lnk);
		break;
	}
	if (k > 0) {
		pong_ramoops_diagnostic_write(line, k < (int)sizeof(line) ? k : (int)sizeof(line) - 1);
	}
	if (reply && reply_len) {
		strlcpy(reply, line, reply_len);
	}
	return w->step < 0 ? w->step : 0;
}

int
pong_wifi_stage3c(char *reply, size_t reply_len, int what)
{
	struct s3c_run s = { .step = 0, .why = "OK", .what = what };
	int rc;

	if (what != 0 && what != 1 && what != 2 && what != 9) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s3c bad what\n", reply_len);
		}
		return -101;
	}
	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s3c busy\n", reply_len);
		}
		return -100;
	}
	/* 1: pages from `wifiup` + SMMU (no register is touched). */
	s3b_wmark(1, 0);
	if (!wl_map() || !wl_ptr(SMMU)) {
		s.step = -1;
		s.why = "map";
	} else {
		s.step = 1;
		if (s3c_survey(&s)) {
			switch (what) {
			case 1:
				(void)s3c_msi(&s);
				break;
			case 2:
				(void)s3c_bm(&s);
				break;
			case 9:
				(void)s3c_undo(&s);
				break;
			default:
				break;
			}
		}
	}
	rc = s3c_report(&s, reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * Stage 3d of the SM-T970 Wi-Fi bring-up: copy the QCA6390 boot loader (first 512 KiB of
 * amss20.bin) into the 4 MiB arena at IOVA 0xa0000000, clean it to DRAM, verify each chunk
 * against the uncached view, then run a sw_reset sequence from ath11k and program the BHI
 * registers to start the transfer. Poll the BHI STATUS register at 1 ms intervals until the
 * device accepts the image (bits 31:30 = 2 = success) or rejects it (bits 31:30 = 3, ERRCODE
 * gives the reason) or times out (rui's default 20 s; the PBL reports in ~300 ms: periph17).
 *
 * It uses these pieces of the code above unchanged:
 *   rd(), wr(), wl_ptr(), wl_map(), wl_alive(), wm_link(), wl_spin_us(), wl_sleep_ms(),
 *   wl_now_us(), WL_FAIL(), struct wl, wl_busy, WL_PAGE,
 *   SMMU, SMMU_SGFSR, SMMU_SGFSYNR0, SMMU_SGFSYNR1, SMMU_CB_SCTLR, SMMU_CB_FSR, SMMU_FSR_FAULT,
 *   s3b (global: flags, cb, smr, smr_val, chunk[], chunk_pa[], chunks),
 *   s3b_clean(), s3b_wmark(), S3B_F_SMR, S3B_F_BANK, S3B_SCTLR, S3B_IOVA, S3B_ARENA,
 *   S3B_CHUNK, S3B_CHUNKS, S3B_SINK, S3B_LINE, S3B_LEAF,
 *   s3c (global: flags S3C_F_MSI|S3C_F_BM|S3C_F_OBSERVED),
 *   pong_ramoops_diagnostic_write().
 *
 * pong_fw_lookup() is declared extern (supplied by another module; 0 = found).
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/T970WifiProbe.cpp wifiStage5() lines 636-679 (firmware open, copy, clean, DRAM
 *   check), lines 688-738 (ath11k sw_reset), lines 744-786 (BHI begin, step until READY,
 *   PBL diagnostics);
 *   package/MhiBoot.inc lines 33-43 (start_sbl: INTVEC/STATUS/IMGADDR/IMGSIZE/IMGTXDB),
 *   lines 92-101 (step: BHI STATUS poll → success/error).
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 * Cross-checked against the stock T970 DTS and the 11-11 half20 log (ee 0, BHI status 0/0).
 *
 * Entry points (USB commands after `wifiup`, `wifimhi`, `wifis3a`, `wifis3b`, `wifis3c`):
 *   int pong_wifi_stage3d(char *reply, size_t reply_len, int what);
 *     what 0 `wifis3d`       read only: 3c flags, fw_lookup result & size, BHI registers,
 *                             args that would be sent (image addr/size, seq)
 *     what 1 `wifis3d copy`  copy 0x80000 B from amss20.bin into arena, dc civac, DRAM compare
 *     what 2 `wifis3d go`    sw_reset → BHI program → poll BHI STATUS at 1 ms intervals
 * Steps (a negative step is the one that failed, `why` names the check):
 *   1 mapped, 81 survey, 83 firmware, 85 copy + DRAM check, 87 sw_reset, 88 BHI + poll, 89 timeout/result.
 * pmsg: "[PONG_WIFI] S<step>" before each step, "[PONG_WIFI] S<step> W<n>" before each write.
 * No `undo`: BHI can't be undone; use `wifis3c undo` + `wifis3b undo` + `wifidown`.
 */

extern int pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len);

/* ---- tuning knobs ------------------------------------------------------------------------- */
#define S3D_SBL_BYTES       0x80000u               /* rui:474 kSblBytes */
#define S3D_BHI_POLL_MS     1u                     /* poll interval (rui polls every 1 ms in the loop:751-772) */
#define S3D_BHI_TIMEOUT_MS  5000u                  /* rui:751 allows 20 s; its boot loader answered within ~0.3 s either way,
                                                    * and this runs in the USB command thread */
#define S3D_EE_WAIT_MS      2000u                  /* after BHI success: wait for the execution environment to leave PBL */
#define S3D_SW_RESET_DELAY   100u                  /* rui:712 IODelay(100000) = 100 ms before LTSSM check */

/* ---- windowed BAR access above 512 KiB (rui:696-702) ------------------------------------ */
/* The window register at BAR offset 0x310c selects which 512 KiB region of the chip's address
 * space appears at BAR offset 0x80000. After writing it, read/write BAR + 0x80000 + (off & 0x7ffff).
 * The caller must have mapped bar_addr + 0x80000 through wl_ptr(). */
#define S3D_WIN_REG         0x310cu
#define S3D_WIN_PAGE        0x80000u
#define S3D_WIN_SEL(v)      (0x40000000u | (((v) >> 19) & 0x3fu))
#define S3D_WIN_OFF(v)      (S3D_WIN_PAGE + ((v) & 0x7ffffu))

/* ---- state -------------------------------------------------------------------------------- */
static struct {
	uint32_t flags;
	const uint8_t *fw;                            /* amss20.bin pointer, once */
	uint32_t fw_len;                              /* 0x42fa20 = 4,389,024 B (rui:638) */
	uint32_t sbl_seq;                             /* IMGTXDB value */
	vm_offset_t dram[8];                          /* uncached (ml_io_map) view of the first eight arena chunks */
} s3d;

#define S3D_F_FW           1u    /* pong_fw_lookup("amss20.bin") succeeded */
#define S3D_F_COPIED       2u    /* the first 0x80000 bytes are in the arena, cleaned, and DRAM-matched */
#define S3D_F_SENT         4u    /* BHI registers were written and the transfer started */

struct s3d_run {
	int step;
	const char *why;
	int what;
	uint32_t fl3b, fl3c;                          /* s3b.flags, s3c.flags */
	uint32_t cb, smr, smr_val, sctlr, fsr;          /* s3b's bank state */
	uint32_t bar;                                   /* BAR0 address */
	uint32_t shift, pages;                          /* SMMU geometry (from IDR1 read locally) */
	uint32_t ee, bhi_status, bhi_err, bhi_off;      /* before */
	uint32_t fw_found, fw_len;                      /* pong_fw_lookup result, fw length */
	uint32_t arena_written;                         /* bytes copied to arena so far */
	uint32_t dram_diff[8];                          /* DRAM-check: 0 = chunk matched; non-zero = first mismatching word offset+1 */
	uint32_t dram_pages;                            /* pages checked */
	uint32_t reset_done;                            /* sw_reset completed (bit per substep) */
	uint32_t mhictrl, mhistatus;                    /* after sw_reset */
	uint32_t seq;                                   /* IMGTXDB value sent */
	uint32_t bhi_written[5];                        /* INTVEC, STATUS, IMGADDR_HIGH, IMGADDR_LOW, IMGSIZE after write */
	uint32_t poll_ms, poll_n;                       /* time spent polling, polls done */
	uint32_t poll_ee, poll_st, poll_err;            /* after polling: EE, BHI STATUS, ERRCODE */
	uint32_t poll_err_dbg[3];                       /* ERRDBG1..3 at the first error */
	uint32_t poll_fsr, poll_far_lo, poll_far_hi;    /* bank FSR/FAR at failure */
	uint32_t poll_gfsr;                             /* sGFSR at failure */
	uint32_t pbl[25];                               /* PBL diagnostic registers (rui:781-785) */
};

/* ---- the survey: reads only, run before every write step -------------------------------- */
static bool
s3d_survey(struct s3d_run *w)
{
	struct wl l = { .step = 0 };
	uint32_t id1, bhi;

	/* 81. Prerequisites: 3b SMR live, 3c done (MSI + BM + observation), link up, BAR0 mapped
	 * and with BHIOFF pointing inside the mapped page. Also reads the SMMU geometry for
	 * the bank base address (same as 3b's s3b_survey reads). */
	s3b_wmark(81, 0);
	w->fl3b = s3b.flags;
	w->fl3c = s3c.flags;
	w->cb = s3b.cb;
	w->smr = s3b.smr;
	w->smr_val = s3b.smr_val;
	if ((w->fl3b & (S3B_F_SMR | S3B_F_BANK)) != (S3B_F_SMR | S3B_F_BANK) || w->cb >= 128) {
		WL_FAIL(81, "no-3b");
	}
	if (w->what != 0 && (w->fl3c & (S3C_F_MSI | S3C_F_BM | S3C_F_OBSERVED)) != (S3C_F_MSI | S3C_F_BM | S3C_F_OBSERVED)) {
		WL_FAIL(81, "no-3c");                       /* run `wifis3c msi` + `wifis3c bm` first */
	}
	if (!wl_alive(&l)) {
		WL_FAIL(81, "link-not-up");
	}
	if (!wm_link()) {
		WL_FAIL(81, "dll-down");
	}
	w->bar = rd(EP_BAR0) & ~0xfu;
	if (w->bar < WM_MEM_BASE || w->bar > WM_MEM_LAST) {
		WL_FAIL(81, "no-bar");                      /* run `wifimhi` first */
	}
	if (!wl_ptr(w->bar)) {
		WL_FAIL(81, "bar-map");
	}
	/* SMMU geometry for the bank base address (read locally, same as 3b step 51). */
	id1 = rd(SMMU + SMMU_IDR1);
	w->shift = (id1 >> 31) ? 16 : 12;
	w->pages = 2u << ((id1 >> 28) & 7u);
	{
		uint64_t cb = SMMU + ((uint64_t)(w->pages + w->cb) << w->shift);

		if (!wl_ptr(cb)) {
			WL_FAIL(81, "bank-map");
		}
		w->sctlr = rd(cb + SMMU_CB_SCTLR);
		w->fsr = rd(cb + SMMU_CB_FSR);
		/* sGFSR snapshot for the `go` step's pre-transfer baseline (rui:745) */
		w->poll_gfsr = rd(SMMU + SMMU_SGFSR);
	}
	if (w->sctlr != S3B_SCTLR || (w->fsr & SMMU_FSR_FAULT)) {
		WL_FAIL(81, "bank-gone");
	}
	bhi = rd(w->bar + 0x28u);                        /* BHIOFF */
	if (!bhi || (bhi & 3u) || bhi >= WL_PAGE - 0x40) {
		WL_FAIL(81, "bhi-off");                     /* expected 0x100 */
	}
	w->bhi_off = bhi;
	w->ee = rd(w->bar + bhi + 0x28u);                /* BHI EXECENV */
	w->bhi_status = rd(w->bar + bhi + 0x2cu);        /* BHI STATUS */
	w->bhi_err = rd(w->bar + bhi + 0x30u);           /* BHI ERRCODE */
	if (w->ee != 0 && w->what != 0) {
		WL_FAIL(81, "ee-not-pbl");                  /* expected 0 (PBL), rui:55 mhi_boot_begin */
	}

	/* firmware lookup via pong_fw_lookup (assumes USB command has loaded it). */
	{
		const uint8_t *data = NULL;
		uint32_t len = 0;

		/* looked up on every call: a later `fwput` of the same name replaces the buffer */
		if (pong_fw_lookup("amss20.bin", &data, &len) == 0 && data && len) {
			s3d.fw = data;
			s3d.fw_len = len;
			s3d.flags |= S3D_F_FW;
		} else {
			s3d.fw = NULL;
			s3d.fw_len = 0;
			s3d.flags &= ~S3D_F_FW;
		}
	}
	w->fw_found = (s3d.flags & S3D_F_FW) ? 1 : 0;
	w->fw_len = s3d.fw_len;
	w->step = 81;
	return true;
}

/* ---- windowed BAR access helpers -------------------------------------------------------- */
static uint32_t
s3d_win_rd(uint32_t bar_addr, uint32_t off)
{
	const volatile uint32_t *p;

	if (off < S3D_WIN_PAGE) {
		return rd(bar_addr + off);
	}
	wr(bar_addr + S3D_WIN_REG, S3D_WIN_SEL(off));
	/* rd() does dsb sy after each read; the window register write must be visible first */
	__asm__ volatile ("dsb sy" ::: "memory");
	p = wl_ptr(bar_addr + S3D_WIN_OFF(off));
	return p ? *p : 0xffffffffu;
}

static void
s3d_win_wr(uint32_t bar_addr, uint32_t off, uint32_t val)
{
	if (off < S3D_WIN_PAGE) {
		wr(bar_addr + off, val);
		return;
	}
	wr(bar_addr + S3D_WIN_REG, S3D_WIN_SEL(off));
	__asm__ volatile ("dsb sy" ::: "memory");
	{
		volatile uint32_t *p = wl_ptr(bar_addr + S3D_WIN_OFF(off));

		if (p) {
			*p = val;
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* ---- what 1: copy firmware into arena, clean, DRAM verify ------------------------------- */
static bool
s3d_copy(struct s3d_run *w)
{
	uint32_t left, off = 0;

	/* 85. Prerequisite: S3D_F_FW, the arena allocated (S3B_F_MEM), and no transfer in flight. */
	s3b_wmark(85, 0);
	if (!(s3d.flags & S3D_F_FW)) {
		WL_FAIL(85, "no-fw");
	}
	if (!(s3b.flags & S3B_F_MEM) || !s3b.chunks) {
		WL_FAIL(85, "no-arena");                    /* run `wifis3b bank` first */
	}
	if (s3d.flags & S3D_F_SENT) {
		WL_FAIL(85, "already-sent");                /* BHI was already sent; the arena may have been read */
	}
	if (s3d.fw_len < S3D_SBL_BYTES) {
		WL_FAIL(85, "fw-too-small");
	}

	/* Copy the first 512 KiB of amss20.bin into the arena at offset 0 (IOVA 0xa0000000).
	 * The arena is 64 KiB chunks; S3D_SBL_BYTES = 0x80000 = 8 chunks. */
	left = S3D_SBL_BYTES;
	for (uint32_t c = 0; c < 8 && c < S3B_CHUNKS && left; c++) {
		uint32_t n = left < S3B_CHUNK ? left : S3B_CHUNK;

		if (!s3b.chunk[c]) {
			WL_FAIL(85, "arena-hole");              /* chunk not allocated */
		}
		memcpy(s3b.chunk[c], s3d.fw + off, n);    /* both ordinary kernel RAM (the arena is not a device mapping) */
		s3b_clean(s3b.chunk[c], n);               /* dc civac, as stage 5 does (rui:657) */
		off += n;
		left -= n;
	}
	w->arena_written = S3D_SBL_BYTES - left;

	/* DRAM, not the cache: every word of every chunk through an uncached mapping of the chunk (the precedent
	 * failed with ef128100 while cache and DRAM disagreed, rui:661-679). wl_ptr() maps 16 KiB only, so each
	 * 64 KiB chunk gets a mapping of its own, once. */
	w->dram_pages = 0;
	for (uint32_t c = 0; c < 8 && c * S3B_CHUNK < w->arena_written; c++) {
		const volatile uint32_t *u;
		const uint32_t *cached = (const uint32_t *)s3b.chunk[c];

		if (!s3d.dram[c]) {
			s3d.dram[c] = ml_io_map((vm_offset_t)s3b.chunk_pa[c], S3B_CHUNK);
		}
		if (!s3d.dram[c]) {
			WL_FAIL(85, "dram-map");
		}
		u = (const volatile uint32_t *)s3d.dram[c];
		for (uint32_t k = 0; k < S3B_CHUNK / 4; k++) {
			if (u[k] != cached[k]) {
				if (!w->dram_diff[c]) {
					w->dram_diff[c] = k * 4 + 1;      /* byte offset + 1 of the first difference */
				}
				w->dram_pages++;                  /* differing words in all */
			}
		}
	}
	if (w->dram_pages) {
		WL_FAIL(85, "dram-mismatch");
	}
	if (w->arena_written < S3D_SBL_BYTES) {
		WL_FAIL(85, "copy-short");
	}
	s3d.flags |= S3D_F_COPIED;
	w->step = 85;
	return true;
}

/* ---- what 2: sw_reset + BHI + poll ------------------------------------------------------ */
/* sw_reset: rui:688-738 (ath11k_pci_sw_reset power-on sequence, Linux v6.6 pci.c qca6390_regs).
 * BHI: MhiBoot.inc:33-41 (start_sbl). Poll: rui:751-772 (step every ms, up to 20 s). */
static bool
s3d_sw_reset(struct s3d_run *w)
{
	uint32_t bar_addr = w->bar, v;

	s3b_wmark(87, 0);

	/* map the window page (bar + 0x80000) for accesses above 512 KiB */
	if (!wl_ptr(bar_addr + S3D_WIN_PAGE)) {
		WL_FAIL(87, "win-map");
	}

	/* 100 ms delay (rui:712) */
	wl_sleep_ms(S3D_SW_RESET_DELAY);

	/* PARF LTSSM = 0x111 (rui:713-714, periph19) */
	v = s3d_win_rd(bar_addr, 0x1e081b0u);
	for (unsigned i = 0; v != 0x111u && i < 5; i++) {
		s3d_win_wr(bar_addr, 0x1e081b0u, 0x111u);
		v = s3d_win_rd(bar_addr, 0x1e081b0u);
		if (v == 0xffffffffu) {
			wl_sleep_ms(5);
		}
	}
	s3b_wmark(87, 1);

	/* HOT_RST (rui:716) */
	v = s3d_win_rd(bar_addr, 0x1e402bcu);
	s3d_win_wr(bar_addr, 0x1e402bcu, v | 0x10u);
	wl_sleep_ms(5);
	s3b_wmark(87, 2);

	/* INT_ALL_CLEAR (rui:719) */
	s3d_win_wr(bar_addr, 0x1e08228u, 0xffffffffu);
	s3b_wmark(87, 3);

	/* WLAON_QFPROM_PWR_CTRL: VDD4BLOW and SHUTDOWN_EN off (rui:721) */
	v = s3d_win_rd(bar_addr, 0x1f8031cu);
	s3d_win_wr(bar_addr, 0x1f8031cu, v & ~5u);
	s3b_wmark(87, 4);

	/* fix_l1ss (rui:723-724): four register writes */
	s3d_win_wr(bar_addr, 0x1e0c0acu, 0x10u);
	s3d_win_wr(bar_addr, 0x1e0c628u, 0x02u);
	s3d_win_wr(bar_addr, 0x1e0c62cu, 0x52u);
	s3d_win_wr(bar_addr, 0x1e0c634u, 0xffu);
	s3b_wmark(87, 5);

	/* clear MHI vectors (rui:725) */
	wr(bar_addr + 0x360u, 0);
	wr(bar_addr + 0x368u, 0);
	wr(bar_addr + 0x394u, 0);
	wr(bar_addr + 0x39cu, 0);
	s3b_wmark(87, 6);

	/* read Q6 cookie and WARM_SW_ENTRY (rui:727-728) */
	(void)s3d_win_rd(bar_addr, 0x1f80500u);
	(void)s3d_win_rd(bar_addr, 0x1f80504u);
	wl_sleep_ms(10);
	s3d_win_wr(bar_addr, 0x1f80504u, 0);           /* clear WARM_SW_ENTRY (rui:729) */
	wl_sleep_ms(10);
	s3b_wmark(87, 7);

	/* SOC_GLOBAL_RESET toggle (rui:732-733) */
	(void)s3d_win_rd(bar_addr, 0x1f8060cu);         /* SOC_RESET_CAUSE (read-clear) */
	v = s3d_win_rd(bar_addr, 0x3008u);
	s3d_win_wr(bar_addr, 0x3008u, v | 1u);
	wl_sleep_ms(10);
	s3d_win_wr(bar_addr, 0x3008u, v & ~1u);
	wl_sleep_ms(10);
	s3b_wmark(87, 8);

	/* MHICTRL_RESET (rui:736), clears SYSERR that the reset leaves */
	w->mhictrl = rd(bar_addr + 0x38u);
	wr(bar_addr + 0x38u, 2u);                        /* MHICTRL_RESET = bit 1 */
	wl_sleep_ms(10);
	w->mhistatus = rd(bar_addr + 0x48u);
	w->reset_done = 1;
	w->step = 87;
	s3b_wmark(87, 9);
	return true;
}

static bool
s3d_go(struct s3d_run *w)
{
	uint32_t bar_addr = w->bar, bhi = w->bhi_off;
	uint32_t seq;

	if (!(s3d.flags & S3D_F_COPIED)) {
		WL_FAIL(87, "not-copied");                  /* run `wifis3d copy` first */
	}
	if (s3d.flags & S3D_F_SENT) {
		WL_FAIL(87, "already-sent");                /* one attempt per boot: never retried by itself */
	}
	/* 87: sw_reset. Must run first (periph18: BHI succeeded, EE stayed PBL; periph19 added this). */
	if (!s3d_sw_reset(w)) {
		return false;
	}

	/* 88: BHI register writes, then poll. */
	s3b_wmark(88, 0);

	/* re-read BHIOFF after reset (the reset may have changed the MHI layout) */
	bhi = rd(bar_addr + 0x28u);
	if (!bhi || (bhi & 3u) || bhi >= WL_PAGE - 0x40) {
		bhi = w->bhi_off;                            /* fall back to pre-reset value */
	}

	/* EE must be PBL (0) before we start (rui:55 mhi_boot_begin) */
	if (rd(bar_addr + bhi + 0x28u) != 0) {           /* BHI EXECENV */
		/* not PBL: the chip came up in a different state */
		WL_FAIL(88, "not-pbl");
	}

	/* SYSERR check: if MHISTATUS shows SYSERR (bit 2), clear via MHICTRL RESET (rui:60) */
	if (rd(bar_addr + 0x48u) & (1u << 2)) {
		wr(bar_addr + 0x38u, 2u);                    /* MHICTRL_RESET */
		wl_sleep_ms(10);
	}

	/* sequence number: any non-zero value ≤ 0x3fffffff (rui:747, MhiBoot.inc:52-53) */
	seq = (uint32_t)(wl_now_us() & 0x3fffffffu);
	if (!seq) {
		seq = 1;
	}
	w->seq = seq;
	s3d.sbl_seq = seq;

	/* BHI registers: INTVEC = 0, STATUS = 0, IMGADDR = 0xa0000000, IMGSIZE = 0x80000,
	 * IMGTXDB = seq. Order follows MhiBoot.inc:35-41 (start_sbl). */
	s3b_wmark(88, 1);
	w->bhi_written[0] = 0;
	wr(bar_addr + bhi + 0x20u, 0);                   /* INTVEC = 0 (rui: no MSI vector) */

	s3b_wmark(88, 2);
	w->bhi_written[1] = 0;
	wr(bar_addr + bhi + 0x2cu, 0);                   /* STATUS = 0 */

	s3b_wmark(88, 3);
	w->bhi_written[2] = 0;
	wr(bar_addr + bhi + 0x0cu, 0);                   /* IMGADDR_HIGH = 0 */

	s3b_wmark(88, 4);
	w->bhi_written[3] = S3B_IOVA;
	wr(bar_addr + bhi + 0x08u, S3B_IOVA);            /* IMGADDR_LOW = 0xa0000000 */

	s3b_wmark(88, 5);
	w->bhi_written[4] = S3D_SBL_BYTES;
	wr(bar_addr + bhi + 0x10u, S3D_SBL_BYTES);       /* IMGSIZE = 0x80000 */

	s3b_wmark(88, 6);
	wr(bar_addr + bhi + 0x18u, seq);                 /* IMGTXDB (rui:40) */

	s3d.flags |= S3D_F_SENT;
	w->step = 88;

	/* Poll BHI STATUS at 1 ms intervals (rui:751-772). Bits 31:30:
	 *   2 = MHI_XFER_SUCCESS → go to READY wait
	 *   3 = MHI_XFER_ERROR  → read ERRCODE, ERRDBG1..3, PBL diagnostics, stop
	 *   0 = pending, not started yet → keep waiting
	 *   1 = reserved
	 * all-ones = dead link → keep waiting (rui:83: "not a status")
	 */
	s3b_wmark(88, 7);
	{
		uint32_t ms, bs, err, n_polls = 0;
		uint64_t cb = SMMU + ((uint64_t)(w->pages + w->cb) << w->shift);

		for (ms = 0; ms < S3D_BHI_TIMEOUT_MS; ms++) {
			bs = rd(bar_addr + bhi + 0x2cu);         /* BHI STATUS */
			if (bs == 0xffffffffu) {
				goto next;
			}
			n_polls++;
			if ((bs >> 30) == 2u) {                   /* success */
				break;
			}
			if ((bs >> 30) == 3u) {                   /* error */
				err = rd(bar_addr + bhi + 0x30u);     /* ERRCODE */
				w->poll_err = err;
				w->poll_err_dbg[0] = rd(bar_addr + bhi + 0x34u);  /* ERRDBG1: address the PBL read */
				w->poll_err_dbg[1] = rd(bar_addr + bhi + 0x38u);
				w->poll_err_dbg[2] = rd(bar_addr + bhi + 0x3cu);
				/* read the bank FSR/FAR now (rui:759) */
				w->poll_fsr = rd(cb + SMMU_CB_FSR);
				w->poll_far_lo = rd(cb + 0x60);
				w->poll_far_hi = rd(cb + 0x64);
				w->poll_gfsr = rd(SMMU + SMMU_SGFSR);
				/* PBL diagnostics (rui:781-785) — through the window for addresses > 512 KiB */
				if (w->reset_done) {
					w->pbl[0] = s3d_win_rd(bar_addr, 0x1b000f8u);
					w->pbl[1] = s3d_win_rd(bar_addr, 0x1e22b34u);
					w->pbl[2] = s3d_win_rd(bar_addr, 0x1910008u);
					w->pbl[3] = s3d_win_rd(bar_addr, 0x1e0e238u);
					w->pbl[4] = s3d_win_rd(bar_addr, 0x1f8031cu);
					for (unsigned k = 0; k < 20; k++) {
						w->pbl[5 + k] = s3d_win_rd(bar_addr, 0x1403d58u + 4 * k);
					}
				}
				w->poll_ms = ms;
				w->poll_n = n_polls;
				s3c_stop_dma();
				WL_FAIL(88, "bhi-error");
			}
		next:
			wl_sleep_ms(S3D_BHI_POLL_MS);
		}
		w->poll_ms = ms;
		w->poll_n = n_polls;
		if (ms >= S3D_BHI_TIMEOUT_MS) {
			w->poll_err = rd(bar_addr + bhi + 0x30u);
			w->poll_fsr = rd(cb + SMMU_CB_FSR);
			w->poll_far_lo = rd(cb + 0x60);
			w->poll_far_hi = rd(cb + 0x64);
			w->poll_gfsr = rd(SMMU + SMMU_SGFSR);
			s3c_stop_dma();
			WL_FAIL(88, "bhi-timeout");
		}
		/* success: read EE (should be 1 = SBL) and final status */
		w->poll_st = bs;                             /* BHI STATUS */
		for (uint32_t t = 0; t < S3D_EE_WAIT_MS; t += 10) {
			w->poll_ee = rd(bar_addr + bhi + 0x28u); /* EE: 0 PBL, 1 SBL */
			if (w->poll_ee != 0 && w->poll_ee != 0xffffffffu) {
				break;
			}
			wl_sleep_ms(10);
			w->poll_ms += 10;
		}
		w->poll_fsr = rd(cb + SMMU_CB_FSR);
		w->poll_gfsr = rd(SMMU + SMMU_SGFSR);
	}
	w->step = 88;
	return true;
}

/* Append to line[] (the report functions): never writes outside it, k stays below sizeof(line). */
#ifndef S3_ADD
#define S3_ADD(...) do { \
	if (k < 0) { k = 0; } \
	if (k < (int)sizeof(line) - 1) { \
		int a_ = snprintf(line + k, sizeof(line) - (size_t)k, __VA_ARGS__); \
		if (a_ > 0) { k += a_; } \
	} \
	if (k > (int)sizeof(line) - 1) { k = (int)sizeof(line) - 1; } \
} while (0)
#endif

/* ---- the reply -------------------------------------------------------------------------- */
static int
s3d_report(const struct s3d_run *w, char *reply, size_t reply_len)
{
	char line[640];
	int k = 0;

	k = snprintf(line, sizeof(line),
	    "[PONG_WIFI] s3d w%d st %d %s fl3b %x fl3c %x cb %u smr %u:%x sctlr %x fsr %x "
	    "bar %x bhi %x ee %x ",
	    w->what, w->step, w->why ? w->why : "?", w->fl3b, w->fl3c, w->cb, w->smr, w->smr_val, w->sctlr, w->fsr,
	    w->bar, w->bhi_off, w->ee);
	if (k < 0) {
		k = 0;
	}
	if (k > (int)sizeof(line) - 1) {
		k = (int)sizeof(line) - 1;
	}
	switch (w->what) {
	case 0:
		S3_ADD(
		    "fw %u/%u status %x/%x\n",
		    w->fw_found, w->fw_len, w->bhi_status, w->bhi_err);
		break;
	case 1:
		S3_ADD(
		    "copied %u fw %u/%u dram %u/%u diff %x/%x/%x/%x/%x/%x/%x/%x\n",
		    w->arena_written, w->fw_found, w->fw_len, w->dram_pages, w->arena_written / 4096,
		    w->dram_diff[0], w->dram_diff[1], w->dram_diff[2], w->dram_diff[3],
		    w->dram_diff[4], w->dram_diff[5], w->dram_diff[6], w->dram_diff[7]);
		break;
	case 2:
		S3_ADD(
		    "rst %x mhi %x/%x seq %x bhi-wr intv %x st %x hi %x lo %x sz %x "
		    "poll %ums/%u ee %x st %x fsr %x gfsr %x fl3c>%x",
		    w->reset_done, w->mhictrl, w->mhistatus, w->seq,
		    w->bhi_written[0], w->bhi_written[1], w->bhi_written[2], w->bhi_written[3], w->bhi_written[4],
		    w->poll_ms, w->poll_n, w->poll_ee, w->poll_st, w->poll_fsr, w->poll_gfsr, s3c.flags);
		if (k < 0) {
			k = 0;
		}
		if (w->poll_err) {
			S3_ADD(
			    " err %x dbg %x/%x/%x fsr %x far %x:%x gfsr %x "
			    "pbl %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x %x",
			    w->poll_err, w->poll_err_dbg[0], w->poll_err_dbg[1], w->poll_err_dbg[2],
			    w->poll_fsr, w->poll_far_lo, w->poll_far_hi, w->poll_gfsr,
			    w->pbl[0], w->pbl[1], w->pbl[2], w->pbl[3],
			    w->pbl[4],
			    w->pbl[5], w->pbl[6], w->pbl[7], w->pbl[8], w->pbl[9],
			    w->pbl[10], w->pbl[11], w->pbl[12], w->pbl[13], w->pbl[14],
			    w->pbl[15], w->pbl[16], w->pbl[17], w->pbl[18], w->pbl[19],
			    w->pbl[20], w->pbl[21], w->pbl[22], w->pbl[23], w->pbl[24]);
		}
		S3_ADD( "\n");
		break;
	default:
		S3_ADD( "\n");
		break;
	}
	if (k > 0) {
		pong_ramoops_diagnostic_write(line, k < (int)sizeof(line) ? k : (int)sizeof(line) - 1);
	}
	if (reply && reply_len) {
		strlcpy(reply, line, reply_len);
	}
	return w->step < 0 ? w->step : 0;
}

int
pong_wifi_stage3d(char *reply, size_t reply_len, int what)
{
	struct s3d_run s = { .step = 0, .why = "OK", .what = what };
	int rc;

	if (what != 0 && what != 1 && what != 2) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s3d bad what\n", reply_len);
		}
		return -101;
	}
	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s3d busy\n", reply_len);
		}
		return -100;
	}
	/* 1: pages from `wifiup` + SMMU + BAR (no register is touched). */
	s3b_wmark(1, 0);
	if (!wl_map() || !wl_ptr(SMMU)) {
		s.step = -1;
		s.why = "map";
	} else {
		s.step = 1;
		if (s3d_survey(&s)) {
			switch (what) {
			case 1:
				(void)s3d_copy(&s);
				break;
			case 2:
				(void)s3d_go(&s);
				break;
			default:
				break;
			}
		}
	}
	rc = s3d_report(&s, reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * Stage 4 of the SM-T970 Wi-Fi bring-up: from the secondary boot loader (EE 1, where stage 3d stops) to mission
 * mode (EE 2), the way the Linux MHI host does it for ath11k's QCA6390. USB commands, one class of writes each:
 *   wifis4        reads only: prerequisites, MHI and BHIe registers, the layout below
 *   wifis4 ctx    the MHI context arrays and rings in the arena, then the context base, window and MHICFG
 *                 registers (mhi_init_dev_ctxt + mhi_init_mmio)
 *   wifis4 copy   the whole amss20.bin and the BHIe vector table in the arena, cleaned and compared with DRAM
 *                 (mhi_alloc_bhie_table + mhi_firmware_copy); no device write
 *   wifis4 m0     the event ring doorbells, then MHICTRL state M0 (mhi_ready_state_transition); waits for
 *                 MHISTATUS to show M0
 *   wifis4 go     BHIe TXVECADDR/TXVECSIZE/TXVECDB (mhi_fw_load_bhie); polls TXVECSTATUS and the execution
 *                 environment for at most 5 s
 *   wifis4 poll   reads only: BHIe status, EE, MHISTATUS, the bank's fault registers, and what the chip wrote
 *                 into event ring 0
 * Values and layouts (no code) from Linux v6.6: drivers/bus/mhi/common.h (register offsets, 44-byte contexts,
 * 16-byte ring elements), host/init.c, host/pm.c, host/boot.c, and drivers/net/wireless/ath/ath11k/mhi.c
 * (ath11k_mhi_config_qca6390: 128 channels; 0/1 LOOPBACK on event ring 0, 20/21 IPCR on event ring 1; event
 * rings of 32 and 256 elements on MSI vectors 1 and 2; iova 0..0xffffffff; 512 KiB segments). The same tablet's
 * precedent runs that Linux code unchanged: UniXNU-gts7xlwifi c2aa790 package/T970WifiStack.cpp:753-777 reads
 * the 44-byte contexts it produced, and package/MhiBoot.inc:67-133 is its boot state machine (BSD-2-Clause-Patent).
 * Not done here: the RDDM (crash dump) vector table, and anything past mission mode.
 * Steps: 91 survey, 93 contexts, 94 M0, 95 copy, 96 BHIe, 97 poll. pmsg "[PONG_WIFI] S<step> W<n>" before each write.
 * A failed M0 or BHIe takes the chip off the bus (s3c_stop_dma); nothing is retried.
 */

/* Arena layout (IOVA): 3d's boot loader copy at S3B_IOVA, the whole image after it, then one 64 KiB chunk for
 * everything else. Each ring's base is a multiple of its length, as mhi_alloc_aligned_ring() makes it. */
#define S4_IMG_CHUNK       (S3D_SBL_BYTES / S3B_CHUNK)               /* 8 */
#define S4_CTL_CHUNK       80u
#define S4_IMG_CHUNKS      (S4_CTL_CHUNK - S4_IMG_CHUNK)             /* 72: room for 4.5 MiB */
#define S4_IMG_IOVA        (S3B_IOVA + S4_IMG_CHUNK * S3B_CHUNK)     /* 0xa0080000 */
#define S4_CTL_IOVA        (S3B_IOVA + S4_CTL_CHUNK * S3B_CHUNK)     /* 0xa0500000 */
#define S4_VEC_OFF         0x0000u    /* BHIe vector table: {u64 address, u64 size} per segment */
#define S4_CHAN_OFF        0x1000u    /* 128 channel contexts of 44 bytes */
#define S4_EV_OFF          0x3000u    /* 2 event ring contexts */
#define S4_CMD_OFF         0x4000u    /* 1 command ring context */
#define S4_ER0_OFF         0x5000u
#define S4_ER1_OFF         0x6000u
#define S4_CR0_OFF         0x7000u
#define S4_CTL_END         0x8000u
#define S4_CTX_BYTES       44u        /* u32 x3, then u64 rbase @12, rlen @20, rp @28, wp @36 */
#define S4_EL_BYTES        16u        /* u64 ptr, u32 dword[2] */
#define S4_ER0_LEN         (32u * S4_EL_BYTES)
#define S4_ER1_LEN         (256u * S4_EL_BYTES)
#define S4_CR0_LEN         (128u * S4_EL_BYTES)      /* CMD_EL_PER_RING */
#define S4_SEG_BYTES       0x80000u
#define S4_MAX_SEGS        (S4_IMG_CHUNKS * S3B_CHUNK / S4_SEG_BYTES)    /* 9 */
#define S4_GO_TIMEOUT_MS   5000u
#define S4_M0_TIMEOUT_MS   1000u

_Static_assert(S4_CTL_CHUNK + 1u < S3B_CHUNKS, "the control chunk must lie below the arena's last chunk (the MSI sink page)");

#define S4_F_CTX           1u    /* contexts and context registers written */
#define S4_F_COPIED        2u    /* image and vector table in the arena and DRAM-matched */
#define S4_F_M0REQ         4u    /* MHICTRL M0 written (once per boot) */
#define S4_F_M0            8u    /* MHISTATUS showed M0 */
#define S4_F_GO            16u   /* BHIe doorbell written (once per boot) */

static struct {
	uint32_t flags, segs, seq;
} s4;

struct s4_run {
	int step;
	const char *why;
	int what;
	uint32_t fl3b, fl3c, fl3d, cb, shift, pages;
	uint32_t sctlr, fsr, far, gfsr;                 /* the bank, and sGFSR */
	uint32_t bar, bhi, bhie;
	uint32_t ee, cfg, chdb, erdb, ctrl, status, tx; /* BHI EXECENV, MHICFG, CHDBOFF, ERDBOFF, MHICTRL, MHISTATUS, TXVECSTATUS */
	uint32_t fw_len;
	uint32_t a[8];                                  /* the step's own results */
	uint32_t ms;
	uint32_t er0_rp, er1_rp, ev[8];                 /* event ring read pointers; ring 0's first four elements' dwords */
};

static uint64_t
s4_cb(const struct s4_run *w)
{
	return SMMU + ((uint64_t)(w->pages + w->cb) << w->shift);
}

/* What the chip wrote. DRAM, not the cache: the lines are invalidated right before the read and again after it,
 * so none stays behind (the precedent's way, T970WifiStack.cpp:728-751). An uncached ml_io_map view of every
 * chunk is not possible: 67 of them ran the kernel's I/O map out of space on 11-11 ("kmem_alloc(..., 65536,
 * 0x200041): failed with 3"). */
static void
s4_events(struct s4_run *w)
{
	const uint32_t *u = (const uint32_t *)s3b.chunk[S4_CTL_CHUNK];

	if (!u) {
		return;
	}
	s3b_clean(u + S4_EV_OFF / 4, S4_ER0_OFF + S4_ER0_LEN - S4_EV_OFF);
	w->er0_rp = u[(S4_EV_OFF + 28u) / 4];
	w->er1_rp = u[(S4_EV_OFF + S4_CTX_BYTES + 28u) / 4];
	for (uint32_t i = 0; i < 4; i++) {
		w->ev[2 * i] = u[(S4_ER0_OFF + S4_EL_BYTES * i + 8u) / 4];
		w->ev[2 * i + 1] = u[(S4_ER0_OFF + S4_EL_BYTES * i + 12u) / 4];
	}
	s3b_clean(u + S4_EV_OFF / 4, S4_ER0_OFF + S4_ER0_LEN - S4_EV_OFF);
}

static void
s4_faults(struct s4_run *w)
{
	w->fsr = rd(s4_cb(w) + SMMU_CB_FSR);
	w->far = rd(s4_cb(w) + 0x60);                    /* FAR, low half */
	w->gfsr = rd(SMMU + SMMU_SGFSR);
}

/* ---- 91: the survey, reads only, before every step ------------------------------------------ */
static bool
s4_survey(struct s4_run *w)
{
	struct wl l = { .step = 0 };
	const uint8_t *data = NULL;
	uint32_t id1, len = 0;
	bool writes = w->what == 2 || w->what == 3 || w->what == 5;

	s3b_wmark(91, 0);
	w->fl3b = s3b.flags;
	w->fl3c = s3c.flags;
	w->fl3d = s3d.flags;
	w->cb = s3b.cb;
	if ((w->fl3b & (S3B_F_SMR | S3B_F_BANK | S3B_F_MEM)) != (S3B_F_SMR | S3B_F_BANK | S3B_F_MEM) || w->cb >= 128 ||
	    s3b.chunks != S3B_CHUNKS) {
		WL_FAIL(91, "no-3b");
	}
	if (!(w->fl3d & S3D_F_SENT)) {
		WL_FAIL(91, "no-3d");                       /* run `wifis3d go` first */
	}
	if (writes && (w->fl3c & (S3C_F_MSI | S3C_F_BM | S3C_F_OBSERVED)) != (S3C_F_MSI | S3C_F_BM | S3C_F_OBSERVED)) {
		WL_FAIL(91, "no-3c");                       /* also after s3c_stop_dma() */
	}
	if (!wl_alive(&l)) {
		WL_FAIL(91, "link-not-up");
	}
	if (!wm_link()) {
		WL_FAIL(91, "dll-down");
	}
	w->bar = rd(EP_BAR0) & ~0xfu;
	if (w->bar < WM_MEM_BASE || w->bar > WM_MEM_LAST) {
		WL_FAIL(91, "no-bar");
	}
	if (!wl_ptr(w->bar)) {
		WL_FAIL(91, "bar-map");
	}
	id1 = rd(SMMU + SMMU_IDR1);
	w->shift = (id1 >> 31) ? 16 : 12;
	w->pages = 2u << ((id1 >> 28) & 7u);
	if (!wl_ptr(s4_cb(w))) {
		WL_FAIL(91, "bank-map");
	}
	w->sctlr = rd(s4_cb(w) + SMMU_CB_SCTLR);
	s4_faults(w);
	w->bhi = rd(w->bar + 0x28u);                     /* BHIOFF */
	w->bhie = rd(w->bar + 0x2cu);                    /* BHIEOFF */
	if (!w->bhi || (w->bhi & 3u) || w->bhi >= WL_PAGE - 0x40) {
		WL_FAIL(91, "bhi-off");
	}
	if (!w->bhie || (w->bhie & 3u) || w->bhie >= WL_PAGE - 0x80) {
		WL_FAIL(91, "bhie-off");
	}
	w->ee = rd(w->bar + w->bhi + 0x28u);
	w->cfg = rd(w->bar + 0x10u);
	w->chdb = rd(w->bar + 0x18u);
	w->erdb = rd(w->bar + 0x20u);
	w->ctrl = rd(w->bar + 0x38u);
	w->status = rd(w->bar + 0x48u);
	w->tx = rd(w->bar + w->bhie + 0x44u);
	if (pong_fw_lookup("amss20.bin", &data, &len) == 0 && data) {
		w->fw_len = len;
	}
	if (writes) {
		if (w->sctlr != S3B_SCTLR || (w->fsr & SMMU_FSR_FAULT)) {
			WL_FAIL(91, "bank-gone");
		}
		if (w->ee != 1) {
			WL_FAIL(91, "ee-not-sbl");
		}
	}
	w->step = 91;
	return true;
}

/* ---- 93: contexts and context registers ----------------------------------------------------- */
static bool
s4_ctx(struct s4_run *w)
{
	/* ath11k_mhi_channels_qca6390: number, type (1 to the device, 2 from it), event ring */
	static const uint8_t chan[4][3] = { { 0, 1, 0 }, { 1, 2, 0 }, { 20, 1, 1 }, { 21, 2, 1 } };
	/* ath11k_mhi_events_qca6390: ring offset, length, interrupt moderation (ms), MSI vector */
	static const uint32_t er[2][4] = { { S4_ER0_OFF, S4_ER0_LEN, 0, 1 }, { S4_ER1_OFF, S4_ER1_LEN, 1, 2 } };
	/* mhi_init_mmio's writes, in its order: upper half first; iova_start 0, iova_stop 0xffffffff */
	static const struct { uint32_t off, val; } reg[14] = {
		{ 0x5c, 0 }, { 0x58, S4_CTL_IOVA + S4_CHAN_OFF },    /* CCABAP */
		{ 0x64, 0 }, { 0x60, S4_CTL_IOVA + S4_EV_OFF },      /* ECABAP */
		{ 0x6c, 0 }, { 0x68, S4_CTL_IOVA + S4_CMD_OFF },     /* CRCBAP */
		{ 0x84, 0 }, { 0x80, 0 },                            /* MHICTRLBASE */
		{ 0x9c, 0 }, { 0x98, 0 },                            /* MHIDATABASE */
		{ 0x8c, 0 }, { 0x88, 0xffffffffu },                  /* MHICTRLLIMIT */
		{ 0xa4, 0 }, { 0xa0, 0xffffffffu },                  /* MHIDATALIMIT */
	};
	uint32_t *ctl = (uint32_t *)s3b.chunk[S4_CTL_CHUNK];
	uint32_t bar = w->bar, *p;

	s3b_wmark(93, 0);
	if (s4.flags & S4_F_M0REQ) {
		WL_FAIL(93, "after-m0");                    /* the chip is using them */
	}
	if ((w->ctrl & 2u) || !(w->status & 1u)) {
		WL_FAIL(93, "not-ready");                   /* MHICTRL.RESET clear and MHISTATUS.READY set, as Linux waits for */
	}
	if (!ctl) {
		WL_FAIL(93, "arena-hole");
	}
	for (uint32_t i = S4_CHAN_OFF / 4; i < S4_CTL_END / 4; i++) {
		ctl[i] = 0;                                 /* every other channel: disabled, type 0 */
	}
	for (uint32_t i = 0; i < 4; i++) {
		p = ctl + (S4_CHAN_OFF + S4_CTX_BYTES * chan[i][0]) / 4;
		p[0] = 2u << 8;                             /* chcfg: state disabled, MHI_DB_BRST_DISABLE, pollcfg 0 */
		p[1] = chan[i][1];
		p[2] = chan[i][2];                          /* the ring fields stay 0 until a channel is started */
	}
	for (uint32_t i = 0; i < 2; i++) {
		p = ctl + (S4_EV_OFF + S4_CTX_BYTES * i) / 4;
		p[0] = er[i][2] << 16;                      /* intmod: INTMODT */
		p[1] = 1;                                   /* MHI_ER_TYPE_VALID */
		p[2] = er[i][3];
		p[3] = S4_CTL_IOVA + er[i][0];              /* rbase */
		p[5] = er[i][1];                            /* rlen */
		p[7] = p[3];                                /* rp */
		p[9] = p[3] + er[i][1] - S4_EL_BYTES;       /* wp: every element but one is the chip's to fill */
	}
	p = ctl + S4_CMD_OFF / 4;
	p[3] = p[7] = p[9] = S4_CTL_IOVA + S4_CR0_OFF;
	p[5] = S4_CR0_LEN;
	s3b_clean(ctl, S3B_CHUNK);
	for (unsigned n = 0; n < 14; n++) {
		s3b_wmark(93, n + 1);
		wr(bar + reg[n].off, reg[n].val);
	}
	s3b_wmark(93, 15);
	wr(bar + 0x10u, (rd(bar + 0x10u) & ~0x00ff0000u) | 2u << 16);    /* MHICFG.NER = 2 event rings */
	s3b_wmark(93, 16);
	wr(bar + 0x10u, rd(bar + 0x10u) & ~0xff000000u);                 /* MHICFG.NHWER = 0 */
	w->a[0] = rd(bar + 0x58u);
	w->a[1] = rd(bar + 0x60u);
	w->a[2] = rd(bar + 0x68u);
	w->a[3] = rd(bar + 0x80u);
	w->a[4] = rd(bar + 0x88u);
	w->a[5] = rd(bar + 0xa0u);
	w->a[6] = rd(bar + 0x10u);
	if (w->a[0] != reg[1].val || w->a[1] != reg[3].val || w->a[2] != reg[5].val) {
		WL_FAIL(93, "ctx-rb");
	}
	s4.flags |= S4_F_CTX;
	w->step = 93;
	return true;
}

/* ---- 95: the whole image and the vector table (no device write) ----------------------------- */
static bool
s4_copy(struct s4_run *w)
{
	const uint8_t *fw = NULL;
	uint32_t len = 0, segs, want[4 * S4_MAX_SEGS];
	uint32_t *vec = (uint32_t *)s3b.chunk[S4_CTL_CHUNK];

	s3b_wmark(95, 0);
	if (s4.flags & S4_F_GO) {
		WL_FAIL(95, "already-go");                  /* the chip may be reading it */
	}
	if (pong_fw_lookup("amss20.bin", &fw, &len) != 0 || !fw) {
		WL_FAIL(95, "no-fw");
	}
	if (len < S3D_SBL_BYTES) {
		WL_FAIL(95, "fw-too-small");
	}
	if (len > S4_IMG_CHUNKS * S3B_CHUNK) {
		WL_FAIL(95, "image-too-big");
	}
	if (!vec) {
		WL_FAIL(95, "arena-hole");
	}
	for (uint32_t off = 0, c = S4_IMG_CHUNK; off < len; off += S3B_CHUNK, c++) {
		uint32_t n = len - off < S3B_CHUNK ? len - off : S3B_CHUNK;

		if (!s3b.chunk[c]) {
			WL_FAIL(95, "arena-hole");
		}
		memcpy(s3b.chunk[c], fw + off, n);          /* both ordinary kernel RAM */
		s3b_clean(s3b.chunk[c], n);
	}
	segs = (len + S4_SEG_BYTES - 1u) / S4_SEG_BYTES;
	for (uint32_t i = 0; i < segs; i++) {
		uint32_t left = len - i * S4_SEG_BYTES;

		want[4 * i] = S4_IMG_IOVA + i * S4_SEG_BYTES;
		want[4 * i + 1] = 0;
		want[4 * i + 2] = left < S4_SEG_BYTES ? left : S4_SEG_BYTES;
		want[4 * i + 3] = 0;
		for (unsigned k = 0; k < 4; k++) {
			vec[S4_VEC_OFF / 4 + 4 * i + k] = want[4 * i + k];
		}
	}
	s3b_clean(vec, segs * 16u);
	/* DRAM, not the cache (the precedent's ef128100 was the two disagreeing): every line was just cleaned and
	 * invalidated, so these reads come from DRAM; they are compared with the file and the lines invalidated again.
	 * a[0] differing bytes, a[1] the first one's offset + 1, a[2] differing words of the table. */
	for (uint32_t off = 0, c = S4_IMG_CHUNK; off < len; off += S3B_CHUNK, c++) {
		uint32_t n = len - off < S3B_CHUNK ? len - off : S3B_CHUNK;
		const uint8_t *d = (const uint8_t *)s3b.chunk[c];

		for (uint32_t k = 0; k < n; k++) {
			if (d[k] != fw[off + k]) {
				if (!w->a[0]++) {
					w->a[1] = off + k + 1;
				}
			}
		}
		s3b_clean(d, n);
	}
	for (uint32_t i = 0; i < 4 * segs; i++) {
		if (vec[S4_VEC_OFF / 4 + i] != want[i]) {
			w->a[2]++;
		}
	}
	s3b_clean(vec, segs * 16u);
	w->a[3] = segs;
	w->a[4] = len;
	if (w->a[0] || w->a[2]) {
		WL_FAIL(95, "dram-mismatch");
	}
	s4.segs = segs;
	s4.flags |= S4_F_COPIED;
	w->step = 95;
	return true;
}

/* ---- 94: event ring doorbells, then M0 ------------------------------------------------------- */
static bool
s4_m0(struct s4_run *w)
{
	uint32_t bar = w->bar, db = w->erdb, st = 0;
	uint64_t t0;

	s3b_wmark(94, 0);
	if (!(s4.flags & S4_F_CTX)) {
		WL_FAIL(94, "no-ctx");
	}
	if (s4.flags & S4_F_M0REQ) {
		WL_FAIL(94, "already-m0");
	}
	/* ath11k reads and writes the MHI registers and doorbells straight through the BAR (no window register) */
	if (db < 0x100 || (db & 3u) || db + 16u > S3D_WIN_PAGE || !wl_ptr(bar + db) || !wl_ptr(bar + db + 12u)) {
		WL_FAIL(94, "erdb-off");
	}
	/* mhi_ready_state_transition: each event ring's doorbell = its write pointer (mhi_write_db: upper half first) */
	s3b_wmark(94, 1);
	wr(bar + db + 4u, 0);
	s3b_wmark(94, 2);
	wr(bar + db, S4_CTL_IOVA + S4_ER0_OFF + S4_ER0_LEN - S4_EL_BYTES);
	s3b_wmark(94, 3);
	wr(bar + db + 12u, 0);
	s3b_wmark(94, 4);
	wr(bar + db + 8u, S4_CTL_IOVA + S4_ER1_OFF + S4_ER1_LEN - S4_EL_BYTES);
	s3b_wmark(94, 5);
	wr(bar + 0x38u, (rd(bar + 0x38u) & ~0xff00u) | 2u << 8);        /* MHICTRL.MHISTATE = M0 */
	s4.flags |= S4_F_M0REQ;
	t0 = wl_now_us();
	for (;;) {
		st = rd(bar + 0x48u);
		if (st != 0xffffffffu && ((st & 4u) || ((st >> 8) & 0xffu) == 2u)) {
			break;                                  /* SYSERR, or state M0 */
		}
		if (wl_now_us() - t0 >= S4_M0_TIMEOUT_MS * 1000ull) {
			break;
		}
		wl_sleep_ms(1);
	}
	w->ms = (uint32_t)((wl_now_us() - t0) / 1000u);
	/* the chip reports its state and execution environment in event ring 0: up to 200 ms for the first one */
	for (unsigned t = 0; t < 40; t++) {
		s4_events(w);
		if (w->er0_rp != S4_CTL_IOVA + S4_ER0_OFF) {
			break;
		}
		wl_sleep_ms(5);
	}
	w->a[0] = rd(bar + 0x38u);
	w->a[1] = st;
	w->ee = rd(bar + w->bhi + 0x28u);
	s4_faults(w);
	if (st == 0xffffffffu || (st & 4u) || ((st >> 8) & 0xffu) != 2u) {
		s3c_stop_dma();
		w->step = -94;
		w->why = (st != 0xffffffffu && (st & 4u)) ? "syserr" : "m0-timeout";
		return false;
	}
	s4.flags |= S4_F_M0;
	w->step = 94;
	return true;
}

/* ---- 96/97: BHIe status and the execution environment, for at most limit_ms ------------------ */
static bool
s4_wait(struct s4_run *w, int step, uint32_t limit_ms)
{
	uint32_t bar = w->bar, tx, ee;
	uint64_t t0 = wl_now_us();
	bool mine, failed;

	for (;;) {
		tx = rd(bar + w->bhie + 0x44u);              /* TXVECSTATUS: sequence 29:0, status 31:30 */
		ee = rd(bar + w->bhi + 0x28u);
		mine = tx != 0xffffffffu && (tx & 0x3fffffffu) == s4.seq;
		failed = mine && (tx >> 30) == 3u;
		if (failed || ee == 2u || ee == 4u || wl_now_us() - t0 >= limit_ms * 1000ull) {
			break;
		}
		wl_sleep_ms(1);
	}
	w->ms = (uint32_t)((wl_now_us() - t0) / 1000u);
	w->tx = tx;
	w->ee = ee;
	w->status = rd(bar + 0x48u);
	s4_faults(w);
	s4_events(w);
	for (unsigned i = 0; i < 4; i++) {
		w->a[i] = rd(bar + w->bhi + 0x30u + 4u * i);   /* BHI ERRCODE, ERRDBG1..3 */
	}
	if (failed) {
		s3c_stop_dma();
		w->step = -step;
		w->why = "bhie-error";
		return false;
	}
	w->why = (ee == 2u || ee == 4u) ? "mission" : (mine && (tx >> 30) == 2u) ? "waiting-ee" : "in-progress";
	w->step = step;
	return true;
}

static bool
s4_go(struct s4_run *w)
{
	uint32_t bar = w->bar, seq = (uint32_t)(wl_now_us() & 0x3fffffffu);

	s3b_wmark(96, 0);
	if (!(s4.flags & S4_F_COPIED)) {
		WL_FAIL(96, "not-copied");
	}
	if (!(s4.flags & S4_F_M0)) {
		WL_FAIL(96, "no-m0");
	}
	if (s4.flags & S4_F_GO) {
		WL_FAIL(96, "already-go");
	}
	s4.seq = seq ? seq : 1;
	/* mhi_fw_load_bhie: the vector table's address (upper half first), its size in bytes, the doorbell */
	s3b_wmark(96, 1);
	wr(bar + w->bhie + 0x30u, 0);
	s3b_wmark(96, 2);
	wr(bar + w->bhie + 0x2cu, S4_CTL_IOVA + S4_VEC_OFF);
	s3b_wmark(96, 3);
	wr(bar + w->bhie + 0x34u, s4.segs * 16u);
	s3b_wmark(96, 4);
	wr(bar + w->bhie + 0x3cu, s4.seq);
	s4.flags |= S4_F_GO;
	return s4_wait(w, 96, S4_GO_TIMEOUT_MS);
}

static bool
s4_poll(struct s4_run *w)
{
	s3b_wmark(97, 0);
	if (!(s4.flags & S4_F_CTX)) {
		WL_FAIL(97, "not-started");                 /* nothing to read before `wifis4 ctx` */
	}
	return s4_wait(w, 97, 0);
}

/* ---- the reply ------------------------------------------------------------------------------ */
static int
s4_report(const struct s4_run *w, char *reply, size_t reply_len)
{
	char line[640];
	int k = 0;

	S3_ADD("[PONG_WIFI] s4 w%d st %d %s fl %x/%x/%x/%x sctlr %x fsr %x far %x gfsr %x ee %x ctrl %x status %x ",
	    w->what, w->step, w->why ? w->why : "?", w->fl3b, w->fl3c, w->fl3d, s4.flags, w->sctlr, w->fsr, w->far,
	    w->gfsr, w->ee, w->ctrl, w->status);
	switch (w->what) {
	case 0:
		S3_ADD("cfg %x chdb %x erdb %x bhi %x bhie %x tx %x fw %u img %x ctl %x sink %x\n", w->cfg, w->chdb,
		    w->erdb, w->bhi, w->bhie, w->tx, w->fw_len, S4_IMG_IOVA, S4_CTL_IOVA, S3B_SINK);
		break;
	case 2:
		S3_ADD("cca %x eca %x crc %x ctlbase %x ctllimit %x datalimit %x cfg %x>%x\n", w->a[0], w->a[1], w->a[2],
		    w->a[3], w->a[4], w->a[5], w->cfg, w->a[6]);
		break;
	case 4:
		S3_ADD("segs %u len %u diff %u first %x vec %u\n", w->a[3], w->a[4], w->a[0], w->a[1], w->a[2]);
		break;
	case 3:
		S3_ADD("erdb %x m0 %ums ctrl %x status %x er0 rp %x ev %x/%x %x/%x %x/%x %x/%x er1 rp %x\n", w->erdb,
		    w->ms, w->a[0], w->a[1], w->er0_rp, w->ev[0], w->ev[1], w->ev[2], w->ev[3], w->ev[4], w->ev[5],
		    w->ev[6], w->ev[7], w->er1_rp);
		break;
	default:
		S3_ADD("seq %x tx %x %ums er0 rp %x ev %x/%x %x/%x %x/%x %x/%x er1 rp %x err %x dbg %x/%x/%x\n", s4.seq,
		    w->tx, w->ms, w->er0_rp, w->ev[0], w->ev[1], w->ev[2], w->ev[3], w->ev[4], w->ev[5], w->ev[6],
		    w->ev[7], w->er1_rp, w->a[0], w->a[1], w->a[2], w->a[3]);
		break;
	}
	if (k > 0) {
		pong_ramoops_diagnostic_write(line, k);
	}
	if (reply && reply_len) {
		strlcpy(reply, line, reply_len);
	}
	return w->step < 0 ? w->step : 0;
}

int
pong_wifi_stage4(char *reply, size_t reply_len, int what)
{
	struct s4_run s = { .step = 0, .why = "OK", .what = what };
	int rc;

	if (what != 0 && (what < 2 || what > 6)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s4 bad what\n", reply_len);
		}
		return -101;
	}
	if (__atomic_exchange_n(&wl_busy, 1, __ATOMIC_ACQUIRE)) {
		if (reply && reply_len) {
			strlcpy(reply, "[PONG_WIFI] s4 busy\n", reply_len);
		}
		return -100;
	}
	s3b_wmark(1, 0);
	if (!wl_map() || !wl_ptr(SMMU)) {
		s.step = -1;
		s.why = "map";
	} else if (s4_survey(&s)) {
		switch (what) {
		case 2:
			(void)s4_ctx(&s);
			break;
		case 3:
			(void)s4_m0(&s);
			break;
		case 4:
			(void)s4_copy(&s);
			break;
		case 5:
			(void)s4_go(&s);
			break;
		case 6:
			(void)s4_poll(&s);
			break;
		default:
			break;
		}
	}
	rc = s4_report(&s, reply, reply_len);
	__atomic_store_n(&wl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/* ---- for the ath11k stack's board file (pong_wifi_stack.c) ------------------------------------ */
volatile void *pong_wifi_ep_cfg(unsigned int off);
void pong_wifi_stack_table(uint64_t table_pa);

/*
 * The endpoint's configuration space, one of the windows `wifiup` mapped. Only while the link is up: a request
 * with no link is never answered and stalls the bus (rui T970WifiStack.cpp), which looks like a whole-tablet hang
 * with no panic (11-17 half95f1 after `s3b w3`). Checked on the root port's own registers (no request on the
 * wire): GDSC and clocks running, PARF LTSSM enable, DBI link up, data link layer active. Any LTSSM state of a
 * trained link passes (L1 wakes up for the request). The first refusals go to pmsg with what was seen.
 */
static bool
wl_link_ok(uint32_t r[6])       /* gdsc, halt, ltssm, dbg0, dbg1, lnk as seen */
{
	r[0] = r[1] = r[2] = r[3] = r[4] = r[5] = 0;
	if (!wl_is_up || !((r[0] = rd(GCC_PCIE0_GDSCR)) & (1u << 31)) || ((r[1] = wl_halt()) & (WL_HALT_PARF | WL_HALT_DBI))) {
		return false;
	}
	r[2] = rd(PARF_LTSSM);
	r[3] = rd(DBI_DEBUG0);
	r[4] = rd(DBI_DEBUG1);
	r[5] = rd(DBI_LNKCTL);
	return (r[2] & (1u << 8)) && (r[4] & (1u << 4)) && (r[5] & (1u << 29));
}

volatile void *
pong_wifi_ep_cfg(unsigned int off)
{
	static unsigned refused;
	uint32_t r[6];

	if (off >= 4096u) {
		return NULL;
	}
	if (wl_link_ok(r)) {
		return (volatile void *)wl_ptr(CFGSPACE + off);
	}
	if (refused++ < 4) {
		char line[160];
		int n = snprintf(line, sizeof(line),
		    "[PONG_WIFI] epcfg nolink nolink off %x up %d gdsc %x halt %x ltssm %x dbg0 %x dbg1 %x lnk %x\n",
		    off, wl_is_up, r[0], r[1], r[2], r[3], r[4], r[5]);

		if (n > 0) {
			pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
		}
	}
	return NULL;
}

/* For the ath11k worker before each step (it touches BAR0 then): 1 while the link is up, else 0 with the registers seen
 * written into `why`. The same root-port reads as pong_wifi_ep_cfg(), none of them a request on the wire. */
int pong_wifi_link_ok(char *why, size_t cap);
int
pong_wifi_link_ok(char *why, size_t cap)
{
	uint32_t r[6];

	if (wl_link_ok(r)) {
		return 1;
	}
	if (why && cap) {
		(void)snprintf(why, cap, "linklost linklost up %d gdsc %x halt %x ltssm %x dbg0 %x dbg1 %x lnk %x",
		    wl_is_up, r[0], r[1], r[2], r[3], r[4], r[5]);
	}
	return 0;
}

/* The table `wifis3b bank` loads into TTBR0 instead of the test arena's; set before the bank is programmed. */
void
pong_wifi_stack_table(uint64_t table_pa)
{
	s3b_stack_tpa = table_pa;
}
#endif
