/* SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * SM-T970 (SM8250 / kona, Galaxy Tab S7+) panel backlight through the DSI0 command FIFO,
 * first stage: a USB-only probe that changes brightness with three DCS writes over the link the
 * boot loader left running. Runs ONLY when the USB CDC-ACM command `bl` asks; never runs at boot.
 *
 *   `bl`            (mode 0)  read-only: the DSI0 registers the transfer uses, plus the hardware
 *                             version. Zero register writes.
 *   `bl <10..2047>` (mode 1)  send Samsung's normal-level DCS sequence for that DBV once:
 *                             68 19 20 00 14  ->  51 DBV[7:0] DBV[10:8]  ->  53 20
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/BacklightProbe.cpp (sendPacket :84-123, register offsets :57-59, writeBrightness
 *   :142-152, why the DCS 0x52 read-back was dropped :275-276) and package/BacklightCore.h
 *   (header/flags :36-51, long-write packing :55-68, DBV byte order :71-75, level range :20-22).
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 *
 * The transfer discipline follows the same panel on this board (both are dsi_cmd_mode and the
 * packet grammar is identical), and the same controller family on this kernel (bsd/dev/pong_gpu_probe.c:
 * one ml_io_map window, strict volatile 32-bit access, no memcpy/memmove on Device memory, a
 * "[PONG_BL] W<n>" pmsg line before every MMIO write, bounded polling, no panic, no unbounded wait).
 *
 * Safety of reading DSI0 at all: the running framebuffer is still scanned out through this same
 * controller (the boot loader's pipeline; MDP and the command engine both live on ae94000), so its
 * control block is powered and clocked and a read cannot hang the bus. That is the only reason a
 * read-only `bl` is offered without a power/clock pre-check. DSI1 (0xae96000, DTS:23190) is NEVER
 * read or written here: if its clock/PHY is off, the first access can hang or silently reset the
 * SoC. Whether DSI1 is ever needed is not settled -- the S6TUUM3 node carries `dsi-ctrl-num =
 * <0>` (DTS:22772) and mainline drives DSI0 only (gts7xl-panel-ctl.c:18), so the assumption here is
 * DSI0 alone suffices.
 *
 * Not done here on purpose: the DCS 0x52 read-back (a bus turnaround halted this SoC in rui's
 * v84-v86, BacklightProbe.cpp:275-276), any PLL/PHY/clock configuration, DMA buffers, and SMMU
 * mappings. The TPG FIFO path needs none of those (BacklightProbe.cpp:11-16).
 */
#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);
extern uint64_t mach_absolute_time(void);

int pong_backlight_usb(char *reply, size_t reply_cap, int mode, uint32_t level);
int pong_backlight_set_dbv(uint32_t dbv);
void pong_backlight_svc_state(uint32_t state, uint32_t ms);
void pong_panel_power_request(uint64_t state);
int pong_panel_is_off(void);
int pong_panel_power_last(void);

/* ---- addresses ---------------------------------------------------------------------------- */
/* One 0x4000 window at ae94000 (one ml_io_map call). Every register this file touches is inside the
 * first 0x400 bytes of the window (the DSI0 control block, DTS:23146). The window also covers DSI0's
 * PHY (ae94400) and PLL (ae94900) and the start of DSI1 (ae96000); mapping them costs nothing and
 * none of them is ever accessed, so the extent is harmless while the offsets stay below 0x400. */
#define BL_DSI0_PHYS             0xae94000UL
#define BL_DSI0_WINDOW           0x4000UL
#define BL_REG_HW_VERSION        0x000u
#define BL_REG_CTRL              0x004u
#define BL_REG_STATUS            0x008u
#define BL_REG_DMA_CTRL          0x03cu
#define BL_REG_DMA_LEN           0x04cu
#define BL_REG_SW_TRIGGER        0x090u
#define BL_REG_INT_CTRL          0x110u
#define BL_REG_TPG_CTRL          0x15cu
#define BL_REG_TPG_INIT          0x17cu
#define BL_REG_TPG_FIFO_RESET    0x1ecu

/* ---- bit fields (BacklightProbe.cpp:60) ---------------------------------------------------- */
#define BL_STATUS_MDP_BUSY       (1u << 2)          /* command-mode MDP busy: a packet is in flight */
#define BL_INT_DMA_DONE          (1u << 0)          /* transfer-complete (read: sticky; write 1 clears) */
#define BL_INT_CLEAR_ERRORS      ((1u << 24) | (1u << 28)) /* W1C only our command-error/signature bits */

/* TPG enable (bit 1) | FIFO mode (bit 2) | custom command pattern (bits 17:16 = 3),
 * BacklightProbe.cpp:95; PongBacklight.cpp:107 uses the same (3<<16) | mode. */
#define BL_TPG_FIFO              ((1u << 1) | (1u << 2) | (3u << 16))
#define BL_DMA_EMBEDDED          (1u << 28)         /* embedded (FIFO) command packet -- rui :103 */

/* ---- DCS / level facts (BacklightCore.h:19-27) --------------------------------------------- */
#define BL_DCS_BRIGHTNESS        0x51u
#define BL_DCS_CONTROL           0x53u
#define BL_DBV_MIN               10u               /* candela_map_table_revA bl_level 0  -> DBV 10, 2 nits */
#define BL_DBV_MAX               2047u             /* candela_map_table_revA bl_level 255 -> DBV 2047, 420 nits */

/* ---- timeouts (BacklightProbe.cpp:64) ------------------------------------------------------ */
#define BL_IDLE_TIMEOUT_US       20000u
#define BL_DONE_TIMEOUT_US       50000u

/* ---- state -------------------------------------------------------------------------------- */
static vm_offset_t g_bl_dsi;
static int g_bl_busy;   /* one in-flight transfer guard (USB `bl` and the iOS service share the FIFO) */
static int g_bl_quiet;  /* set while the iOS service sends: no per-write pmsg marker (a slider drag would fill pmsg) */
/* The iOS service, for the USB `bl` reply. state: 0 not started (no pong_backlight=1), 1 waiting for the native
 * class, 2 the class never appeared, 3 class found, 4 the service failed to start, 5 registered; ms: the wait.
 * sets/fail/last: requests that reached pong_backlight_set_dbv, how many did not go out, the last value. */
static uint32_t g_bl_svc_state, g_bl_svc_ms, g_bl_svc_sets, g_bl_svc_fail, g_bl_svc_last;
/* The window server's display power requests (framebuffer selector 12), for the USB `bl` reply: how many, the last
 * value, and -- only with boot-arg pong_fb_power=1 -- DCS display-off/on packets sent and failed, panel now off. */
static uint32_t g_pw_reqs, g_pw_last = ~0u, g_pw_sent, g_pw_fail;
static int g_pw_off;

/* ---- small helpers ------------------------------------------------------------------------ */
/* Strict 32-bit volatile helpers with barriers; no memcpy/memmove on Device memory. */
static inline uint32_t
bl_rd32(uint32_t byte_off)
{
	uint32_t val = *(volatile uint32_t *)(g_bl_dsi + byte_off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return val;
}

static inline void
bl_wr32_raw(uint32_t byte_off, uint32_t val)
{
	*(volatile uint32_t *)(g_bl_dsi + byte_off) = val;
	__asm__ volatile("dsb sy" ::: "memory");
}

static void
bl_pmsg(const char *line)
{
	int len = 0;

	if (!line) {
		return;
	}
	while (line[len] != '\0') {
		len++;
	}
	if (len > 0) {
		pong_ramoops_diagnostic_write(line, len);
		__asm__ volatile("dsb sy" ::: "memory");
	}
}

/*
 * Log "[PONG_BL] W<n>" to pmsg BEFORE every MMIO write (the discipline of wl_mark / gpu_probe_wmark),
 * so a bus hang or silent SoC reset identifies the exact write. For one packet the writes run:
 *   1  INT_CTRL     clear a stale DMA-done (W1C; the enable mask is preserved)
 *   2  TPG_CTRL     FIFO mode
 *   3..3+n-1        TPG_INIT, one word per packet word (+1 extra 0 word when n is odd)
 *   then DMA_CTRL (embedded), DMA_LEN, SW_TRIGGER = 1,
 *   then INT_CTRL (clear done), TPG_CTRL = 0, DMA_CTRL restore, TPG_FIFO_RESET = 1, = 0.
 * <n> advances by one per write across the whole `bl` call, starting at 1.
 */
static void
bl_wmark(unsigned int step)
{
	char line[24];

	if (g_bl_quiet) {
		return;
	}
	int n = snprintf(line, sizeof(line), "[PONG_BL] W%u\n", step);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
		__asm__ volatile("dsb sy" ::: "memory");
	}
}

static void
bl_wr32(uint32_t byte_off, uint32_t val, unsigned int step)
{
	bl_wmark(step);
	bl_wr32_raw(byte_off, val);
}

/* Microsecond spin (mach_absolute_time), as gpu_probe_spin_us: delay_for_interval sleeps on a timer. */
static uint64_t
bl_now_us(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

static void
bl_spin_us(uint32_t us)
{
	uint64_t end = bl_now_us() + us;

	while (bl_now_us() < end) {
	}
}

/* DCS long-write header word (BacklightCore.h:36-38): byte 0..1 = word count, byte 2 = 0x39,
 * byte 3 = flags (bit 6 payload present -> 1<<30, bit 7 last command -> 1<<31). */
static uint32_t
bl_long_header(uint32_t bytes)
{
	return (1u << 30) | (1u << 31) | (0x39u << 16) | (bytes & 0xffffu);
}

/* Pack a DCS long write into words little-endian, padded with 0xff (BacklightCore.h:55-68).
 * Returns the word count, 0 if it does not fit. */
static unsigned int
bl_pack(const uint8_t *bytes, unsigned int count, uint32_t *words, unsigned int room)
{
	const unsigned int payload_words = (count + 3u) / 4u;

	if (!count || 1u + payload_words > room) {
		return 0;
	}
	words[0] = bl_long_header(count);
	for (unsigned int w = 0; w < payload_words; w++) {
		uint32_t word = 0;

		for (unsigned int b = 0; b < 4; b++) {
			const unsigned int i = w * 4u + b;

			word |= (uint32_t)(i < count ? bytes[i] : 0xffu) << (8u * b);
		}
		words[1 + w] = word;
	}
	return 1u + payload_words;
}

/*
 * One packet through the TPG FIFO, following BacklightProbe.cpp sendPacket :84-123 exactly.
 *
 * Competition with the MDP frame engine is avoided the way the precedent does it, not by masking
 * CPU interrupts: (a) STATUS bit 2 (MDP busy) is polled until clear before the FIFO is taken, so an
 * in-flight frame/packet wins and we wait; (b) the INT_CTRL writes are read-modify-write that only
 * W1C the done/error status bits and leave the interrupt ENABLE mask untouched, so the display's own
 * interrupt configuration is never disturbed (rui :94, :112). No CPU interrupt is disabled because
 * completion is polled, not interrupt-driven, and the transfer retires within the 50 ms bound.
 *
 * On EVERY return the DMA_CTRL/TPG_CTRL registers are restored to their pre-packet values: the
 * display keeps scanning out through this controller, and rui measured that leaving embedded mode
 * set stopped the boot a few seconds later (:98-99). The restore runs inside this function on the
 * timeout path too. The only early return that has not written anything is the idle-timeout, where
 * there is nothing to restore.
 *
 * Returns 0 on success, -1 if the command path stayed busy (idle timeout), -2 if the DMA-done
 * interrupt never came (done timeout; DMA_CTRL/TPG_CTRL already restored).
 */
static int
bl_send(const uint32_t *words, unsigned int count, unsigned int *step)
{
	bool idle = false;
	unsigned int waited;

	for (waited = 0; waited < BL_IDLE_TIMEOUT_US; waited += 2) {
		if ((bl_rd32(BL_REG_STATUS) & BL_STATUS_MDP_BUSY) == 0) {
			idle = true;
			break;
		}
		bl_spin_us(2);
	}
	if (!idle) {
		return -1;                              /* nothing written yet: nothing to restore */
	}

	/* W1C a stale DMA-done; the ~(1<<24|1<<28) leaves the interrupt enable mask alone. */
	bl_wr32(BL_REG_INT_CTRL,
	    (bl_rd32(BL_REG_INT_CTRL) & ~BL_INT_CLEAR_ERRORS) | BL_INT_DMA_DONE, (*step)++);
	bl_wr32(BL_REG_TPG_CTRL, BL_TPG_FIFO, (*step)++);
	for (unsigned int i = 0; i < count; i++) {
		bl_wr32(BL_REG_TPG_INIT, words[i], (*step)++);
	}
	if (count & 1u) {
		bl_wr32(BL_REG_TPG_INIT, 0, (*step)++);    /* the extra DWORD the hardware wants */
	}

	const uint32_t dma_before = bl_rd32(BL_REG_DMA_CTRL);
	uint32_t dma = dma_before & ~((1u << 31) | (1u << 30) | (1u << 26));
	dma |= BL_DMA_EMBEDDED;
	bl_wr32(BL_REG_DMA_CTRL, dma, (*step)++);
	bl_wr32(BL_REG_DMA_LEN, count * 4u, (*step)++);
	bl_wr32(BL_REG_SW_TRIGGER, 1u, (*step)++);

	bool done = false;
	for (waited = 0; waited < BL_DONE_TIMEOUT_US; waited += 20) {
		if (bl_rd32(BL_REG_INT_CTRL) & BL_INT_DMA_DONE) {
			done = true;
			break;
		}
		bl_spin_us(20);
	}

	/* Restore in every case, timeout included (the display still drives this controller). */
	bl_wr32(BL_REG_INT_CTRL,
	    (bl_rd32(BL_REG_INT_CTRL) & ~BL_INT_CLEAR_ERRORS) | BL_INT_DMA_DONE, (*step)++);
	bl_wr32(BL_REG_TPG_CTRL, 0, (*step)++);
	bl_wr32(BL_REG_DMA_CTRL, dma_before, (*step)++);
	bl_wr32(BL_REG_TPG_FIFO_RESET, 1u, (*step)++);
	bl_spin_us(1);
	bl_wr32(BL_REG_TPG_FIFO_RESET, 0, (*step)++);
	return done ? 0 : -2;
}

int
pong_backlight_usb(char *reply, size_t reply_cap, int mode, uint32_t level)
{
	if (!reply || reply_cap == 0) {
		return -1;
	}
	reply[0] = '\0';

	if (!g_bl_dsi) {
		g_bl_dsi = ml_io_map(BL_DSI0_PHYS, BL_DSI0_WINDOW);
	}
	if (!g_bl_dsi) {
		snprintf(reply, reply_cap, "[PONG_BL] map ae94000 failed\n");
		bl_pmsg(reply);
		return -1;
	}

	if (mode == 0) {
		/* Read-only survey: the controllers affected by a later write, plus the version.
		 * No MMIO write; the pmsg line below is ramoops, not the DSI hardware. */
		const uint32_t hw = bl_rd32(BL_REG_HW_VERSION);
		const uint32_t ctrl = bl_rd32(BL_REG_CTRL);
		const uint32_t status = bl_rd32(BL_REG_STATUS);
		const uint32_t dma = bl_rd32(BL_REG_DMA_CTRL);
		const uint32_t intr = bl_rd32(BL_REG_INT_CTRL);
		const uint32_t tpg = bl_rd32(BL_REG_TPG_CTRL);

		snprintf(reply, reply_cap,
		    "[PONG_BL] rd hw=%08x ctrl=%08x status=%08x dma=%08x int=%08x tpg=%08x svc=%u/%ums sets=%u fail=%u last=%u "
		    "pwr=%u/%d sent=%u fail=%u off=%d\n",
		    hw, ctrl, status, dma, intr, tpg, g_bl_svc_state, g_bl_svc_ms, g_bl_svc_sets, g_bl_svc_fail, g_bl_svc_last,
		    g_pw_reqs, (int)g_pw_last, g_pw_sent, g_pw_fail, g_pw_off);
		bl_pmsg(reply);
		return 0;
	}

	if (mode == 1) {
		if (level < BL_DBV_MIN || level > BL_DBV_MAX) {
			snprintf(reply, reply_cap,
			    "[PONG_BL] set dbv=%u rejected (dbv must be %u..%u)\n",
			    level, BL_DBV_MIN, BL_DBV_MAX);
			bl_pmsg(reply);
			return -2;
		}

		/*
		 * Go/no-go before any write, the predicate PongBacklight.cpp:343 uses at handoff:
		 * the version word must be neither 0 nor all-ones (a dead or unmapped link reads both),
		 * DSI_EN (CTRL bit 0) must be set, and the pattern engine must not already be active.
		 * mainline additionally expects CTRL == 0x1f5 (gts7xl-panel-ctl.c:26); the raw value is
		 * in the reply so the owner can judge without that equality baked in.
		 */
		const uint32_t hw = bl_rd32(BL_REG_HW_VERSION);
		const uint32_t ctrl = bl_rd32(BL_REG_CTRL);
		const uint32_t tpg_before = bl_rd32(BL_REG_TPG_CTRL);
		const uint32_t dma_before = bl_rd32(BL_REG_DMA_CTRL);

		if (!hw || hw == ~0u || (ctrl & 1u) == 0 || (tpg_before & 1u) != 0) {
			snprintf(reply, reply_cap,
			    "[PONG_BL] set dbv=%u no-go hw=%08x ctrl=%08x tpg=%08x\n",
			    level, hw, ctrl, tpg_before);
			bl_pmsg(reply);
			return -3;
		}

		/* Three DCS long writes in Samsung's order (writeBrightness :142-152; DTS:22744):
		 * 68 19 20 00 14, then 51 DBV[7:0] DBV[10:8], then 53 20. */
		static const uint8_t gamma[] = { 0x68, 0x19, 0x20, 0x00, 0x14 };
		const uint8_t dbv[3] = {
			BL_DCS_BRIGHTNESS,
			(uint8_t)(level & 0xffu),
			(uint8_t)((level >> 8) & 0x7u),
		};
		const uint8_t control[2] = { BL_DCS_CONTROL, 0x20 };

		uint32_t words[4];
		unsigned int step = 1;
		unsigned int sent = 0;
		int rc;

		if (__atomic_exchange_n(&g_bl_busy, 1, __ATOMIC_ACQUIRE)) {
			snprintf(reply, reply_cap, "[PONG_BL] set dbv=%u busy (the iOS service is sending)\n", level);
			return -5;
		}
		bl_pmsg("[PONG_BL] set\n");
		rc = bl_send(words, bl_pack(gamma, (unsigned)sizeof gamma, words, 4), &step);
		if (rc) {
			goto done;
		}
		sent++;
		rc = bl_send(words, bl_pack(dbv, 3u, words, 4), &step);
		if (rc) {
			goto done;
		}
		sent++;
		rc = bl_send(words, bl_pack(control, 2u, words, 4), &step);
		if (rc) {
			goto done;
		}
		sent++;

done:
	{
		const uint32_t dma_after = bl_rd32(BL_REG_DMA_CTRL);
		const uint32_t tpg_after = bl_rd32(BL_REG_TPG_CTRL);
		const uint32_t intr = bl_rd32(BL_REG_INT_CTRL);

		/* dma/tpg show the value before the run and after (must be equal -- the display lives here);
		 * pkt/step name the first packet that failed, or 3/3 and the last write when all took. */
		snprintf(reply, reply_cap,
		    "[PONG_BL] set dbv=%u pkt=%u/3 step=%u rc=%d hw=%08x ctrl=%08x "
		    "dma=%08x>%08x int=%08x tpg=%08x>%08x\n",
		    level, sent, step, rc,
		    hw, ctrl, dma_before, dma_after, intr, tpg_before, tpg_after);
		bl_pmsg(reply);
		__atomic_store_n(&g_bl_busy, 0, __ATOMIC_RELEASE);
		return rc ? -4 : 0;
	}
	}

	snprintf(reply, reply_cap, "[PONG_BL] mode %d unsupported\n", mode);
	bl_pmsg(reply);
	return -1;
}

/*
 * The iOS-facing entry point: set the panel DBV once, reusing the same bl_send/bl_pack transport
 * as the USB `bl` command (no second transmitter). The service calls this from its work loop; the
 * USB command calls pong_backlight_usb from the CDC-ACM thread. The TPG FIFO is not reentrant, so
 * a single atomic in-flight guard serializes the two callers: a second caller returns -2 instead
 * of corrupting a transfer in progress.
 *
 * Returns 0 on success, -1 if the DBV is out of range or the link is not ready, -2 if a transfer
 * is already in flight, -3 if a packet failed. On failure one pmsg line is left and the caller
 * keeps accepting requests (no panic, no unbounded wait).
 */
void
pong_backlight_svc_state(uint32_t state, uint32_t ms)
{
	g_bl_svc_state = state;
	g_bl_svc_ms = ms;
}

int
pong_backlight_set_dbv(uint32_t dbv)
{
	g_bl_svc_sets++;
	g_bl_svc_last = dbv;
	if (dbv < BL_DBV_MIN || dbv > BL_DBV_MAX) {
		g_bl_svc_fail++;
		return -1;
	}
	if (__atomic_exchange_n(&g_bl_busy, 1, __ATOMIC_ACQUIRE)) {
		g_bl_svc_fail++;
		return -2;
	}
	g_bl_quiet = 1;
	if (!g_bl_dsi) {
		g_bl_dsi = ml_io_map(BL_DSI0_PHYS, BL_DSI0_WINDOW);
	}
	int rc = -1;
	if (!g_bl_dsi) {
		bl_pmsg("[PONG_BL] svc map ae94000 failed\n");
	} else {
		const uint32_t hw = bl_rd32(BL_REG_HW_VERSION);
		const uint32_t ctrl = bl_rd32(BL_REG_CTRL);
		const uint32_t tpg_before = bl_rd32(BL_REG_TPG_CTRL);

		if (!hw || hw == ~0u || (ctrl & 1u) == 0 || (tpg_before & 1u) != 0) {
			rc = -1;
		} else {
			static const uint8_t gamma[] = { 0x68, 0x19, 0x20, 0x00, 0x14 };
			const uint8_t dbv_bytes[3] = {
				BL_DCS_BRIGHTNESS,
				(uint8_t)(dbv & 0xffu),
				(uint8_t)((dbv >> 8) & 0x7u),
			};
			const uint8_t control[2] = { BL_DCS_CONTROL, 0x20 };
			uint32_t words[4];
			unsigned int step = 1;

			rc = 0;
			if (bl_send(words, bl_pack(gamma, (unsigned)sizeof gamma, words, 4), &step)) {
				rc = -3;
			} else if (bl_send(words, bl_pack(dbv_bytes, 3u, words, 4), &step)) {
				rc = -3;
			} else if (bl_send(words, bl_pack(control, 2u, words, 4), &step)) {
				rc = -3;
			}
			if (rc) {
				char line[64];
				int n = snprintf(line, sizeof(line), "[PONG_BL] svc set dbv=%u rc=%d step=%u\n",
				    dbv, rc, step);

				if (n > 0) {
					pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
				}
			}
		}
	}
	if (rc) {
		g_bl_svc_fail++;
	}
	g_bl_quiet = 0;
	__atomic_store_n(&g_bl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}

/*
 * The window server asked for the display to be powered off or on (IOMobileFramebuffer selector 12, its first
 * scalar). Always counted and remembered for the USB `bl` reply, so a locked/unlocked device shows what value
 * backboardd really sends. Only with boot-arg pong_fb_power=1 is the panel told: MIPI DCS 0x28 (display off) for 0,
 * 0x29 (display on) for anything else, on a change only, through the same FIFO transport and in-flight guard as the
 * brightness writes. Display off keeps the panel initialised (no sleep-in, no reset), so 0x29 alone brings it back.
 * ponytail: value semantics (0 = off) assumed until the counters confirm it on the device; default off for that.
 */
void
pong_panel_power_request(uint64_t state)
{
	static int enabled = -1;
	const int off = state == 0;

	g_pw_reqs++;
	g_pw_last = (uint32_t)state;
	if (enabled < 0) {
		int v = 0;

		enabled = PE_parse_boot_argn("pong_fb_power", &v, sizeof(v)) && v;
	}
	if (!enabled || off == g_pw_off) {
		return;
	}
	for (int tries = 0; __atomic_exchange_n(&g_bl_busy, 1, __ATOMIC_ACQUIRE); tries++) {
		if (tries == 50) {
			g_pw_fail++;            /* a brightness write held the FIFO for 50 ms: the next request retries */
			return;
		}
		bl_spin_us(1000);
	}
	g_bl_quiet = 1;
	if (!g_bl_dsi) {
		g_bl_dsi = ml_io_map(BL_DSI0_PHYS, BL_DSI0_WINDOW);
	}
	int rc = -1;
	if (g_bl_dsi) {
		const uint32_t hw = bl_rd32(BL_REG_HW_VERSION);
		const uint32_t ctrl = bl_rd32(BL_REG_CTRL);
		const uint32_t tpg = bl_rd32(BL_REG_TPG_CTRL);

		if (hw && hw != ~0u && (ctrl & 1u) && !(tpg & 1u)) {
			const uint8_t dcs = off ? 0x28 : 0x29;
			uint32_t words[2];
			unsigned int step = 1;

			rc = bl_send(words, bl_pack(&dcs, 1u, words, 2), &step);
		}
	}
	if (rc) {
		g_pw_fail++;
	} else {
		g_pw_sent++;
		g_pw_off = off;
	}
	g_bl_quiet = 0;
	__atomic_store_n(&g_bl_busy, 0, __ATOMIC_RELEASE);
}

/* The panel was sent display off (pong_fb_power=1 only): the framebuffer stops copying frames nobody sees. */
int
pong_panel_is_off(void)
{
	return __atomic_load_n(&g_pw_off, __ATOMIC_RELAXED);
}

/*
 * Dark idle (z134): the panel was sent display off (needs pong_fb_power=1). Touch, S Pen and keyboard polls slow down
 * and the pong_cpu_perf governor holds the fast cores low (and parks them in mode 4). pong_dark=0 keeps them as they were.
 */
int pong_dark_idle(void);

int
pong_dark_idle(void)
{
	static int enabled = -1;

	if (enabled < 0) {
		int v = 1;

		(void)PE_parse_boot_argn("pong_dark", &v, sizeof(v));
		enabled = v != 0;
	}
	return enabled && pong_panel_is_off();
}

/* The window server's last display power request: -1 none seen yet, 0 off, 1 on (the cover sensor's view). */
int
pong_panel_power_last(void)
{
	return g_pw_reqs == 0 ? -1 : g_pw_last != 0;
}

/*
 * One DCS long write of `count` (1..16) bytes to the panel, through the same FIFO transport and in-flight guard as
 * the brightness writes (the framebuffer's fb_120hz sends the panel's frequency register, 0x60 0x20). 0 sent;
 * -1 busy or no link; -2 the DMA-done never came (bl_send()).
 */
int pong_panel_dcs(const uint8_t *bytes, unsigned int count);

int
pong_panel_dcs(const uint8_t *bytes, unsigned int count)
{
	int rc = -1;

	if (bytes == NULL || count == 0 || count > 16) {
		return -1;
	}
	for (int tries = 0; __atomic_exchange_n(&g_bl_busy, 1, __ATOMIC_ACQUIRE); tries++) {
		if (tries == 50) {
			return -1;
		}
		bl_spin_us(1000);
	}
	g_bl_quiet = 1;
	if (!g_bl_dsi) {
		g_bl_dsi = ml_io_map(BL_DSI0_PHYS, BL_DSI0_WINDOW);
	}
	if (g_bl_dsi) {
		const uint32_t hw = bl_rd32(BL_REG_HW_VERSION);
		const uint32_t ctrl = bl_rd32(BL_REG_CTRL);
		const uint32_t tpg = bl_rd32(BL_REG_TPG_CTRL);

		if (hw && hw != ~0u && (ctrl & 1u) && !(tpg & 1u)) {
			uint32_t words[8];
			unsigned int step = 1;

			rc = bl_send(words, bl_pack(bytes, count, words, 8), &step);
		}
	}
	g_bl_quiet = 0;
	__atomic_store_n(&g_bl_busy, 0, __ATOMIC_RELEASE);
	return rc;
}
#endif /* PONG */