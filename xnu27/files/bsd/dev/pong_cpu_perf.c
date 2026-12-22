/* SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * Qualcomm SM8250 (SM-T970, gts7xlwifi) EPSS CPU Performance Scaling Driver
 * for iPadOS 18 (Darwin 24 / XNU 11417).
 *
 * Hardware facts and DTB verification:
 *  - Compatible: qcom,cpufreq-hw-epss
 *  - Domains: 3 frequency domains, size 0x1000 each:
 *      Domain 0: 0x18591000 (Silver / Little: Cortex-A55 x4, CPU 0..3)
 *      Domain 1: 0x18592000 (Gold / Big: Cortex-A77 x3, CPU 4..6)
 *      Domain 2: 0x18593000 (Prime: Cortex-A77 x1, CPU 7)
 *  - EPSS Registers:
 *      0x000: REG_ENABLE (bit 0 = domain enable)
 *      0x100: REG_FREQ_LUT (LUT base, 4 bytes/row: [31:30] src, [7:0] multiplier of 19.2 MHz)
 *      0x320: REG_PERF_STATE (target / current row index)
 *
 * Safety & Rules:
 *  - Runs ONLY when boot-arg pong_cpu_perf=N (N > 0) is present.
 *  - If absent or N <= 0, EPSS MMIO is NEVER mapped or touched.
 *  - Reads domain enable, full LUT (kHz), and current PERF_STATE to pmsg.
 *  - Skips domains that are disabled (ENABLE=0) or have invalid LUTs.
 *  - Mode 1: Moderate (Silver max, Gold & Prime closest to ~1.8 GHz).
 *  - Mode 2: Max (All domains max frequency row).
 *  - Mode 3: Governor. Every 50 ms each domain gets the lowest row whose frequency covers 1.25x the busiest of
 *    its cores over the last period (schedutil's rule), capped by a thermal limit: when the hottest TSENS
 *    sensor of the CPU/GPU bank is above pong_thermal_c (default 85 C) the cap drops one row per 500 ms, and
 *    climbs back one row per 500 ms once it is 5 C below. USB `cpuperf` shows rows, caps, temperature.
 *    Dark idle (z134, panel sent display off, see pong_dark_idle()): Gold and Prime are held at their lowest row
 *    and the period is 200 ms.
 *  - Mode 4: mode 3, and after 30 s of dark idle CPUs 7..4 are switched off (processor_exit_from_user: XNU moves
 *    their threads and timers away, ArmCpu::haltCPU sends PSCI CPU_OFF); the panel coming back starts them again
 *    (PSCI CPU_ON through cpu_start, the boot path). USB `cpuperf park 0|1` and `cpuperf limit C` change it live.
 *  - Writes ONLY REG_PERF_STATE (row index from LUT, not raw value).
 *  - NEVER touches voltage, PLL, regulator, LMh, or thermal limit registers.
 *  - Non-blocking: executed in a dedicated kernel worker thread.
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG)

#include <stdbool.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/pong_cpu_perf.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern kern_return_t thread_terminate(thread_t thread);
extern thread_t current_thread(void);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);

#define EPSS_NUM_DOMAINS        3
#define EPSS_DOMAIN_SIZE        0x1000UL

#define EPSS_BASE_PHYS_D0       0x18591000UL
#define EPSS_BASE_PHYS_D1       0x18592000UL
#define EPSS_BASE_PHYS_D2       0x18593000UL

#define EPSS_REG_ENABLE         0x000
#define EPSS_REG_FREQ_LUT       0x100
#define EPSS_REG_PERF_STATE     0x320

#define EPSS_LUT_MAX_ROWS       40
#define EPSS_XO_KHZ             19200
#define EPSS_ALTERNATE_KHZ      300000
#define MODERATE_TARGET_KHZ     2000000

static const vm_offset_t epss_phys_bases[EPSS_NUM_DOMAINS] = {
	EPSS_BASE_PHYS_D0,
	EPSS_BASE_PHYS_D1,
	EPSS_BASE_PHYS_D2
};

/* What mode 3 keeps per domain (also shown by USB `cpuperf`). */
static vm_offset_t g_base[EPSS_NUM_DOMAINS];
static uint32_t g_lut[EPSS_NUM_DOMAINS][EPSS_LUT_MAX_ROWS], g_rows[EPSS_NUM_DOMAINS];
static uint32_t g_row[EPSS_NUM_DOMAINS], g_cap[EPSS_NUM_DOMAINS], g_util[EPSS_NUM_DOMAINS];
static uint32_t g_writes, g_throttles;
static int g_mode, g_hot_dc = -32768, g_limit_c = 85;
static const unsigned g_first_cpu[EPSS_NUM_DOMAINS + 1] = { 0, 4, 7, 8 };      /* Silver 0-3, Gold 4-6, Prime 7 */

extern uint64_t pong_cpu_idle_mach(unsigned int cpu);
extern int pong_dark_idle(void);                       /* bsd/dev/pong_backlight_t970.c */
extern processor_t cpu_to_processor(int cpu);
extern kern_return_t processor_exit_from_user(processor_t processor);
extern kern_return_t processor_start_from_user(processor_t processor);

/* Input boost (modes 3, 4): until g_boost_until every domain runs at its cap (the thermal limit still applies). */
static uint64_t g_boost_span, g_boost_until;
static uint32_t g_boosts;

/* Mode 4 parking: wanted, CPUs now off (bit per CPU), switch-offs, switch-ons, last failure (CPU << 8 | kr). */
static int g_park, g_park_err;
static uint32_t g_parked, g_parks, g_unparks;

static void
cpu_perf_log(const char *fmt, ...) __printflike(1, 2);

static void
cpu_perf_log(const char *fmt, ...)
{
	char line[256];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	if (n > 0) {
		int len = (n < (int)sizeof(line)) ? n : (int)sizeof(line) - 1;
		pong_ramoops_diagnostic_write(line, len);
		printf("%s", line);
	}
}


/* Hottest valid reading of TSENS bank 0 (aoss, CPU cores, cpuss, gpuss-0; the `temp` command's t0), tenths of a degree. */
static int
hottest_dc(void)
{
	static vm_offset_t tm;
	int hot = -32768;

	if (!tm) {
		tm = ml_io_map(0x0c263000UL, 0x1000);
	}
	for (unsigned i = 0; tm && i < 16; i++) {
		uint32_t v = *(volatile uint32_t *)(tm + 0xa0 + 4 * i);
		int t = (int)(v & 0xfffu);

		if (t & 0x800) {
			t -= 0x1000;
		}
		if ((v & (1u << 21)) && t > hot) {
			hot = t;
		}
	}
	return hot;
}

/* z162: the GPU level governor of pong_gpu_gmu.c reads the same sensors. */
int pong_tsens_hot_dc(void);
int
pong_tsens_hot_dc(void)
{
	return hottest_dc();
}

/* Mode 4 (or `cpuperf park 1`): CPUs 7..4 off once dark idle has lasted 30 s (one attempt per dark spell), on again
 * as soon as it ends. A CPU that does not come back is dropped from the mask and its error kept. */
static void
park_step(bool dark, uint64_t dark_at, uint64_t now)
{
	static bool tried;
	uint64_t thirty_s;

	nanoseconds_to_absolutetime(30ULL * NSEC_PER_SEC, &thirty_s);
	if (g_park && dark && !tried && now - dark_at >= thirty_s) {
		tried = true;
		for (int c = 7; c >= 4; c--) {
			kern_return_t kr = processor_exit_from_user(cpu_to_processor(c));

			if (kr != KERN_SUCCESS) {
				g_park_err = c << 8 | kr;
				break;
			}
			g_parked |= 1u << c;
			g_parks++;
		}
		cpu_perf_log("[PONG_CPU] park: off=%x err=%x\n", g_parked, g_park_err);
	} else if ((!dark || !g_park) && (g_parked || tried)) {
		tried = false;
		for (int c = 4; c <= 7 && g_parked; c++) {
			if (g_parked & (1u << c)) {
				kern_return_t kr = processor_start_from_user(cpu_to_processor(c));

				g_parked &= ~(1u << c);
				if (kr != KERN_SUCCESS) {
					g_park_err = c << 8 | kr;
				} else {
					g_unparks++;
				}
			}
		}
		cpu_perf_log("[PONG_CPU] unpark: on=%u err=%x\n", g_unparks, g_park_err);
	}
}

/* ponytail: plain utilisation governor, no rate limits or per-task hints; replace with CLPC-style input if UI stutters. */
static void __dead2
governor(void)
{
	uint64_t last_idle[8], last = mach_absolute_time(), dark_at = 0;

	for (unsigned c = 0; c < 8; c++) {
		last_idle[c] = pong_cpu_idle_mach(c);
	}
	cpu_perf_log("[PONG_CPU] governor: 50 ms, thermal limit %d C, park %d\n", g_limit_c, g_park);
	for (unsigned tick = 1;; tick++) {
		const bool dark = pong_dark_idle() != 0;

		delay_for_interval(dark ? 200 : 50, NSEC_PER_MSEC);
		uint64_t now = mach_absolute_time(), elapsed = now - last;

		dark_at = !dark ? 0 : dark_at ? dark_at : now;
		park_step(dark, dark_at, now);

		last = now;
		if (tick % 10 == 0) {
			int hot = hottest_dc();

			g_hot_dc = hot;
			for (unsigned d = 0; hot != -32768 && d < EPSS_NUM_DOMAINS; d++) {
				if (!g_base[d]) {
					continue;
				}
				if (hot > g_limit_c * 10 && g_cap[d] > 0) {
					g_cap[d]--;
					g_throttles++;
				} else if (hot < (g_limit_c - 5) * 10 && g_cap[d] + 1 < g_rows[d]) {
					g_cap[d]++;
				}
			}
		}
		for (unsigned d = 0; d < EPSS_NUM_DOMAINS; d++) {
			uint32_t busiest = 0;

			for (unsigned c = g_first_cpu[d]; c < g_first_cpu[d + 1]; c++) {
				uint64_t idle = pong_cpu_idle_mach(c), delta = idle - last_idle[c];
				uint32_t busy = (idle == UINT64_MAX || last_idle[c] == UINT64_MAX || elapsed == 0 || delta >= elapsed) ?
				    0 : (uint32_t)(100 - delta * 100 / elapsed);

				last_idle[c] = idle;
				busiest = busy > busiest ? busy : busiest;
			}
			g_util[d] = busiest;
			if (!g_base[d]) {
				continue;
			}
			uint32_t want = (uint32_t)((uint64_t)g_lut[d][g_rows[d] - 1] * busiest * 5 / 400), row = 0;
			const uint32_t cap = dark && d > 0 ? 0 : g_cap[d];   /* dark idle: Gold and Prime at their lowest row */

			while (row < cap && g_lut[d][row] < want) {
				row++;
			}
			if (!dark && now < __atomic_load_n(&g_boost_until, __ATOMIC_RELAXED)) {
				row = cap;              /* a finger is on the screen (pong_cpu_perf_input) */
			}
			if (row != g_row[d]) {
				*(volatile uint32_t *)(g_base[d] + EPSS_REG_PERF_STATE) = row;
				g_row[d] = row;
				g_writes++;
			}
		}
	}
}

/* USB `cpuperf`: mode, per domain row/cap/rows, its MHz and the busiest core's %, hottest sensor, writes, throttle steps. */
int
pong_cpu_perf_status(char *out, size_t cap)
{
	int n = snprintf(out, cap, "cpuperf: mode=%d limit=%dC hot=%d.%dC writes=%u throttles=%u", g_mode, g_limit_c,
	    g_hot_dc / 10, g_hot_dc < 0 ? -g_hot_dc % 10 : g_hot_dc % 10, g_writes, g_throttles);

	for (unsigned d = 0; d < EPSS_NUM_DOMAINS && n > 0 && n < (int)cap; d++) {
		n += snprintf(out + n, cap - (size_t)n, " | D%u r%u/%u/%u %uMHz %u%%", d, g_row[d], g_cap[d], g_rows[d],
		    g_rows[d] ? g_lut[d][g_row[d]] / 1000 : 0, g_util[d]);
	}
	if (n > 0 && n < (int)cap) {
		n += snprintf(out + n, cap - (size_t)n, " | dark=%d park=%d off=%x n=%u/%u err=%x boosts=%u", pong_dark_idle(),
		    g_park, g_parked, g_parks, g_unparks, g_park_err, g_boosts);
	}
	if (n > 0 && n < (int)cap - 1) {
		out[n++] = '\n';
		out[n] = '\0';
	}
	return n;
}

/*
 * A touch or pen event (pong_fts.c): every domain goes to its cap now, not at the next 50 ms sample, and stays
 * there for pong_cpu_boost ms (default 1000, 0 = no boost) after the last event -- what stock iOS and Android do,
 * so the first frames of a drag do not run at the lowest clock. Nothing happens in modes 1 and 2 or in the dark.
 */
void
pong_cpu_perf_input(void)
{
	if (g_mode < 3 || g_boost_span == 0 || pong_dark_idle()) {
		return;
	}
	const uint64_t now = mach_absolute_time();
	const bool was = now < __atomic_load_n(&g_boost_until, __ATOMIC_RELAXED);

	__atomic_store_n(&g_boost_until, now + g_boost_span, __ATOMIC_RELAXED);
	if (was) {
		return;
	}
	g_boosts++;
	for (unsigned d = 0; d < EPSS_NUM_DOMAINS; d++) {
		if (g_base[d] && g_row[d] != g_cap[d]) {
			*(volatile uint32_t *)(g_base[d] + EPSS_REG_PERF_STATE) = g_cap[d];
			g_row[d] = g_cap[d];
			g_writes++;
		}
	}
}

/* USB `cpuperf limit C` (30..110) and `cpuperf park 0|1`: change the running governor (mode 3 or 4). 0 done, -1 refused. */
int
pong_cpu_perf_set(const char *what, int value)
{
	if (g_mode < 3) {
		return -1;
	}
	if (strcmp(what, "limit") == 0 && value >= 30 && value <= 110) {
		g_limit_c = value;
	} else if (strcmp(what, "park") == 0) {
		g_park = value != 0;
	} else {
		return -1;
	}
	return 0;
}

static void
pong_cpu_perf_worker(void *param, __unused wait_result_t result)
{
	int perf_mode = (int)(uintptr_t)param;

	/* Small delay to let scheduler and SMP bringup fully settle */
	delay_for_interval(100, NSEC_PER_MSEC);

	cpu_perf_log("[PONG_CPU] init: mode=%d (1=Silver max, Gold/Prime >=2.0G; 2=all max)\n", perf_mode);

	for (uint32_t domain = 0; domain < EPSS_NUM_DOMAINS; domain++) {
		vm_offset_t phys = epss_phys_bases[domain];
		vm_offset_t base = ml_io_map(phys, EPSS_DOMAIN_SIZE);
		if (!base) {
			cpu_perf_log("[PONG_CPU] D%u SKIP: ml_io_map(0x%lx) failed\n",
			    domain, (unsigned long)phys);
			continue;
		}

		/* 1. Read domain ENABLE bit */
		uint32_t en_val = *(volatile uint32_t *)(base + EPSS_REG_ENABLE);
		uint32_t is_enabled = en_val & 1;

		/* 2. Read current PERF_STATE */
		uint32_t cur_row = *(volatile uint32_t *)(base + EPSS_REG_PERF_STATE);

		/* 3. Read LUT all rows */
		uint32_t lut_khz[EPSS_LUT_MAX_ROWS] = { 0 };
		uint32_t num_rows = 0;
		for (uint32_t r = 0; r < EPSS_LUT_MAX_ROWS; r++) {
			uint32_t entry = *(volatile uint32_t *)(base + EPSS_REG_FREQ_LUT + 4 * r);
			uint32_t src = (entry >> 30) & 0x3;
			uint32_t l_val = entry & 0xff;
			uint32_t khz = src ? (EPSS_XO_KHZ * l_val) : EPSS_ALTERNATE_KHZ;

			if (r > 0 && (entry == 0 || khz <= lut_khz[r - 1])) {
				break;
			}
			lut_khz[r] = khz;
			num_rows = r + 1;
		}

		/* Check LUT validity.
		 * Note: T970 DTB qcom,cpufreq-hw has 'qcom,skip-enable-check',
		 * so ENABLE bit is recorded but not required to be set. */
		if (num_rows == 0 || lut_khz[0] == 0) {
			cpu_perf_log("[PONG_CPU] D%u SKIP: invalid LUT (num_rows=%u)\n",
			    domain, num_rows);
			continue;
		}

		/* Keep the original row as a floor: never request below boot state. */
		uint32_t cur_khz = (cur_row < num_rows) ? lut_khz[cur_row] : 0;
		if (!is_enabled) {
			cpu_perf_log("[PONG_CPU] D%u skip en=0 cur=r%u\n", domain, cur_row);
			continue;
		}


		/* Mode 1 raises Silver to max; Gold/Prime use max(current, ~2 GHz). */
		uint32_t target_row = num_rows - 1;
		if (perf_mode == 1 && domain > 0) {
			uint32_t best_row = 0;
			uint32_t best_diff = (uint32_t)-1;
			for (uint32_t r = 0; r < num_rows; r++) {
				uint32_t diff = (lut_khz[r] >= MODERATE_TARGET_KHZ) ?
				    (lut_khz[r] - MODERATE_TARGET_KHZ) : (MODERATE_TARGET_KHZ - lut_khz[r]);
				if (diff < best_diff) {
					best_diff = diff;
					best_row = r;
				}
			}
			target_row = (cur_row < num_rows && cur_khz > lut_khz[best_row]) ? cur_row : best_row;
		}

		g_base[domain] = base;
		g_rows[domain] = num_rows;
		g_cap[domain] = num_rows - 1;
		g_row[domain] = target_row;
		memcpy(g_lut[domain], lut_khz, sizeof(lut_khz));

		/* 5. Write ONLY REG_PERF_STATE */
		*(volatile uint32_t *)(base + EPSS_REG_PERF_STATE) = target_row;
		delay_for_interval(20, NSEC_PER_MSEC);

		/* 6. Read back and verify */
		uint32_t readback_row = *(volatile uint32_t *)(base + EPSS_REG_PERF_STATE);
		uint32_t readback_khz = (readback_row < num_rows) ? lut_khz[readback_row] : 0;
		cpu_perf_log("[PONG_CPU] D%u r%u->r%u %u->%u %s\n",
		    domain, cur_row, target_row, cur_khz, readback_khz,
		    (readback_row == target_row) ? "ok" : "mismatch");
	}

	if (perf_mode == 3 || perf_mode == 4) {
		g_park = perf_mode == 4;
		governor();                     /* never returns */
	}
	/* One delayed state readback catches policy changes after boot. */
	delay_for_interval(60, NSEC_PER_SEC);
	for (uint32_t domain = 0; domain < EPSS_NUM_DOMAINS; domain++) {
		vm_offset_t base = ml_io_map(epss_phys_bases[domain], EPSS_DOMAIN_SIZE);
		if (base) {
			uint32_t row = *(volatile uint32_t *)(base + EPSS_REG_PERF_STATE);
			cpu_perf_log("[PONG_CPU] D%u state: r%u after60s\n", domain, row);
		}
	}
	cpu_perf_log("[PONG_CPU] cpu_perf complete\n");
	thread_terminate(current_thread());
}

void
pong_cpu_perf_init(void)
{
	int perf_arg = 0;
	/* If pong_cpu_perf boot-arg is absent or <= 0, do not touch EPSS MMIO at all */
	if (!PE_parse_boot_argn("pong_cpu_perf", &perf_arg, sizeof(perf_arg)) || perf_arg <= 0) {
		return;
	}

	g_mode = perf_arg;
	PE_parse_boot_argn("pong_thermal_c", &g_limit_c, sizeof(g_limit_c));
	unsigned boost_ms = 1000;
	PE_parse_boot_argn("pong_cpu_boost", &boost_ms, sizeof(boost_ms));
	nanoseconds_to_absolutetime((uint64_t)(boost_ms > 5000 ? 5000 : boost_ms) * NSEC_PER_MSEC, &g_boost_span);
	thread_t th = THREAD_NULL;
	if (kernel_thread_start(pong_cpu_perf_worker, (void *)(uintptr_t)perf_arg, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}

#endif /* PONG */
