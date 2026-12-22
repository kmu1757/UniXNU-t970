/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * SM-T970 (SM8250 / kona, Adreno 650) staged GPU power/clock/SMMU/RBBM probe.
 * Runs ONLY when the USB CDC-ACM command `gpuprobe` (`cx` / `gmuclk`) asks; never runs at boot.
 * Plain `gpuprobe` (mode 1) performs ZERO register writes.
 * `gpuprobe cx` (mode 3) powers on GPU_CC_CX_GDSCR and enables GPU_CC_AHB_CLK +
 * GPU_CC_HLOS1_VOTE_GPU_SMMU_CLK before continuing into the read-only Stage 3 SMMU GR0 probe.
 * `gpuprobe gmuclk` (mode 6) additionally votes GPLL0 for GPU, sets GPU_CC_GMU_CLK_SRC to
 * 200 MHz (GPLL0 div / 1.5), enables the five GMU branch clocks, reads AOP cmd-db ARC entries
 * (`gfx.lvl`, `cx.lvl`, `mx.lvl`), and reads GMU status registers in Stage 3.
 * `gpuprobe gmu` (mode 7) reuses mode 6's clocks, then reads the GMU cold-start preconditions
 * only (RSCC sequencer, GMU2HOST fault info, the reset/HFI words); it never loads firmware.
 * `gpuprobe gmufw` (mode 8) reuses mode 6's clocks and mode 7's preconditions, then loads
 * `a650_gmu.bin`'s ITCM/DTCM blocks into GMU memory and reads them back (a6xx_gmu_fw_load,
 * A650Gmu.c:194-223). The CM3 reset is NOT released; icache/dummy blocks are only summarized.
 * `gpuprobe rsc` (mode 9) then sets up and wakes the GMU's RSC (A650Gmu.c Phase 2 and 3); the CM3
 * reset is still not released. Modes 8 and up answer with a short line.
 * `gpuprobe gsmmu` (mode 10) adds the test whether the GPU SMMU takes a write (one unused SMR, restored).
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790):
 *   package/GpuPowerBoard.h and package/GpuProbe.cpp (modes 1, 3, 5, and 6).
 *   Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved. BSD-2-Clause-Patent.
 *
 * Hardware addresses and bit definitions cross-checked against:
 *   1. Stock SM-T970 device tree (`work/gts7xlwifi.dts`):
 *      - `qcom,kgsl-3d0@3d00000`: reg = <0x03d00000 0x40000> (kgsl_3d0_reg_memory, line 32550)
 *      - `qcom,gmu@3d6a000`:      reg = <0x03d6a000 0x34000> (gmu_reg, line 32333)
 *      - `gpucc@3d90000`:         clock controller for GX/CX GDSCs and GPU clocks (line 32551)
 *      - `kgsl-smmu@3da0000`:     reg = <0x03da0000 0x10000> (qcom,kgsl-smmu-v2, lines 32270-32271)
 *      - `pil_gpu_region@8681a000`: reg = <0x0 0x9031a000 0x0 0x2000> (gpu_zap_shader, lines 34582-34585)
 *   2. Linux mainline `drivers/clk/qcom/gcc-sm8250.c` and `drivers/clk/qcom/gpucc-sm8250.c`.
 *   3. Measured SM-T970 (`half16` = `e70272e`, 2026-11-11 09:34, read-only `gpuprobe` over USB):
 *      - Stage 1 (GCC): `cfg_ahb=0x00000001` (`CLK_OFF=0`, `CLK_ENABLE=1`), `memnoc=0x80004221`,
 *        `snoc_dvm=0x80000001`, `ddrss_axi=0x00100000` (`CLK_OFF=0`), `misc=0x00000000`, `gpll0=0x01206d7f`.
 *      - Stage 2 (GPUCC, before CX_GDSC power-up): `cx_gdscr=0x00222001` (`PWR_ON=0`, `SW_COLLAPSE=1`),
 *        `cx_hw=0x00005ff4`, `gx_gdscr=0x00222001`, `ahb=0x80000001`, `smmu=0x80000000`,
 *        `gmu=0x80004220`, `cxo=0x80000001`, `cxo_aon=0x00000000`, `rcgr_cmd=0x80000000`,
 *        `rcgr_cfg=0x00000001`, `pll1=0x00000000` -> stops at `stage=2(gpucc) stop=cx_gdsc_off`.
 *
 * Staged gating discipline (prevents unclocked MMIO bus hangs / silent SoC resets):
 *   Stage 1 (gcc):         Read GCC GPU branch CBCRs (0x00171000) and GPLL0 vote (0x00152000).
 *                          Gate 1->2: GCC_GPU_CFG_AHB_CBCR bit 0 (CLK_ENABLE) must be 1.
 *                          (Note: HW_CLK_CTRL bit 1 can hold bit 31 = 1 while idle even when enabled.)
 *   Stage 2 (gpucc):       Read GPUCC GDSCs and branch CBCRs (0x03d90000).
 *                          In mode >= 3 (`gpuprobe cx`), clear CX_GDSCR SW_COLLAPSE (W1), poll
 *                          CX_GDS_HW_CTRL bit 31 (PWR_ON), then enable GPU_CC_AHB_CLK (W2) and
 *                          GPU_CC_HLOS1_VOTE_GPU_SMMU_CLK (W3) and poll CLK_OFF == 0.
 *                          Gate 2->3: GPU_CC_CX_GDSCR/HW_CTRL bit 31 (PWR_ON) must be 1 AND
 *                          GPU_CC_HLOS1_VOTE_GPU_SMMU_CLK bit 31 (CLK_OFF) must be 0.
 *   Stage 3 (smmu_gr0):    Read GPU SMMU global space GR0 (0x03da0000) and, if GPU_CC_AHB_CBCR
 *                          and GPU_CC_CX_GMU_CBCR have CLK_OFF == 0, GMU status registers (0x03d6a000).
 *                          Gate 3->4: GPU_CC_AHB_CBCR bit 31 (CLK_OFF) must be 0 AND
 *                          GPU_CC_GX_GDSCR bit 31 (PWR_ON) must be 1.
 *   Stage 4 (rbbm_status): Read Adreno 650 RBBM_STATUS (0x03d00840, dword 0x0210).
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
extern int pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len);
extern int pong_gpu_gmu_start(char *reply, size_t cap);   /* pong_gpu_gmu.c, mode 11 `gpuprobe gmustart` */
extern int pong_gpu_gmu_attempted(void);

int pong_gpu_probe_usb(char *reply, size_t reply_cap, int mode);

/* ---- Stage 1: GCC GPU branch clocks (gcc@100000, GpuPowerBoard.h:88-96) ------------------- */
#define GCC_GPU_PAGE_PHYS               0x00171000UL
#define GCC_GPU_PAGE_SIZE               0x00001000UL
#define GCC_GPU_CFG_AHB_CBCR_OFF        0x004u  /* 0x00171004 */
#define GCC_GPU_MEMNOC_GFX_CBCR_OFF     0x00cu  /* 0x0017100c */
#define GCC_GPU_SNOC_DVM_GFX_CBCR_OFF   0x018u  /* 0x00171018 */
#define GCC_GPU_MISC_OFF                0x028u  /* 0x00171028 */
#define GCC_DDRSS_GPU_AXI_CBCR_OFF      0x154u  /* 0x00171154 */

#define GCC_VOTE_PAGE_PHYS              0x00152000UL
#define GCC_VOTE_PAGE_SIZE              0x00001000UL
#define GCC_APCS_GPLL0_ENA_VOTE_OFF     0x000u  /* 0x00152000 */

/* ---- Stage 2: GPUCC GDSCs & branch clocks (gpucc@3d90000, GpuPowerBoard.h:69-86) ---------- */
#define GPUCC_PHYS_BASE                 0x03d90000UL
#define GPUCC_MAP_SIZE                  0x00006000UL
#define GPUCC_PLL1_MODE_OFF             0x0100u
#define GPUCC_CXO_AON_CBCR_OFF          0x1004u
#define GPUCC_GX_GDSCR_OFF              0x100cu
#define GPUCC_CX_GDSCR_OFF              0x106cu
#define GPUCC_AHB_CBCR_OFF              0x1078u
#define GPUCC_CX_GMU_CBCR_OFF           0x1098u
#define GPUCC_CXO_CBCR_OFF              0x109cu
#define GPUCC_GMU_CMD_RCGR_OFF          0x1120u
#define GPUCC_GMU_CFG_RCGR_OFF          0x1124u
#define GPUCC_CX_HWCTRL_OFF             0x1540u
#define GPUCC_HLOS1_VOTE_SMMU_CLK_OFF   0x5000u

/* Common QCOM GDSC / CBCR / RCG bit masks and timeouts (GpuPowerBoard.h:42, 61-64, 240-245) */
#define GDSCR_PWR_ON_BIT                (1u << 31)
#define GDSCR_SW_COLLAPSE_BIT           (1u << 0)
#define CBCR_CLK_OFF_BIT                (1u << 31)
#define CBCR_CLK_ENABLE_BIT             (1u << 0)
#define GPB_GDSC_POLL_US                2000u
#define GPB_CLK_POLL_US                 500u
#define GPB_GPLL0_VOTES                 ((1u << 15) | (1u << 16)) /* 0x00018000 */
#define GPB_CX_GMU_WAKE_SLEEP           (0xffu << 4)              /* 0x00000ff0 */
#define GPB_RCG_UPDATE                  (1u << 0)
#define GPB_RCG_ROOT_EN                 (1u << 1)
#define GPB_RCG_ROOT_OFF                (1u << 31)
#define GPB_RCG_CFG_CLEAR               (0x1fu | (7u << 8) | (3u << 12) | (1u << 20))
#define GPB_GMU_SRC_SEL                 6u  /* GPLL0 div (300 MHz) */
#define GPB_GMU_SRC_HID                 2u  /* 2 * 1.5 - 1 -> 200 MHz */
#define GPB_RCG_POLL_TRIES              500u

/* AOP Command DB (dts reserved-memory@80860000, GpuPowerBoard.h:346-350) */
#define GPB_CMD_DB_PHYS                 0x80860000UL
#define GPB_CMD_DB_SIZE                 0x00020000UL
#define GPB_CMD_DB_MAGIC                0x0c0330dbu
#define GPB_CMD_DB_DATA_OFF             0x90u

/* ---- Stage 3: GPU SMMU GR0 (kgsl-smmu@3da0000, gts7xlwifi.dts:32270, GpuPowerBoard.h:59-67) */
#define GPU_SMMU_GR0_PHYS               0x03da0000UL
#define GPU_SMMU_GR0_SIZE               0x00001000UL
#define SMMU_GR0_SCR0_OFF               0x000u
#define SMMU_GR0_SACR_OFF               0x010u
#define SMMU_GR0_IDR0_OFF               0x020u
#define SMMU_GR0_IDR1_OFF               0x024u
#define SMMU_GR0_IDR2_OFF               0x028u
#define SMMU_GR0_SGFSR_OFF              0x048u
#define SMMU_GR0_SMR_BASE_OFF           0x800u
#define SMMU_GR0_S2CR_BASE_OFF          0xc00u

/* GMU status windows inside qcom,gmu@3d6a000 (gts7xlwifi.dts:32333, GpuPowerBoard.h:80-86) */
#define GMU_PAGE_14K_PHYS               (0x03d6a000UL + 0x14000UL)
#define GMU_PAGE_14K_SIZE               0x00001000UL
#define GMU_CM3_SYSRESET_OFF            0x000u  /* dword 0x5000 -> byte 0x14000 */
#define GMU_CM3_FW_INIT_RESULT_OFF      0x070u  /* dword 0x501c -> byte 0x14070 */
#define GMU_GX_PWR_CLK_STATUS_OFF       0x340u  /* dword 0x50d0 -> byte 0x14340 (SPTPRAC_PWR_CLK_STATUS) */
#define GMU_HFI_CTRL_STATUS_OFF         0x600u  /* dword 0x5180 -> byte 0x14600 */

#define GMU_PAGE_24K_PHYS               (0x03d6a000UL + 0x24000UL)
#define GMU_PAGE_24K_SIZE               0x00001000UL
#define GMU_AO_HOST_INT_STATUS_OFF      0xc14u  /* dword 0x9305 -> byte 0x24c14 */
#define GMU_AHB_FENCE_STATUS_OFF        0xc4cu  /* dword 0x9313 -> byte 0x24c4c */

#define GMU_GMU2HOST_INTR_INFO_OFF      0x648u  /* dword 0x5192 -> byte 0x14648 (GMU2HOST_INTR_INFO) */

/* RSCC block (gmu_write_rscc, 0x03de0000): read-only cold-start preconditions (A650Gmu.c:22-26, GpuPowerBoard.h:87) */
#define GMU_RSCC_PAGE_PHYS              0x03de0000UL
#define GMU_RSCC_PAGE_SIZE              0x00001000UL
#define GMU_RSCC_RSC_STATUS0_OFF        0x010u  /* dword 0x004 -> byte 0x010 */
#define GMU_RSCC_SEQ_BUSY_OFF           0x404u  /* dword 0x101 -> byte 0x404 */

/* GMU fatal interrupt bits, a6xx_gmu (A650Gmu.c:29-30): WDOG_BITE | HOST_AHB_BUS_ERROR | FENCE_ERR, then CM3_FAULT. */
#define GMU_AO_FATAL_BITS               0x00000029u
#define GMU_CM3_FATAL_BITS              0x00800000u

/* ---- Mode 8: GMU firmware load (a650_gmu.bin TCM blocks, a6xx_gmu_fw_load) ------------------ */
/* GMU TCM register window (A650Gmu.c:8, 34-36, 122-126): ITCM dword 0x0c00 -> byte 0x3000, DTCM
 * dword 0x1c00 -> byte 0x7000, each TCM_BYTES (0x4000) long, so one 0x8000 window covers both. */
#define GMU_TCM_PHYS                    (0x03d6a000UL + 0x3000UL)
#define GMU_TCM_SIZE                    0x00008000UL
#define GMU_ITCM_BASE                   0x00000000u
#define GMU_DTCM_BASE                   0x10004000u
#define GMU_TCM_BYTES                   0x4000u
#define GMU_ICACHE_IOVA                 0x00004000u
#define GMU_DUMMY_IOVA                  0x60000000u
/* a650_gmu.bin block header (AdrenoFirmware.c:33-65): 16-byte {addr,len,type,value} LE32, then
 * `len` payload bytes; blocks are contiguous to the end. A zero-length block is metadata. */
#define GMUFW_BLOCK_HDR                 16u
#define GMUFW_MAX_BLOCKS                48u
/* Region identifiers (AdrenoFirmware.c regions, A650Gmu.c:134-135): 1 ITCM, 2 icache, 3 DTCM, 4 dummy. */
#define GMUFW_REGION_ITCM               1u
#define GMUFW_REGION_ICACHE             2u
#define GMUFW_REGION_DTCM               3u
#define GMUFW_REGION_DUMMY              4u

/* ---- Mode 9: the GMU's RSC (a6xx_gmu_rpmh_init, a6xx_rpmh_stop, a6xx_gmu_fw_start's wake-up) ---- */
/* GMU dwords (A650Gmu.c:7-19) as byte offsets inside the 14K / 24K pages above. */
#define GMU_CX_FAL_INTF_OFF             0x3c0u  /* dword 0x50f0 -> byte 0x143c0 */
#define GMU_CX_FALNEXT_INTF_OFF         0x3c4u  /* dword 0x50f1 -> byte 0x143c4 */
#define GMU_GMU2HOST_INTR_CLR_OFF       0x644u  /* dword 0x5191 -> byte 0x14644 */
#define GMU_GENERAL_7_OFF               0x730u  /* dword 0x51cc -> byte 0x14730 */
#define GMU_AO_HOST_INTERRUPT_CLR_OFF   0xc10u  /* dword 0x9304 -> byte 0x24c10 */
#define GMU_AO_HOST_INTERRUPT_MASK_OFF  0xc18u  /* dword 0x9306 -> byte 0x24c18 */
#define GMU_RSCC_CONTROL_REQ_OFF        0xc1cu  /* dword 0x9307 -> byte 0x24c1c */
#define GMU_RSCC_CONTROL_ACK_OFF        0xc20u  /* dword 0x9308 -> byte 0x24c20 */
/* RSCC dwords (A650Gmu.c:21-26) as byte offsets in the RSCC page. */
#define GMU_RSCC_PDC_SEQ_START_ADDR_OFF 0x020u  /* dword 0x008 */
#define GMU_RSCC_PDC_MATCH_VALUE_LO_OFF 0x024u  /* dword 0x009 */
#define GMU_RSCC_PDC_MATCH_VALUE_HI_OFF 0x028u  /* dword 0x00a */
#define GMU_RSCC_PDC_SLAVE_ID_OFF       0x02cu  /* dword 0x00b */
#define GMU_RSCC_HIDDEN_TCS_ADDR_OFF    0x034u  /* dword 0x00d */
#define GMU_RSCC_HIDDEN_TCS_DATA_OFF    0x038u  /* dword 0x00e */
#define GMU_RSCC_OVERRIDE_START_OFF     0x400u  /* dword 0x100 */
#define GMU_RSCC_SEQ_MEM_0_OFF          0x600u  /* dword 0x180 */
/* The GPU's PDC block (GpuProbe.cpp:248 kPdcPhys 0x0b290000, 64 KiB): both dwords written here are in its fifth
 * 4 KiB page, so only that page is mapped (the kernel's I/O map is small). */
#define GMU_PDC_PAGE_PHYS               (0x0b290000UL + 0x4000UL)
#define GMU_PDC_PAGE_SIZE               0x00001000UL
#define GMU_PDC_GPU_ENABLE_PDC_OFF      0x500u  /* dword 0x1140 -> byte 0x4500 */
#define GMU_PDC_GPU_SEQ_START_ADDR_OFF  0x520u  /* dword 0x1148 -> byte 0x4520 */

/* ---- Stage 4: GPU RBBM (qcom,kgsl-3d0@3d00000, gts7xlwifi.dts:32550, GpuProbe.cpp:94) ----- */
#define GPU_RBBM_PAGE_PHYS              0x03d00000UL
#define GPU_RBBM_PAGE_SIZE              0x00001000UL
#define GPU_RBBM_HW_VERSION_OFF         0x000u  /* dword 0x0000 */
#define GPU_RBBM_INT_0_STATUS_OFF       0x804u  /* dword 0x0201 -> byte 0x0804 */
#define GPU_RBBM_STATUS_OFF             0x840u  /* dword 0x0210 -> byte 0x0840 */

/* Cached small MMIO windows (mapped on demand only when a stage is reached) */
static vm_offset_t g_gcc_gpu_page;
static vm_offset_t g_gcc_vote_page;
static vm_offset_t g_gpucc_page;
static vm_offset_t g_smmu_gr0_page;
static vm_offset_t g_gmu_14k_page;
static vm_offset_t g_gmu_24k_page;
static vm_offset_t g_gpu_rbbm_page;
vm_offset_t g_cmd_db_page;   /* also used by pong_gpu_gmu.c */
static vm_offset_t g_rscc_page;
static vm_offset_t g_gmu_tcm_page;
static vm_offset_t g_pdc_page;
static int g_gmu_rsc_state;      /* mode 9 in this boot: 0 not run, 1 done, -1 failed (no second attempt) */

/* Strictly read-only 32-bit volatile MMIO helper with load barrier (no memcpy/memmove) */
static inline uint32_t
gpu_probe_rd32(vm_offset_t base, unsigned int byte_off)
{
	uint32_t val = *(volatile const uint32_t *)(base + byte_off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return val;
}

static void
gpu_probe_pmsg(const char *line)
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
 * Log `[PONG_GPU] W<n>` to pmsg BEFORE every MMIO write (same discipline as `wl_mark` in
 * `pong_wifi_link.c:270-279`), so a bus hang or silent SoC reset identifies the exact write:
 *   W1:  GPU_CC_CX_GDSCR (0x03d9106c) clear SW_COLLAPSE (bit 0)
 *   W2:  GPU_CC_AHB_CBCR (0x03d91078) set CLK_ENABLE (bit 0)
 *   W3:  GPU_CC_HLOS1_VOTE_GPU_SMMU_CLK (0x03d95000) set CLK_ENABLE (bit 0)
 *   W4:  GCC_APCS_GPLL0_ENA_VOTE (0x00152000) set GPU GPLL0 votes (bits 16:15 = 0x18000)
 *   W5:  GPU_CC_GMU_CMD_RCGR (0x03d91120) set ROOT_EN (bit 1)
 *   W6:  GPU_CC_GMU_CFG_RCGR (0x03d91124) set SRC_SEL=6 (GPLL0 div), SRC_DIV=2 (200 MHz, 0x602)
 *   W7:  GPU_CC_GMU_CMD_RCGR (0x03d91120) set UPDATE (bit 0)
 *   W8:  GPU_CC_GMU_CMD_RCGR (0x03d91120) clear ROOT_EN (bit 1)
 *   W9:  GPU_CC_CX_GMU_CBCR (0x03d91098) set wake/sleep fields (bits 11:4 = 0xff0)
 *   W10: GPU_CC_AHB_CBCR (0x03d91078) set CLK_ENABLE (bit 0)
 *   W11: GPU_CC_CX_GMU_CBCR (0x03d91098) set CLK_ENABLE (bit 0)
 *   W12: GPU_CC_CXO_CBCR (0x03d9109c) set CLK_ENABLE (bit 0)
 *   W13: GCC_DDRSS_GPU_AXI_CBCR (0x00171154) set CLK_ENABLE (bit 0)
 *   W14: GCC_GPU_MEMNOC_GFX_CBCR (0x0017100c) set CLK_ENABLE (bit 0)
 */
static void
gpu_probe_wmark(unsigned int wstep)
{
	char line[24];
	int n = snprintf(line, sizeof(line), "[PONG_GPU] W%u\n", wstep);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
		__asm__ volatile("dsb sy" ::: "memory");
	}
}

static inline void
gpu_probe_wr32(vm_offset_t base, unsigned int byte_off, uint32_t val, unsigned int wstep)
{
	gpu_probe_wmark(wstep);
	*(volatile uint32_t *)(base + byte_off) = val;
	__asm__ volatile("dsb sy" ::: "memory");
}

static uint64_t
gpu_probe_now_us(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

static void
gpu_probe_spin_us(uint32_t us)
{
	uint64_t end = gpu_probe_now_us() + us;

	while (gpu_probe_now_us() < end) {
	}
}

/*
 * Read-only lookup of a resource by its 8-byte ASCII name in the AOP Command DB (0x80860000).
 * Reads strictly through 32-bit volatile `gpu_probe_rd32` accesses (no memcpy/memcmp on Device memory,
 * following `GpuPowerBoard.h:346-380` and `pong_wifi_link.c:321-358`).
 * Returns 0 on match, 1 if not found, -1 if header/offsets are invalid.
 */
static int
gpu_cmddb_find(vm_offset_t db_va, const char *name, uint32_t *out_addr, uint32_t *out_len)
{
	uint32_t key[2] = { 0, 0 };

	*out_addr = 0;
	*out_len = 0;
	if (!db_va) {
		return -1;
	}
	for (unsigned int i = 0; i < 8 && name[i] != '\0'; i++) {
		key[i / 4] |= (uint32_t)(uint8_t)name[i] << (8 * (i % 4));
	}
	if (gpu_probe_rd32(db_va, 4) != GPB_CMD_DB_MAGIC) {
		return -1;
	}
	for (unsigned int s = 0; s < 8; s++) {
		const uint32_t h0 = gpu_probe_rd32(db_va, 8u + s * 16u);
		const uint32_t h1 = gpu_probe_rd32(db_va, 8u + s * 16u + 4u);
		const uint32_t slave = h0 & 0xffffu;
		const uint32_t heads = h0 >> 16;
		const uint32_t data  = h1 & 0xffffu;
		const uint32_t count = h1 >> 16;

		if (!slave) {
			break;
		}
		if ((heads & 3u) != 0 || heads > GPB_CMD_DB_SIZE - GPB_CMD_DB_DATA_OFF ||
		    count > (GPB_CMD_DB_SIZE - GPB_CMD_DB_DATA_OFF - heads) / 24u) {
			return -1;
		}
		for (uint32_t e = 0; e < count; e++) {
			const unsigned int ent_off = GPB_CMD_DB_DATA_OFF + heads + e * 24u;
			if (gpu_probe_rd32(db_va, ent_off) == key[0] &&
			    gpu_probe_rd32(db_va, ent_off + 4u) == key[1]) {
				const uint32_t addr = gpu_probe_rd32(db_va, ent_off + 16u);
				const uint32_t len_off = gpu_probe_rd32(db_va, ent_off + 20u);
				const uint32_t aux_len = len_off & 0xffffu;
				const uint32_t aux_off = len_off >> 16;
				if (GPB_CMD_DB_DATA_OFF + data + aux_off + aux_len > GPB_CMD_DB_SIZE) {
					return -1;
				}
				*out_addr = addr;
				*out_len = aux_len;
				return 0;
			}
		}
	}
	return 1;
}

/* ---- Mode 8 helpers: a650_gmu.bin block plan and TCM write/verify --------------------------- */

struct gmufw_block {
	uint32_t addr;
	uint32_t len;
	uint32_t payload_off;
	uint32_t region;   /* GMUFW_REGION_*; UINT32_MAX for a zero-size metadata block */
};

static uint32_t
gpu_gmufw_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

/*
 * Plan a650_gmu.bin's blocks (AdrenoFirmware.c:33-65): walk the 16-byte headers, classify each
 * block into a region, and reject anything truncated, unaligned, or outside the four regions.
 * The header's type/value words (off+8, off+12) are not needed for a TCM load and are skipped.
 * Returns 0 on success, -1 truncated, -2 unaligned, -3 unmapped/out-of-range, -4 no space.
 */
static int
gpu_gmufw_parse(const uint8_t *fw, uint32_t fw_len, struct gmufw_block *blocks, uint32_t cap,
    uint32_t *count)
{
	uint32_t off = 0, n = 0;

	*count = 0;
	if (!fw || fw_len < GMUFW_BLOCK_HDR) {
		return -1;
	}
	while (off < fw_len) {
		if (fw_len - off < GMUFW_BLOCK_HDR) {
			return -1;
		}
		const uint32_t addr = gpu_gmufw_le32(fw + off);
		const uint32_t len  = gpu_gmufw_le32(fw + off + 4);
		if (len > fw_len - off - GMUFW_BLOCK_HDR) {
			return -1;
		}
		uint32_t region = UINT32_MAX;
		if (len) {
			if ((addr & 3u) || (len & 3u)) {
				return -2;
			}
			if (addr < GMU_ITCM_BASE + GMU_TCM_BYTES) {
				region = GMUFW_REGION_ITCM;
			} else if (addr < GMU_DTCM_BASE) {
				region = GMUFW_REGION_ICACHE;
			} else if (addr < GMU_DTCM_BASE + GMU_TCM_BYTES) {
				region = GMUFW_REGION_DTCM;
			} else if (addr >= GMU_DUMMY_IOVA) {
				region = GMUFW_REGION_DUMMY;
			} else {
				return -3;
			}
			/* A TCM block must fit inside its 0x4000-byte TCM (A650Gmu.c:36). */
			if ((region == GMUFW_REGION_ITCM || region == GMUFW_REGION_DTCM) && len > GMU_TCM_BYTES) {
				return -3;
			}
			if ((region == GMUFW_REGION_ITCM &&
			    addr - GMU_ITCM_BASE > GMU_TCM_BYTES - len) ||
			    (region == GMUFW_REGION_DTCM &&
			    addr - GMU_DTCM_BASE > GMU_TCM_BYTES - len)) {
				return -3;
			}
		}
		if (n >= cap) {
			return -4;
		}
		blocks[n].addr = addr;
		blocks[n].len = len;
		blocks[n].payload_off = off + GMUFW_BLOCK_HDR;
		blocks[n].region = region;
		n++;
		off += GMUFW_BLOCK_HDR + len;
	}
	*count = n;
	return 0;
}

/* Byte offset of a TCM block inside the GMU_TCM window (ITCM at 0, DTCM at GMU_TCM_BYTES). */
static uint32_t
gpu_gmufw_tcm_off(const struct gmufw_block *b)
{
	if (b->region == GMUFW_REGION_ITCM) {
		return b->addr - GMU_ITCM_BASE;
	}
	return GMU_TCM_BYTES + (b->addr - GMU_DTCM_BASE);
}

/* `[PONG_GPU] W<n> blk<i> addr=… len=…` before each TCM block write (block granularity, not per word). */
static void
gpu_probe_blkmark(unsigned int wstep, unsigned int blk, uint32_t addr, uint32_t len)
{
	char line[64];
	int n = snprintf(line, sizeof(line), "[PONG_GPU] W%u blk%u addr=0x%08x len=%u\n",
	    wstep, blk, addr, len);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
		__asm__ volatile("dsb sy" ::: "memory");
	}
}

/* Write one TCM block word by word (the GMU is still in reset), one pmsg marker for the block. */
static void
gpu_probe_blk_write(vm_offset_t base, unsigned int byte_off, const uint8_t *src, uint32_t len,
    unsigned int wstep, unsigned int blk, uint32_t addr)
{
	gpu_probe_blkmark(wstep, blk, addr, len);
	for (uint32_t at = 0; at < len; at += 4) {
		*(volatile uint32_t *)(base + byte_off + at) = gpu_gmufw_le32(src + at);
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

/* Read a TCM block back and count mismatched words; *first_off is the first mismatch byte offset. */
static uint32_t
gpu_probe_blk_verify(vm_offset_t base, unsigned int byte_off, const uint8_t *src, uint32_t len,
    uint32_t *first_off)
{
	uint32_t mismatch = 0;

	for (uint32_t at = 0; at < len; at += 4) {
		const uint32_t got  = gpu_probe_rd32(base, byte_off + at);
		const uint32_t want = gpu_gmufw_le32(src + at);
		if (got != want) {
			if (mismatch == 0) {
				*first_off = at;
			}
			mismatch++;
		}
	}
	return mismatch;
}

/* ---- Mode 9 helpers ------------------------------------------------------------------------------ */
/* gmu_poll_timeout(.., 100, 10000) as A650Gmu.c:57-72: a read every 100 us for at most 10 ms. 0 = matched. */
static int
gpu_probe_poll32(vm_offset_t base, unsigned int byte_off, uint32_t mask, uint32_t expected, uint32_t *seen)
{
	const uint64_t start = gpu_probe_now_us();

	for (;;) {
		*seen = gpu_probe_rd32(base, byte_off);
		if ((*seen & mask) == expected) {
			return 0;
		}
		if (gpu_probe_now_us() - start >= 10000) {
			return 1;
		}
		gpu_probe_spin_us(100);
	}
}

/* a6xx_gmu_rpmh_init for the a650 family, in the order A650Gmu.c:157-173 writes it. pdc: 0 = the RSCC page,
 * 1 = the PDC page (the PDC's own sequence belongs to the AOP; only its start address and enable are written). */
static const struct { uint8_t pdc; uint16_t off; uint32_t val; } gmu_rsc_table[] = {
	{ 0, GMU_RSCC_RSC_STATUS0_OFF, 1u << 24 },              /* disable SDE clock gating */
	{ 0, GMU_RSCC_PDC_SLAVE_ID_OFF, 1 },
	{ 0, GMU_RSCC_HIDDEN_TCS_DATA_OFF, 0 },
	{ 0, GMU_RSCC_HIDDEN_TCS_ADDR_OFF, 0 },
	{ 0, GMU_RSCC_HIDDEN_TCS_DATA_OFF + 8, 0 },             /* dword + 2 */
	{ 0, GMU_RSCC_HIDDEN_TCS_ADDR_OFF + 8, 0 },
	{ 0, GMU_RSCC_HIDDEN_TCS_DATA_OFF + 16, 0x80000000u },  /* dword + 4 */
	{ 0, GMU_RSCC_HIDDEN_TCS_ADDR_OFF + 16, 0 },
	{ 0, GMU_RSCC_OVERRIDE_START_OFF, 0 },
	{ 0, GMU_RSCC_PDC_SEQ_START_ADDR_OFF, 0x4520 },
	{ 0, GMU_RSCC_PDC_MATCH_VALUE_LO_OFF, 0x4510 },
	{ 0, GMU_RSCC_PDC_MATCH_VALUE_HI_OFF, 0x4514 },
	{ 0, GMU_RSCC_SEQ_MEM_0_OFF, 0xeaaae5a0u },             /* the a650 family's sleep / wake-up microcode */
	{ 0, GMU_RSCC_SEQ_MEM_0_OFF + 4, 0xe1a1ebabu },
	{ 0, GMU_RSCC_SEQ_MEM_0_OFF + 8, 0xa2e0a581u },
	{ 0, GMU_RSCC_SEQ_MEM_0_OFF + 12, 0xecac82e2u },
	{ 0, GMU_RSCC_SEQ_MEM_0_OFF + 16, 0x0020edadu },
	{ 1, GMU_PDC_GPU_SEQ_START_ADDR_OFF, 0 },
	{ 1, GMU_PDC_GPU_ENABLE_PDC_OFF, 0x80000001u },
};

int
pong_gpu_probe_usb(char *reply, size_t reply_cap, int mode)
{
	if (!reply || reply_cap == 0) {
		return -1;
	}
	reply[0] = '\0';

	/* ---- Stage 1: GCC GPU branch clocks --------------------------------------------------- */
	gpu_probe_pmsg("[PONG_GPU] P1 gcc\n");
	if (!g_gcc_gpu_page) {
		g_gcc_gpu_page = ml_io_map(GCC_GPU_PAGE_PHYS, GCC_GPU_PAGE_SIZE);
	}
	if (!g_gcc_vote_page) {
		g_gcc_vote_page = ml_io_map(GCC_VOTE_PAGE_PHYS, GCC_VOTE_PAGE_SIZE);
	}
	if (!g_gcc_gpu_page || !g_gcc_vote_page) {
		snprintf(reply, reply_cap,
		    "gpuprobe: stage=0(map) stop=gcc_map_failed\n");
		gpu_probe_pmsg(reply);
		return -1;
	}

	const uint32_t gcc_cfg_ahb   = gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_CFG_AHB_CBCR_OFF);
	uint32_t gcc_memnoc          = gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_MEMNOC_GFX_CBCR_OFF);
	const uint32_t gcc_snoc_dvm  = gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_SNOC_DVM_GFX_CBCR_OFF);
	const uint32_t gcc_misc      = gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_MISC_OFF);
	uint32_t gcc_ddrss_axi       = gpu_probe_rd32(g_gcc_gpu_page, GCC_DDRSS_GPU_AXI_CBCR_OFF);
	uint32_t gcc_gpll0           = gpu_probe_rd32(g_gcc_vote_page, GCC_APCS_GPLL0_ENA_VOTE_OFF);

	/*
	 * Gate 1 -> 2 (GpuPowerBoard.h:117-119, 152):
	 * GPUCC register space (0x03d90000) is clocked by GCC_GPU_CFG_AHB_CBCR.
	 * On SM-T970 (`half16`), UEFI leaves GCC_GPU_CFG_AHB_CBCR = 0x00000001 (CLK_OFF=0, CLK_ENABLE=1).
	 * Require CLK_ENABLE (bit 0) before touching GPUCC.
	 */
	if ((gcc_cfg_ahb & CBCR_CLK_ENABLE_BIT) == 0) {
		snprintf(reply, reply_cap,
		    "gpuprobe: stage=1(gcc) stop=gcc_cfg_ahb_off "
		    "gcc[cfg_ahb=0x%08x memnoc=0x%08x snoc_dvm=0x%08x ddrss_axi=0x%08x misc=0x%08x gpll0=0x%08x]\n",
		    gcc_cfg_ahb, gcc_memnoc, gcc_snoc_dvm, gcc_ddrss_axi, gcc_misc, gcc_gpll0);
		gpu_probe_pmsg(reply);
		return 1;
	}

	/* ---- Stage 2: GPUCC GDSCs & branch clocks --------------------------------------------- */
	gpu_probe_pmsg("[PONG_GPU] P2 gpucc\n");
	if (!g_gpucc_page) {
		g_gpucc_page = ml_io_map(GPUCC_PHYS_BASE, GPUCC_MAP_SIZE);
	}
	if (!g_gpucc_page) {
		snprintf(reply, reply_cap,
		    "gpuprobe: stage=1(gcc) stop=gpucc_map_failed "
		    "gcc[cfg_ahb=0x%08x memnoc=0x%08x snoc_dvm=0x%08x ddrss_axi=0x%08x misc=0x%08x gpll0=0x%08x]\n",
		    gcc_cfg_ahb, gcc_memnoc, gcc_snoc_dvm, gcc_ddrss_axi, gcc_misc, gcc_gpll0);
		gpu_probe_pmsg(reply);
		return -2;
	}

	uint32_t cx_gdscr           = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_GDSCR_OFF);
	uint32_t cx_hwctrl          = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_HWCTRL_OFF);
	const uint32_t gx_gdscr     = gpu_probe_rd32(g_gpucc_page, GPUCC_GX_GDSCR_OFF);
	uint32_t cc_ahb             = gpu_probe_rd32(g_gpucc_page, GPUCC_AHB_CBCR_OFF);
	uint32_t cc_smmu            = gpu_probe_rd32(g_gpucc_page, GPUCC_HLOS1_VOTE_SMMU_CLK_OFF);
	uint32_t cc_gmu             = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_GMU_CBCR_OFF);
	uint32_t cc_cxo             = gpu_probe_rd32(g_gpucc_page, GPUCC_CXO_CBCR_OFF);
	const uint32_t cc_cxo_aon   = gpu_probe_rd32(g_gpucc_page, GPUCC_CXO_AON_CBCR_OFF);
	uint32_t gmu_rcgr_cmd       = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF);
	uint32_t gmu_rcgr_cfg       = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CFG_RCGR_OFF);
	const uint32_t pll1_mode    = gpu_probe_rd32(g_gpucc_page, GPUCC_PLL1_MODE_OFF);

	const uint32_t cx_before        = cx_gdscr;
	const uint32_t cx_hw_before     = cx_hwctrl;
	uint32_t ahb_before             = cc_ahb;
	uint32_t smmu_before            = cc_smmu;
	const uint32_t gpll0_before     = gcc_gpll0;
	const uint32_t rcgr_cmd_before  = gmu_rcgr_cmd;
	const uint32_t rcgr_cfg_before  = gmu_rcgr_cfg;
	const uint32_t gmu_cbcr_before  = cc_gmu;
	const uint32_t ddrss_axi_before = gcc_ddrss_axi;
	const uint32_t memnoc_before    = gcc_memnoc;
	uint32_t cmddb_magic = 0, gfx_addr = 0, gfx_len = 0, cx_addr = 0, cx_len = 0, mx_addr = 0, mx_len = 0;

	/*
	 * Mode 3 (`gpuprobe cx`): power on gpu_cx_gdsc and enable AHB + SMMU vote clocks
	 * following ref/rui-gts7xlwifi/package/GpuPowerBoard.h lines 161-200.
	 * Plain `gpuprobe` (mode < 3) skips this block completely (0 writes).
	 */
	if (mode >= 3) {
		/*
		 * Step 1: gdsc_enable for gpu_cx_gdsc (VOTABLE with gds_hw_ctrl = 0x1540).
		 * Clear SW_COLLAPSE (bit 0) in cx_gdscr (0x106c, W1), wait 1 us, then poll
		 * cx_hw (0x1540) bit 31 (PWR_ON) every 10 us up to GPB_GDSC_POLL_US (2000 us).
		 *
		 * Rollback decision on timeout: following ref/rui-gts7xlwifi/package/GpuPowerBoard.h
		 * lines 172-184 and 203, do NOT re-assert SW_COLLAPSE if polling times out; leave
		 * the register state intact for inspection and stop before touching clocks or SMMU.
		 */
		if ((cx_gdscr & GDSCR_PWR_ON_BIT) == 0 && (cx_hwctrl & GDSCR_PWR_ON_BIT) == 0) {
			gpu_probe_wr32(g_gpucc_page, GPUCC_CX_GDSCR_OFF,
			    cx_gdscr & ~GDSCR_SW_COLLAPSE_BIT, 1);
			gpu_probe_spin_us(1);
			unsigned int waited_us = 0;
			for (;;) {
				cx_hwctrl = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_HWCTRL_OFF);
				if ((cx_hwctrl & GDSCR_PWR_ON_BIT) != 0 || waited_us >= GPB_GDSC_POLL_US) {
					break;
				}
				gpu_probe_spin_us(10);
				waited_us += 10;
			}
			cx_gdscr = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_GDSCR_OFF);
			if ((cx_hwctrl & GDSCR_PWR_ON_BIT) == 0 && (cx_gdscr & GDSCR_PWR_ON_BIT) == 0) {
				snprintf(reply, reply_cap,
				    "gpuprobe: stage=2(gpucc) stop=cx_gdsc_timeout "
				    "cx[0x%08x>0x%08x hw=0x%08x>0x%08x us=%u] "
				    "gcc[cfg_ahb=0x%08x memnoc=0x%08x snoc_dvm=0x%08x ddrss_axi=0x%08x misc=0x%08x gpll0=0x%08x] "
				    "gpucc[cx_gdscr=0x%08x cx_hw=0x%08x gx_gdscr=0x%08x ahb=0x%08x smmu=0x%08x gmu=0x%08x]\n",
				    cx_before, cx_gdscr, cx_hw_before, cx_hwctrl, waited_us,
				    gcc_cfg_ahb, gcc_memnoc, gcc_snoc_dvm, gcc_ddrss_axi, gcc_misc, gcc_gpll0,
				    cx_gdscr, cx_hwctrl, gx_gdscr, cc_ahb, cc_smmu, cc_gmu);
				gpu_probe_pmsg(reply);
				return -2;
			}
		}

		/*
		 * Step 2: Enable gpu_cc_ahb_clk (0x1078, W2) and gpu_cc_hlos1_vote_gpu_smmu_clk
		 * (0x5000, W3) if their ENABLE bit (bit 0) is 0, then poll CLK_OFF (bit 31) == 0
		 * every 10 us up to GPB_CLK_POLL_US (500 us).
		 *
		 * Rollback decision on timeout: following ref/rui-gts7xlwifi/package/GpuPowerBoard.h
		 * lines 184-199 and 203, do NOT disable the clocks or re-collapse CX_GDSC on timeout;
		 * stop immediately before reading SMMU GR0.
		 */
		cc_ahb = gpu_probe_rd32(g_gpucc_page, GPUCC_AHB_CBCR_OFF);
		cc_smmu = gpu_probe_rd32(g_gpucc_page, GPUCC_HLOS1_VOTE_SMMU_CLK_OFF);
		ahb_before = cc_ahb;
		smmu_before = cc_smmu;
		if ((cc_ahb & CBCR_CLK_ENABLE_BIT) == 0) {
			gpu_probe_wr32(g_gpucc_page, GPUCC_AHB_CBCR_OFF,
			    cc_ahb | CBCR_CLK_ENABLE_BIT, 2);
		}
		if ((cc_smmu & CBCR_CLK_ENABLE_BIT) == 0) {
			gpu_probe_wr32(g_gpucc_page, GPUCC_HLOS1_VOTE_SMMU_CLK_OFF,
			    cc_smmu | CBCR_CLK_ENABLE_BIT, 3);
		}
		unsigned int clk_waited_us = 0;
		for (;;) {
			cc_smmu = gpu_probe_rd32(g_gpucc_page, GPUCC_HLOS1_VOTE_SMMU_CLK_OFF);
			cc_ahb = gpu_probe_rd32(g_gpucc_page, GPUCC_AHB_CBCR_OFF);
			if (((cc_smmu & CBCR_CLK_OFF_BIT) == 0 && (cc_ahb & CBCR_CLK_OFF_BIT) == 0) ||
			    clk_waited_us >= GPB_CLK_POLL_US) {
				break;
			}
			gpu_probe_spin_us(10);
			clk_waited_us += 10;
		}
		cx_gdscr = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_GDSCR_OFF);
		cx_hwctrl = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_HWCTRL_OFF);
		cc_cxo = gpu_probe_rd32(g_gpucc_page, GPUCC_CXO_CBCR_OFF);
		if ((cc_smmu & CBCR_CLK_OFF_BIT) != 0 || (cc_ahb & CBCR_CLK_OFF_BIT) != 0) {
			const char *clk_why = (cc_smmu & CBCR_CLK_OFF_BIT) != 0 ?
			    "smmu_clk_timeout" : "ahb_clk_timeout";
			snprintf(reply, reply_cap,
			    "gpuprobe: stage=2(gpucc) stop=%s "
			    "cx[0x%08x>0x%08x hw=0x%08x>0x%08x ahb=0x%08x>0x%08x smmu=0x%08x>0x%08x us=%u] "
			    "gcc[cfg_ahb=0x%08x memnoc=0x%08x] "
			    "gpucc[cx_gdscr=0x%08x cx_hw=0x%08x gx_gdscr=0x%08x ahb=0x%08x smmu=0x%08x gmu=0x%08x]\n",
			    clk_why,
			    cx_before, cx_gdscr, cx_hw_before, cx_hwctrl,
			    ahb_before, cc_ahb, smmu_before, cc_smmu, clk_waited_us,
			    gcc_cfg_ahb, gcc_memnoc,
			    cx_gdscr, cx_hwctrl, gx_gdscr, cc_ahb, cc_smmu, cc_gmu);
			gpu_probe_pmsg(reply);
			return -2;
		}
	}

	/*
	 * Mode 6 (`gpuprobe gmuclk`): read AOP Command DB (0x80860000), vote GPLL0 for GPU (W4),
	 * configure GPU_CC_GMU_CLK_SRC RCG to 200 MHz (GPLL0 div / 1.5, W5..W8), set GMU wake/sleep
	 * (W9), enable the five GMU branch clocks (W10..W14), and poll CLK_OFF == 0
	 * (ref/rui-gts7xlwifi/package/GpuPowerBoard.h:235-380).
	 * Rollback policy on timeout: following GpuPowerBoard.h:258-323, stop immediately at the
	 * failing step without reverting prior clock/GDSC writes so post-write state is preserved.
	 */
	if (mode >= 6) {
		if (!g_cmd_db_page) {
			g_cmd_db_page = ml_io_map(GPB_CMD_DB_PHYS, GPB_CMD_DB_SIZE);
		}
		if (g_cmd_db_page) {
			cmddb_magic = gpu_probe_rd32(g_cmd_db_page, 4);
			(void)gpu_cmddb_find(g_cmd_db_page, "gfx.lvl", &gfx_addr, &gfx_len);
			(void)gpu_cmddb_find(g_cmd_db_page, "cx.lvl", &cx_addr, &cx_len);
			(void)gpu_cmddb_find(g_cmd_db_page, "mx.lvl", &mx_addr, &mx_len);
		}

		/* Step 6-1: GPLL0 GPU vote (0x00152000 bits 16:15 = 0x18000, W4) + 10 us delay */
		gcc_gpll0 = gpu_probe_rd32(g_gcc_vote_page, GCC_APCS_GPLL0_ENA_VOTE_OFF);
		if ((gcc_gpll0 & GPB_GPLL0_VOTES) != GPB_GPLL0_VOTES) {
			gpu_probe_wr32(g_gcc_vote_page, GCC_APCS_GPLL0_ENA_VOTE_OFF,
			    gcc_gpll0 | GPB_GPLL0_VOTES, 4);
		}
		gpu_probe_spin_us(10);
		gcc_gpll0 = gpu_probe_rd32(g_gcc_vote_page, GCC_APCS_GPLL0_ENA_VOTE_OFF);

		/* Step 6-2: GMU RCG 200 MHz (GPLL0 div sel=6, hid=2 -> 0x602, W5..W8) */
		gmu_rcgr_cmd = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF);
		gpu_probe_wr32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF,
		    gmu_rcgr_cmd | GPB_RCG_ROOT_EN, 5);
		unsigned int rcg_polls = 0;
		for (; rcg_polls < GPB_RCG_POLL_TRIES; rcg_polls++) {
			gmu_rcgr_cmd = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF);
			if ((gmu_rcgr_cmd & GPB_RCG_ROOT_OFF) == 0) {
				break;
			}
			gpu_probe_spin_us(1);
		}
		if ((gmu_rcgr_cmd & GPB_RCG_ROOT_OFF) != 0) {
			snprintf(reply, reply_cap,
			    "gpuprobe: stage=2(gpucc) stop=gmu_rcg_root_timeout "
			    "gmuclk[gpll0=0x%08x>0x%08x rcg_cmd=0x%08x>0x%08x polls=%u]\n",
			    gpll0_before, gcc_gpll0, rcgr_cmd_before, gmu_rcgr_cmd, rcg_polls);
			gpu_probe_pmsg(reply);
			return -2;
		}

		gmu_rcgr_cfg = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CFG_RCGR_OFF);
		gpu_probe_wr32(g_gpucc_page, GPUCC_GMU_CFG_RCGR_OFF,
		    (gmu_rcgr_cfg & ~GPB_RCG_CFG_CLEAR) | (GPB_GMU_SRC_SEL << 8) | GPB_GMU_SRC_HID, 6);

		gmu_rcgr_cmd = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF);
		gpu_probe_wr32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF,
		    gmu_rcgr_cmd | GPB_RCG_UPDATE, 7);
		unsigned int upd_polls = 0;
		for (; upd_polls < GPB_RCG_POLL_TRIES; upd_polls++) {
			gmu_rcgr_cmd = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF);
			if ((gmu_rcgr_cmd & GPB_RCG_UPDATE) == 0) {
				break;
			}
			gpu_probe_spin_us(1);
		}
		if ((gmu_rcgr_cmd & GPB_RCG_UPDATE) != 0) {
			gmu_rcgr_cfg = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CFG_RCGR_OFF);
			snprintf(reply, reply_cap,
			    "gpuprobe: stage=2(gpucc) stop=gmu_rcg_update_timeout "
			    "gmuclk[gpll0=0x%08x>0x%08x rcg=0x%08x/0x%08x>0x%08x/0x%08x polls=%u]\n",
			    gpll0_before, gcc_gpll0, rcgr_cmd_before, rcgr_cfg_before,
			    gmu_rcgr_cmd, gmu_rcgr_cfg, upd_polls);
			gpu_probe_pmsg(reply);
			return -2;
		}

		gpu_probe_wr32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF,
		    gmu_rcgr_cmd & ~GPB_RCG_ROOT_EN, 8);
		gmu_rcgr_cmd = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF);
		gmu_rcgr_cfg = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CFG_RCGR_OFF);

		/* Step 6-3: Set wake/sleep fields (0xff0) in GPU_CC_CX_GMU_CBCR (0x1098, W9) */
		cc_gmu = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_GMU_CBCR_OFF);
		if ((cc_gmu & GPB_CX_GMU_WAKE_SLEEP) != GPB_CX_GMU_WAKE_SLEEP) {
			gpu_probe_wr32(g_gpucc_page, GPUCC_CX_GMU_CBCR_OFF,
			    cc_gmu | GPB_CX_GMU_WAKE_SLEEP, 9);
		}

		/* Step 6-4: Enable the 5 GMU branch clocks (W10..W14) and poll CLK_OFF == 0 */
		cc_ahb = gpu_probe_rd32(g_gpucc_page, GPUCC_AHB_CBCR_OFF);
		if ((cc_ahb & CBCR_CLK_ENABLE_BIT) == 0) {
			gpu_probe_wr32(g_gpucc_page, GPUCC_AHB_CBCR_OFF,
			    cc_ahb | CBCR_CLK_ENABLE_BIT, 10);
		}
		cc_gmu = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_GMU_CBCR_OFF);
		if ((cc_gmu & CBCR_CLK_ENABLE_BIT) == 0) {
			gpu_probe_wr32(g_gpucc_page, GPUCC_CX_GMU_CBCR_OFF,
			    cc_gmu | CBCR_CLK_ENABLE_BIT, 11);
		}
		cc_cxo = gpu_probe_rd32(g_gpucc_page, GPUCC_CXO_CBCR_OFF);
		if ((cc_cxo & CBCR_CLK_ENABLE_BIT) == 0) {
			gpu_probe_wr32(g_gpucc_page, GPUCC_CXO_CBCR_OFF,
			    cc_cxo | CBCR_CLK_ENABLE_BIT, 12);
		}
		gcc_ddrss_axi = gpu_probe_rd32(g_gcc_gpu_page, GCC_DDRSS_GPU_AXI_CBCR_OFF);
		if ((gcc_ddrss_axi & CBCR_CLK_ENABLE_BIT) == 0) {
			gpu_probe_wr32(g_gcc_gpu_page, GCC_DDRSS_GPU_AXI_CBCR_OFF,
			    gcc_ddrss_axi | CBCR_CLK_ENABLE_BIT, 13);
		}
		gcc_memnoc = gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_MEMNOC_GFX_CBCR_OFF);
		if ((gcc_memnoc & CBCR_CLK_ENABLE_BIT) == 0) {
			gpu_probe_wr32(g_gcc_gpu_page, GCC_GPU_MEMNOC_GFX_CBCR_OFF,
			    gcc_memnoc | CBCR_CLK_ENABLE_BIT, 14);
		}

		unsigned int gmu_polls = 0;
		for (; gmu_polls < GPB_RCG_POLL_TRIES; gmu_polls++) {
			cc_gmu = gpu_probe_rd32(g_gpucc_page, GPUCC_CX_GMU_CBCR_OFF);
			cc_ahb = gpu_probe_rd32(g_gpucc_page, GPUCC_AHB_CBCR_OFF);
			if ((cc_gmu & CBCR_CLK_OFF_BIT) == 0 && (cc_ahb & CBCR_CLK_OFF_BIT) == 0) {
				break;
			}
			gpu_probe_spin_us(1);
		}
		cc_cxo = gpu_probe_rd32(g_gpucc_page, GPUCC_CXO_CBCR_OFF);
		gcc_ddrss_axi = gpu_probe_rd32(g_gcc_gpu_page, GCC_DDRSS_GPU_AXI_CBCR_OFF);
		gcc_memnoc = gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_MEMNOC_GFX_CBCR_OFF);
		gmu_rcgr_cmd = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CMD_RCGR_OFF);
		gmu_rcgr_cfg = gpu_probe_rd32(g_gpucc_page, GPUCC_GMU_CFG_RCGR_OFF);
		if ((cc_gmu & CBCR_CLK_OFF_BIT) != 0 || (cc_ahb & CBCR_CLK_OFF_BIT) != 0) {
			snprintf(reply, reply_cap,
			    "gpuprobe: stage=2(gpucc) stop=gmu_clk_timeout "
			    "gmuclk[gpll0=0x%08x>0x%08x rcg=0x%08x/0x%08x>0x%08x/0x%08x "
			    "gmu=0x%08x>0x%08x axi=0x%08x>0x%08x memnoc=0x%08x>0x%08x polls=%u]\n",
			    gpll0_before, gcc_gpll0, rcgr_cmd_before, rcgr_cfg_before,
			    gmu_rcgr_cmd, gmu_rcgr_cfg, gmu_cbcr_before, cc_gmu,
			    ddrss_axi_before, gcc_ddrss_axi, memnoc_before, gcc_memnoc, gmu_polls);
			gpu_probe_pmsg(reply);
			return -2;
		}
	}

	/*
	 * Gate 2 -> 3 (GpuPowerBoard.h:203, GpuProbe.cpp:447):
	 * GPU SMMU (0x03da0000) and GMU (0x03d6a000) live behind GPU_CC_CX_GDSCR (PWR_ON bit 31)
	 * and GPU_CC_HLOS1_VOTE_GPU_SMMU_CLK (CLK_OFF bit 31 == 0).
	 */
	const bool cx_gdsc_on  = ((cx_gdscr & GDSCR_PWR_ON_BIT) != 0) || ((cx_hwctrl & GDSCR_PWR_ON_BIT) != 0);
	const bool smmu_clk_on = (cc_smmu & CBCR_CLK_OFF_BIT) == 0;
	if (!cx_gdsc_on || !smmu_clk_on) {
		const char *why = !cx_gdsc_on ? "cx_gdsc_off" : "smmu_clk_off";
		snprintf(reply, reply_cap,
		    "gpuprobe: stage=2(gpucc) stop=%s "
		    "gcc[cfg_ahb=0x%08x memnoc=0x%08x snoc_dvm=0x%08x ddrss_axi=0x%08x misc=0x%08x gpll0=0x%08x] "
		    "gpucc[cx_gdscr=0x%08x cx_hw=0x%08x gx_gdscr=0x%08x ahb=0x%08x smmu=0x%08x gmu=0x%08x "
		    "cxo=0x%08x cxo_aon=0x%08x rcgr_cmd=0x%08x rcgr_cfg=0x%08x pll1=0x%08x]\n",
		    why,
		    gcc_cfg_ahb, gcc_memnoc, gcc_snoc_dvm, gcc_ddrss_axi, gcc_misc, gcc_gpll0,
		    cx_gdscr, cx_hwctrl, gx_gdscr, cc_ahb, cc_smmu, cc_gmu,
		    cc_cxo, cc_cxo_aon, gmu_rcgr_cmd, gmu_rcgr_cfg, pll1_mode);
		gpu_probe_pmsg(reply);
		return 2;
	}

	/* ---- Stage 3: GPU SMMU GR0 (+ optional GMU status if GMU/AHB clocks are live) --------- */
	gpu_probe_pmsg("[PONG_GPU] P3 smmu_gr0\n");
	if (!g_smmu_gr0_page) {
		g_smmu_gr0_page = ml_io_map(GPU_SMMU_GR0_PHYS, GPU_SMMU_GR0_SIZE);
	}
	if (!g_smmu_gr0_page) {
		snprintf(reply, reply_cap,
		    "gpuprobe: stage=2(gpucc) stop=smmu_map_failed "
		    "gpucc[cx_gdscr=0x%08x gx_gdscr=0x%08x ahb=0x%08x smmu=0x%08x gmu=0x%08x]\n",
		    cx_gdscr, gx_gdscr, cc_ahb, cc_smmu, cc_gmu);
		gpu_probe_pmsg(reply);
		return -3;
	}

	const uint32_t smmu_scr0  = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SCR0_OFF);
	const uint32_t smmu_sacr  = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SACR_OFF);
	const uint32_t smmu_idr0  = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_IDR0_OFF);
	const uint32_t smmu_idr1  = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_IDR1_OFF);
	const uint32_t smmu_idr2  = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_IDR2_OFF);
	const uint32_t smmu_sgfsr = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SGFSR_OFF);

	uint32_t smr_count = smmu_idr0 & 0xffu;
	if (smr_count > 128u) {
		smr_count = 128u;
	}
	uint32_t valid_smr = 0;
	uint32_t smr0 = 0, s2cr0 = 0;
	for (uint32_t i = 0; i < smr_count; i++) {
		const uint32_t smr = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SMR_BASE_OFF + i * 4u);
		if ((smr & 0x80000000u) != 0) {
			const uint32_t s2cr = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_S2CR_BASE_OFF + i * 4u);
			if (valid_smr == 0) {
				smr0 = smr;
				s2cr0 = s2cr;
			}
			valid_smr++;
		}
	}

	/*
	 * Mode 10 (`gpuprobe gsmmu`): does this SMMU take a write from here? The precedent had to settle that before
	 * its GMU context (GpuProbe.cpp:314-325): the highest stream match register gets a valid-looking value, is
	 * read back, and gets its old value back. The slot must be unused (valid bit clear); its S2CR is not
	 * touched, so a stream matching the value for those few microseconds would only fault as before.
	 * Also lists the six SMR / S2CR pairs: the GMU context will want slots 2 and 3 (streams 5 and 0x405) and
	 * the GPU's slots 0, 1, 4 and 5 (GpuProbe.cpp:249, 637-640).
	 */
	char gsmmu_extra[440];
	gsmmu_extra[0] = '\0';
	if (mode == 10) {
		uint32_t smr[6], s2cr[6];

		for (unsigned int i = 0; i < 6; i++) {
			smr[i] = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SMR_BASE_OFF + i * 4u);
			s2cr[i] = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_S2CR_BASE_OFF + i * 4u);
		}
		if (smr_count < 1u || smr_count > 6u) {
			snprintf(gsmmu_extra, sizeof(gsmmu_extra), " gsmmu[stop=slots n=%u]", smr_count);
		} else if (pong_gpu_gmu_attempted()) {
			snprintf(gsmmu_extra, sizeof(gsmmu_extra), " gsmmu[stop=gmustart_ran]");
		} else if (smr[smr_count - 1u] & 0x80000000u) {
			snprintf(gsmmu_extra, sizeof(gsmmu_extra), " gsmmu[stop=last_slot_in_use n=%u smr=%#x]", smr_count,
			    smr[smr_count - 1u]);
		} else {
			const unsigned int off = SMMU_GR0_SMR_BASE_OFF + (smr_count - 1u) * 4u;
			const uint32_t was = smr[smr_count - 1u];
			uint32_t got, back;

			gpu_probe_wr32(g_smmu_gr0_page, off, 0x8000007fu, 60);
			got = gpu_probe_rd32(g_smmu_gr0_page, off);
			gpu_probe_wr32(g_smmu_gr0_page, off, was, 61);
			back = gpu_probe_rd32(g_smmu_gr0_page, off);
			/* 11-13: 0x8000007f read back 0. The camera SMMU of the same tablet took only the stock kernel's exact
			 * stream ids (rui camera-notes.md), so the same slot gets the GMU's stream 5 with no mask, and its old
			 * value back. The slot's S2CR is type FAULT and the GMU is in reset: nothing can match meanwhile. */
			gpu_probe_wr32(g_smmu_gr0_page, off, 0x80000005u, 62);
			const uint32_t got5 = gpu_probe_rd32(g_smmu_gr0_page, off);
			gpu_probe_wr32(g_smmu_gr0_page, off, was, 63);
			/* The stock device tree's pairs for this SMMU (kgsl-smmu@3da0000 qcom,actlr: id 5 and 7 with mask 0x400):
			 * the apps SMMU took exactly the pair its device tree names for PCIe0 (0x1c00 / 0x7f). Then the same free
			 * slot's S2CR (the canonical FAULT word) and one control bit of sCR0 (GFIE), each read back and restored:
			 * no SMR is valid, so no stream is routed and no global fault can be pending meanwhile. */
			gpu_probe_wr32(g_smmu_gr0_page, off, 0x84000005u, 64);
			const uint32_t got_m5 = gpu_probe_rd32(g_smmu_gr0_page, off);
			gpu_probe_wr32(g_smmu_gr0_page, off, 0x84000007u, 65);
			const uint32_t got_m7 = gpu_probe_rd32(g_smmu_gr0_page, off);
			gpu_probe_wr32(g_smmu_gr0_page, off, was, 66);
			const unsigned int s2off = SMMU_GR0_S2CR_BASE_OFF + (smr_count - 1u) * 4u;
			const uint32_t s2was = s2cr[smr_count - 1u];
			gpu_probe_wr32(g_smmu_gr0_page, s2off, 0x00020000u, 67);
			const uint32_t s2got = gpu_probe_rd32(g_smmu_gr0_page, s2off);
			gpu_probe_wr32(g_smmu_gr0_page, s2off, s2was, 68);
			gpu_probe_wr32(g_smmu_gr0_page, SMMU_GR0_SCR0_OFF, smmu_scr0 ^ 4u, 69);
			const uint32_t scr0_got = gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SCR0_OFF);
			gpu_probe_wr32(g_smmu_gr0_page, SMMU_GR0_SCR0_OFF, smmu_scr0, 70);
			snprintf(gsmmu_extra, sizeof(gsmmu_extra),
			    " gsmmu[n=%u smr=%x/%x/%x/%x/%x/%x s2cr=%x/%x/%x/%x/%x/%x wr=%#x>%#x>%#x %s gfsr=%#x sid5=%#x>%#x scr0=%#x acr=%#x m5=%#x m7=%#x s2=%#x>%#x>%#x scr0w=%#x>%#x dvm=%#x mem=%#x]",
			    smr_count, smr[0], smr[1], smr[2], smr[3], smr[4], smr[5],
			    s2cr[0], s2cr[1], s2cr[2], s2cr[3], s2cr[4], s2cr[5], was, got, back,
			    got == 0x8000007fu ? "writable" : got == was ? "refused" : "partial",
			    gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SGFSR_OFF), got5,
			    gpu_probe_rd32(g_smmu_gr0_page, off), smmu_scr0, smmu_sacr, got_m5, got_m7, s2was, s2got,
			    gpu_probe_rd32(g_smmu_gr0_page, s2off), scr0_got, gpu_probe_rd32(g_smmu_gr0_page, SMMU_GR0_SCR0_OFF),
			    gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_SNOC_DVM_GFX_CBCR_OFF),
			    gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_MEMNOC_GFX_CBCR_OFF));
		}
	}

	bool gmu_read = false;
	bool gmupre_read = false;
	uint32_t gmu_rst = 0, gmu_fw = 0, gmu_gx = 0, gmu_hfi = 0, gmu_irq = 0, gmu_fence = 0;
	uint32_t gmu_intr = 0, rscc_seq = 0, rscc_rsc = 0;
	char gmufw_extra[256];
	gmufw_extra[0] = '\0';
	char rsc_extra[200];
	rsc_extra[0] = '\0';
	bool gmufw_ok = false;
	if ((cc_ahb & CBCR_CLK_OFF_BIT) == 0 && (cc_gmu & CBCR_CLK_OFF_BIT) == 0) {
		gpu_probe_pmsg("[PONG_GPU] P3b gmu_regs\n");
		if (!g_gmu_14k_page) {
			g_gmu_14k_page = ml_io_map(GMU_PAGE_14K_PHYS, GMU_PAGE_14K_SIZE);
		}
		if (!g_gmu_24k_page) {
			g_gmu_24k_page = ml_io_map(GMU_PAGE_24K_PHYS, GMU_PAGE_24K_SIZE);
		}
		if (g_gmu_14k_page && g_gmu_24k_page) {
			gmu_rst   = gpu_probe_rd32(g_gmu_14k_page, GMU_CM3_SYSRESET_OFF);
			gmu_fw    = gpu_probe_rd32(g_gmu_14k_page, GMU_CM3_FW_INIT_RESULT_OFF);
			gmu_gx    = gpu_probe_rd32(g_gmu_14k_page, GMU_GX_PWR_CLK_STATUS_OFF);
			gmu_hfi   = gpu_probe_rd32(g_gmu_14k_page, GMU_HFI_CTRL_STATUS_OFF);
			gmu_irq   = gpu_probe_rd32(g_gmu_24k_page, GMU_AO_HOST_INT_STATUS_OFF);
			gmu_fence = gpu_probe_rd32(g_gmu_24k_page, GMU_AHB_FENCE_STATUS_OFF);
			gmu_read  = true;
		}
		/*
		 * Mode 7 (`gpuprobe gmu`): read-only cold-start preconditions (A650Gmu.c:140-149, 51-55),
		 * following GpuPowerBoard.h:324-339 which reads the RSCC only with CX on and the AHB + CX GMU
		 * clocks running (both hold here). No register is written and no firmware is loaded.
		 */
		if (mode >= 7 && gmu_read) {
			gpu_probe_pmsg("[PONG_GPU] P3c gmu_rscc_pre\n");
			gmu_intr = gpu_probe_rd32(g_gmu_14k_page, GMU_GMU2HOST_INTR_INFO_OFF);
			if (!g_rscc_page) {
				g_rscc_page = ml_io_map(GMU_RSCC_PAGE_PHYS, GMU_RSCC_PAGE_SIZE);
			}
			if (g_rscc_page) {
				rscc_seq = gpu_probe_rd32(g_rscc_page, GMU_RSCC_SEQ_BUSY_OFF);
				rscc_rsc = gpu_probe_rd32(g_rscc_page, GMU_RSCC_RSC_STATUS0_OFF);
				gmupre_read = true;
			}
		}
		/*
		 * Mode 8 (`gpuprobe gmufw`): load a650_gmu.bin's TCM blocks into GMU memory and read them
		 * back (a6xx_gmu_fw_load, A650Gmu.c:194-223). The GMU is still held in reset (CM3_SYSRESET
		 * is not released here), so only the ITCM/DTCM blocks are written through the GMU register
		 * window; the icache/dummy blocks need the GMU's SMMU context and are only summarized.
		 * Precondition is mode 7's `ready` (sysreset==1, sequencer idle, no stale HFI, no faults).
		 */
		if (mode >= 8 && mode <= 10 && gmu_read && gmupre_read) {
			const uint32_t ao_f8  = gmu_irq & GMU_AO_FATAL_BITS;
			const uint32_t cm3_f8 = gmu_intr & GMU_CM3_FATAL_BITS;
			const bool ready8 = (gmu_rst == 1u) && (rscc_seq == 0u) &&
			    ((gmu_hfi & 1u) == 0u) && (ao_f8 == 0u) && (cm3_f8 == 0u);
			if (!ready8) {
				snprintf(gmufw_extra, sizeof(gmufw_extra),
				    " gmufw[stop=not_ready rst=%u seq=%u hfi=%u ao=%#x cm3=%#x]",
				    gmu_rst, rscc_seq, gmu_hfi & 1u, ao_f8, cm3_f8);
			} else {
				const uint8_t *fw = NULL;
				uint32_t fw_len = 0;
				if (pong_fw_lookup("a650_gmu.bin", &fw, &fw_len) != 0 || !fw ||
				    fw_len < GMUFW_BLOCK_HDR) {
					snprintf(gmufw_extra, sizeof(gmufw_extra),
					    " gmufw[stop=firmware_missing]");
				} else {
					struct gmufw_block blocks[GMUFW_MAX_BLOCKS];
					uint32_t nblocks = 0;
					const int prc = gpu_gmufw_parse(fw, fw_len, blocks,
					    GMUFW_MAX_BLOCKS, &nblocks);
					if (prc != 0) {
						snprintf(gmufw_extra, sizeof(gmufw_extra),
						    " gmufw[stop=bad_fw rc=%d fw=%u]", prc, fw_len);
					} else if (!g_gmu_tcm_page &&
					    !(g_gmu_tcm_page = ml_io_map(GMU_TCM_PHYS, GMU_TCM_SIZE))) {
						snprintf(gmufw_extra, sizeof(gmufw_extra),
						    " gmufw[stop=tcm_map_failed]");
					} else {
						uint32_t tcm_blocks = 0, mismatch = 0;
						uint32_t first_blk = UINT32_MAX, first_off = 0;
						uint32_t icache_blocks = 0, icache_bytes = 0;
						uint32_t dummy_blocks = 0, dummy_bytes = 0;
						unsigned int wstep = 15;
						for (uint32_t i = 0; i < nblocks; i++) {
							if (blocks[i].region != GMUFW_REGION_ITCM &&
							    blocks[i].region != GMUFW_REGION_DTCM) {
								continue;
							}
							gpu_probe_blk_write(g_gmu_tcm_page,
							    gpu_gmufw_tcm_off(&blocks[i]),
							    fw + blocks[i].payload_off, blocks[i].len,
							    wstep++, i, blocks[i].addr);
							tcm_blocks++;
						}
						for (uint32_t i = 0; i < nblocks; i++) {
							if (blocks[i].region != GMUFW_REGION_ITCM &&
							    blocks[i].region != GMUFW_REGION_DTCM) {
								continue;
							}
							uint32_t off = 0;
							const uint32_t m = gpu_probe_blk_verify(g_gmu_tcm_page,
							    gpu_gmufw_tcm_off(&blocks[i]),
							    fw + blocks[i].payload_off, blocks[i].len, &off);
							if (m && first_blk == UINT32_MAX) {
								first_blk = i;
								first_off = off;
							}
							mismatch += m;
						}
						for (uint32_t i = 0; i < nblocks; i++) {
							if (blocks[i].region == GMUFW_REGION_ICACHE) {
								icache_blocks++;
								icache_bytes += blocks[i].len;
							} else if (blocks[i].region == GMUFW_REGION_DUMMY) {
								dummy_blocks++;
								dummy_bytes += blocks[i].len;
							}
						}
						if (mismatch) {
							snprintf(gmufw_extra, sizeof(gmufw_extra),
							    " gmufw[fw=%u blk=%u tcm=%u mis=%u first=blk%u:%u "
							    "next=ic:%u/%u,dm:%u/%u]",
							    fw_len, nblocks, tcm_blocks, mismatch,
							    first_blk, first_off,
							    icache_blocks, icache_bytes, dummy_blocks, dummy_bytes);
						} else {
							gmufw_ok = true;
							snprintf(gmufw_extra, sizeof(gmufw_extra),
							    " gmufw[fw=%u blk=%u tcm=%u mis=0 first=- "
							    "next=ic:%u/%u,dm:%u/%u]",
							    fw_len, nblocks, tcm_blocks,
							    icache_blocks, icache_bytes, dummy_blocks, dummy_bytes);
						}
					}
				}
			}
		}
		/*
		 * Mode 9 (`gpuprobe rsc`): A650Gmu.c Phase 2 (:150-182: the interrupt clear and mask, the RSC set-up
		 * table, a6xx_rpmh_stop) and Phase 3 (:183-192: the FAL interfaces, register retention, the RSC
		 * wake-up). Only after mode 8 read the firmware back without a difference. The CM3 stays in reset. Once
		 * per boot: a later call only reads. A failure puts the GMU back in reset as reset_after_failure does
		 * and there is no second attempt.
		 */
		if (mode >= 9 && mode <= 10 && gmufw_ok) {
			if (!g_pdc_page) {
				g_pdc_page = ml_io_map(GMU_PDC_PAGE_PHYS, GMU_PDC_PAGE_SIZE);
			}
			if (!g_pdc_page) {
				snprintf(rsc_extra, sizeof(rsc_extra), " rsc[stop=pdc_map_failed]");
			} else if (g_gmu_rsc_state != 0) {
				snprintf(rsc_extra, sizeof(rsc_extra), " rsc[%s ack=%#x seqbusy=%u status0=%#x]",
				    g_gmu_rsc_state > 0 ? "done" : "poisoned",
				    gpu_probe_rd32(g_gmu_24k_page, GMU_RSCC_CONTROL_ACK_OFF),
				    gpu_probe_rd32(g_rscc_page, GMU_RSCC_SEQ_BUSY_OFF),
				    gpu_probe_rd32(g_rscc_page, GMU_RSCC_RSC_STATUS0_OFF));
			} else {
				const char *stop = NULL, *rstop = "-";
				uint32_t status0 = 0, ack = 0, seq = 0, ao, cm3;
				unsigned int w = 40;

				gpu_probe_pmsg("[PONG_GPU] P3e rsc_phase2\n");
				gpu_probe_wr32(g_gmu_24k_page, GMU_AO_HOST_INTERRUPT_CLR_OFF, ~0u, w++);
				gpu_probe_wr32(g_gmu_24k_page, GMU_AO_HOST_INTERRUPT_MASK_OFF, ~GMU_AO_FATAL_BITS, w++);
				gpu_probe_wr32(g_gmu_14k_page, GMU_GMU2HOST_INTR_CLR_OFF, ~0u, w++);
				ao = gpu_probe_rd32(g_gmu_24k_page, GMU_AO_HOST_INT_STATUS_OFF) & GMU_AO_FATAL_BITS;
				cm3 = gpu_probe_rd32(g_gmu_14k_page, GMU_GMU2HOST_INTR_INFO_OFF) & GMU_CM3_FATAL_BITS;
				if (ao || cm3) {
					stop = "fault";
				} else {
					for (unsigned int i = 0; i < sizeof(gmu_rsc_table) / sizeof(gmu_rsc_table[0]); i++) {
						gpu_probe_wr32(gmu_rsc_table[i].pdc ? g_pdc_page : g_rscc_page, gmu_rsc_table[i].off,
						    gmu_rsc_table[i].val, w++);
					}
					/* a6xx_rpmh_stop: Linux reports a timeout here and goes on; so does the precedent */
					gpu_probe_wr32(g_gmu_24k_page, GMU_RSCC_CONTROL_REQ_OFF, 1u, w++);
					rstop = gpu_probe_poll32(g_rscc_page, GMU_RSCC_RSC_STATUS0_OFF, 1u << 16, 1u << 16,
					    &status0) ? "timeout" : "ok";
					gpu_probe_wr32(g_gmu_24k_page, GMU_RSCC_CONTROL_REQ_OFF, 0u, w++);
					gpu_probe_pmsg("[PONG_GPU] P3f rsc_phase3\n");
					gpu_probe_wr32(g_gmu_14k_page, GMU_CX_FALNEXT_INTF_OFF, 1u, w++);
					gpu_probe_wr32(g_gmu_14k_page, GMU_CX_FAL_INTF_OFF, 1u, w++);
					gpu_probe_wr32(g_gmu_14k_page, GMU_GENERAL_7_OFF, 1u, w++);
					gpu_probe_wr32(g_gmu_24k_page, GMU_RSCC_CONTROL_REQ_OFF, 1u << 1, w++);
					if (gpu_probe_poll32(g_gmu_24k_page, GMU_RSCC_CONTROL_ACK_OFF, 1u << 1, 1u << 1, &ack)) {
						stop = "ack_timeout";
					} else if (gpu_probe_poll32(g_rscc_page, GMU_RSCC_SEQ_BUSY_OFF, ~0u, 0u, &seq)) {
						stop = "seq_timeout";
					} else {
						gpu_probe_wr32(g_gmu_24k_page, GMU_RSCC_CONTROL_REQ_OFF, 0u, w++);
					}
					ao = gpu_probe_rd32(g_gmu_24k_page, GMU_AO_HOST_INT_STATUS_OFF) & GMU_AO_FATAL_BITS;
					cm3 = gpu_probe_rd32(g_gmu_14k_page, GMU_GMU2HOST_INTR_INFO_OFF) & GMU_CM3_FATAL_BITS;
					if (!stop && (ao || cm3)) {
						stop = "fault";
					}
				}
				if (stop) {
					gpu_probe_wr32(g_gmu_14k_page, GMU_CM3_SYSRESET_OFF, 1u, w++);
					g_gmu_rsc_state = -1;
				} else {
					g_gmu_rsc_state = 1;
				}
				snprintf(rsc_extra, sizeof(rsc_extra),
				    " rsc[stop=%s rstop=%s/%#x ack=%#x seqbusy=%u ao=%#x cm3=%#x w=%u next=smmu]",
				    stop ? stop : "none", rstop, status0, ack, seq, ao, cm3, w - 40u);
			}
		}
	}

	/* Mode 11 (`gpuprobe gmustart`): the GMU cold start (pong_gpu_gmu.c), only from mode 7's ready state. */
	char gmus_extra[600];
	gmus_extra[0] = '\0';
	if (mode == 11) {
		cc_cxo = gpu_probe_rd32(g_gpucc_page, GPUCC_CXO_CBCR_OFF);
		gcc_ddrss_axi = gpu_probe_rd32(g_gcc_gpu_page, GCC_DDRSS_GPU_AXI_CBCR_OFF);
		gcc_memnoc = gpu_probe_rd32(g_gcc_gpu_page, GCC_GPU_MEMNOC_GFX_CBCR_OFF);
		const bool ddr11 = ((cc_cxo | gcc_ddrss_axi | gcc_memnoc) & CBCR_CLK_OFF_BIT) == 0u &&
		    (gcc_ddrss_axi & gcc_memnoc & CBCR_CLK_ENABLE_BIT) != 0u;
		const bool ready11 = gmu_read && gmupre_read && gmu_rst == 1u && rscc_seq == 0u && (gmu_hfi & 1u) == 0u &&
		    (gmu_irq & GMU_AO_FATAL_BITS) == 0u && (gmu_intr & GMU_CM3_FATAL_BITS) == 0u && ddr11;

		if (!ready11) {
			snprintf(gmus_extra, sizeof(gmus_extra),
			    " gmustart[stop=not_ready read=%d/%d rst=%u seq=%u hfi=%u axi=%#x memnoc=%#x cxo=%#x]",
			    gmu_read, gmupre_read, gmu_rst, rscc_seq, gmu_hfi & 1u, gcc_ddrss_axi, gcc_memnoc, cc_cxo);
		} else {
			gpu_probe_pmsg("[PONG_GPU] P11 gmustart\n");
			(void)pong_gpu_gmu_start(gmus_extra, sizeof(gmus_extra));
		}
	}

	char gmuclk_extra[760];
	size_t extra_len = 0;
	gmuclk_extra[0] = '\0';
	if (mode >= 6 && mode < 8) {      /* modes 8 and up leave these out: confirmed on the tablet, and the line was 885 of 896 bytes */
		extra_len = (size_t)snprintf(gmuclk_extra, sizeof(gmuclk_extra),
		    " gmuclk[gpll0=0x%08x>0x%08x rcg=0x%08x/0x%08x>0x%08x/0x%08x "
		    "gmu=0x%08x>0x%08x axi=0x%08x>0x%08x memnoc=0x%08x>0x%08x] "
		    "cmddb[magic=0x%08x gfx=0x%x/%u cx=0x%x/%u mx=0x%x/%u]",
		    gpll0_before, gcc_gpll0, rcgr_cmd_before, rcgr_cfg_before,
		    gmu_rcgr_cmd, gmu_rcgr_cfg, gmu_cbcr_before, cc_gmu,
		    ddrss_axi_before, gcc_ddrss_axi, memnoc_before, gcc_memnoc,
		    cmddb_magic, gfx_addr, gfx_len, cx_addr, cx_len, mx_addr, mx_len);
	}
	if (mode >= 7 && gmupre_read && extra_len < sizeof(gmuclk_extra)) {
		const uint32_t ao_fault  = gmu_irq & GMU_AO_FATAL_BITS;
		const uint32_t cm3_fault = gmu_intr & GMU_CM3_FATAL_BITS;
		const unsigned int ready = (gmu_rst == 1u) && (rscc_seq == 0u) &&
		    ((gmu_hfi & 1u) == 0u) && (ao_fault == 0u) && (cm3_fault == 0u);
		extra_len += (size_t)snprintf(gmuclk_extra + extra_len, sizeof(gmuclk_extra) - extra_len,
		    " gmupre[ready=%u sysreset=%u seqbusy=%u rsc=%#x intr=%#x next=fwload]",
		    ready, gmu_rst, rscc_seq, rscc_rsc, gmu_intr);
	}
	if (mode >= 8 && gmufw_extra[0] != '\0' && extra_len < sizeof(gmuclk_extra)) {
		extra_len += (size_t)snprintf(gmuclk_extra + extra_len, sizeof(gmuclk_extra) - extra_len,
		    "%s", gmufw_extra);
	}
	if (mode >= 9 && rsc_extra[0] != '\0' && extra_len < sizeof(gmuclk_extra)) {
		extra_len += (size_t)snprintf(gmuclk_extra + extra_len, sizeof(gmuclk_extra) - extra_len,
		    "%s", rsc_extra);
	}
	if (mode == 11 && extra_len < sizeof(gmuclk_extra)) {
		extra_len += (size_t)snprintf(gmuclk_extra + extra_len, sizeof(gmuclk_extra) - extra_len, "%s", gmus_extra);
	}
	if (mode >= 10 && gsmmu_extra[0] != '\0' && extra_len < sizeof(gmuclk_extra)) {
		extra_len += (size_t)snprintf(gmuclk_extra + extra_len, sizeof(gmuclk_extra) - extra_len,
		    "%s", gsmmu_extra);
	}

	/*
	 * Gate 3 -> 4:
	 * Reading Adreno 650 RBBM_STATUS (0x03d00840) requires GPU_CC_AHB_CBCR (CLK_OFF == 0)
	 * and GPU_CC_GX_GDSCR (PWR_ON == 1).
	 */
	const bool gpucc_ahb_on = (cc_ahb & CBCR_CLK_OFF_BIT) == 0;
	/* GX registers only when the GMU reports GX powered AND clocked (SPTPRAC_PWR_CLK_STATUS bits 6/7 clear, Linux
	 * a6xx_gmu_gx_is_on), with the GDSC re-read now: after a half-done `gpuprobe gxon` the head switch can be on with the
	 * GX clock off, and an AHB read of an unclocked GX block hangs the bus (review 11-15) */
	const bool gx_gdsc_on   = (gpu_probe_rd32(g_gpucc_page, GPUCC_GX_GDSCR_OFF) & GDSCR_PWR_ON_BIT) != 0 && gmu_read &&
	    (gmu_gx & 0xc0u) == 0u;
	if (!gpucc_ahb_on || !gx_gdsc_on) {
		if (mode >= 8) {
			snprintf(reply, reply_cap,
			    "gpuprobe: stage=3(smmu_gr0) stop=%s gmu[rst=0x%x fw=0x%x gx=0x%x hfi=0x%x irq=0x%x fence=0x%x]%s\n",
			    !gpucc_ahb_on ? "gpucc_ahb_off" : (gmu_read && (gmu_gx & 0xc0u) == 0x80u) ? "gx_clk_off" : "gx_gdsc_off", gmu_rst, gmu_fw, gmu_gx, gmu_hfi, gmu_irq, gmu_fence,
			    gmuclk_extra);
			gpu_probe_pmsg(reply);
			return 3;
		}
		const char *why = !gpucc_ahb_on ? "gpucc_ahb_off" : (gmu_read && (gmu_gx & 0xc0u) == 0x80u) ? "gx_clk_off" : "gx_gdsc_off";
		snprintf(reply, reply_cap,
		    "gpuprobe: stage=3(smmu_gr0) stop=%s "
		    "cx[0x%08x>0x%08x hw=0x%08x>0x%08x ahb=0x%08x>0x%08x smmu=0x%08x>0x%08x] "
		    "gcc[cfg_ahb=0x%08x memnoc=0x%08x] "
		    "gpucc[cx_gdscr=0x%08x gx_gdscr=0x%08x ahb=0x%08x smmu=0x%08x gmu=0x%08x] "
		    "smmu[scr0=0x%08x sacr=0x%08x id0=0x%08x id1=0x%08x id2=0x%08x gfsr=0x%08x "
		    "valid=%u smr0=0x%08x s2cr0=0x%08x] "
		    "gmu[read=%u rst=0x%08x fw=0x%08x gx=0x%08x hfi=0x%08x irq=0x%08x fence=0x%08x]%s\n",
		    why,
		    cx_before, cx_gdscr, cx_hw_before, cx_hwctrl, ahb_before, cc_ahb, smmu_before, cc_smmu,
		    gcc_cfg_ahb, gcc_memnoc,
		    cx_gdscr, gx_gdscr, cc_ahb, cc_smmu, cc_gmu,
		    smmu_scr0, smmu_sacr, smmu_idr0, smmu_idr1, smmu_idr2, smmu_sgfsr,
		    valid_smr, smr0, s2cr0,
		    gmu_read ? 1u : 0u, gmu_rst, gmu_fw, gmu_gx, gmu_hfi, gmu_irq, gmu_fence,
		    gmuclk_extra);
		gpu_probe_pmsg(reply);
		return 3;
	}

	/* ---- Stage 4: GPU RBBM_STATUS --------------------------------------------------------- */
	gpu_probe_pmsg("[PONG_GPU] P4 rbbm_status\n");
	if (!g_gpu_rbbm_page) {
		g_gpu_rbbm_page = ml_io_map(GPU_RBBM_PAGE_PHYS, GPU_RBBM_PAGE_SIZE);
	}
	if (!g_gpu_rbbm_page) {
		snprintf(reply, reply_cap,
		    "gpuprobe: stage=3(smmu_gr0) stop=rbbm_map_failed "
		    "gpucc[cx_gdscr=0x%08x gx_gdscr=0x%08x ahb=0x%08x] smmu[scr0=0x%08x id0=0x%08x]\n",
		    cx_gdscr, gx_gdscr, cc_ahb, smmu_scr0, smmu_idr0);
		gpu_probe_pmsg(reply);
		return -4;
	}

	const uint32_t rbbm_hw_ver = gpu_probe_rd32(g_gpu_rbbm_page, GPU_RBBM_HW_VERSION_OFF);
	const uint32_t rbbm_int0   = gpu_probe_rd32(g_gpu_rbbm_page, GPU_RBBM_INT_0_STATUS_OFF);
	const uint32_t rbbm_status = gpu_probe_rd32(g_gpu_rbbm_page, GPU_RBBM_STATUS_OFF);

	snprintf(reply, reply_cap,
	    "gpuprobe: stage=4(rbbm_status) stop=none "
	    "cx[0x%08x>0x%08x hw=0x%08x>0x%08x ahb=0x%08x>0x%08x smmu=0x%08x>0x%08x] "
	    "gcc[cfg_ahb=0x%08x memnoc=0x%08x] "
	    "gpucc[cx_gdscr=0x%08x gx_gdscr=0x%08x ahb=0x%08x smmu=0x%08x gmu=0x%08x] "
	    "smmu[scr0=0x%08x id0=0x%08x gfsr=0x%08x valid=%u] "
	    "gmu[read=%u fw=0x%08x gx=0x%08x hfi=0x%08x] "
	    "rbbm[status=0x%08x hw_ver=0x%08x int0=0x%08x]%s\n",
	    cx_before, cx_gdscr, cx_hw_before, cx_hwctrl, ahb_before, cc_ahb, smmu_before, cc_smmu,
	    gcc_cfg_ahb, gcc_memnoc,
	    cx_gdscr, gx_gdscr, cc_ahb, cc_smmu, cc_gmu,
	    smmu_scr0, smmu_idr0, smmu_sgfsr, valid_smr,
	    gmu_read ? 1u : 0u, gmu_fw, gmu_gx, gmu_hfi,
	    rbbm_status, rbbm_hw_ver, rbbm_int0,
	    gmuclk_extra);
	gpu_probe_pmsg(reply);
	return 4;
}
#endif /* PONG */
