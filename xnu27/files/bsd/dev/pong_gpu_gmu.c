/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * SM-T970 (SM8250, Adreno 650): the GMU cold start, `gpuprobe gmustart` (mode 11 of pong_gpu_probe.c).
 *
 * After mode 6's clocks (CX on, GMU clock 200 MHz, the five GMU branches) and mode 7's preconditions (the CM3 in reset,
 * the RSC sequencer idle, no stale HFI, no fault), this file gives the GMU what it needs and runs the precedent's cold
 * start unchanged (bsd/dev/adreno/, from rui12366B/UniXNU-gts7xlwifi c2aa790 kits/AdrenoFirmware and kits/pipa,
 * BSD-2-Clause-Patent):
 *   1. the GMU's own GPU SMMU context: context bank 1 / ASID 1 with 4 KiB page tables, routed from SMR 2 = stream 5 under
 *      the device tree's mask 0x400 (0x84000005: this SMMU took that pair and refused the precedent's two exact routes,
 *      `gpuprobe gsmmu` 11-13). Non-coherent table walks and Normal non-cacheable memory, as the precedent;
 *   2. the GMU's four memory regions (a6xx_gmu_init for the a650): the instruction cache region at IOVA 0x4000
 *      (to 0x160000, executable: the firmware's blocks and working RAM reach 0x15ffff), the dummy region (16 KiB) at
 *      0x60000000, the log (16 KiB) at 0x60004000 and the HFI queues (16 KiB) at 0x60008000, each region mapped at its
 *      own IOVA, in one wired kernel block whose pages are write-combining for the CPU;
 *   3. the HFI startup tables from the AOP command DB: the gfx/mx/cx ARC level tables and the MC0/SH0/ACV/CN0 BCM
 *      addresses (A650GmuBuildStartup);
 *   4. a650_gmu.bin from the USB `fwput` slots, then A650GmuColdStart: the RSC, the firmware into ITCM/DTCM and the
 *      icache region (read back), the boot registers, the CM3 release and its ready word, the HFI queues and the
 *      performance/bandwidth/start messages with their acknowledgements.
 * GX stays off. A failure puts the CM3 back in reset (A650Gmu.c). One attempt per boot.
 *
 * `gpuprobe gxon` (stage B, after a successful gmustart): GX power through the GMU, A650GmuPowerGx unchanged: the
 * GX_BW_PERF_VOTE HFI message at perf level 1 (305 MHz, RPMh level 64; DDR vote off) and the OOB_GPU_SET request, then
 * SPTPRAC_PWR_CLK_STATUS must clear GX_HM_GDSC_POWER_OFF and GX_HM_CLK_OFF (0xc0). CakeAL UniXNU-sm-t970 v133 took the
 * same three steps on this tablet and read 0xc0 -> 0. The OOB request stays set, so GX stays on. Once per boot.
 *
 * `gpuprobe cpinit` (stage C1, after gxon): the first GPU commands, as UniXNU-gts7xlwifi package/GpuProbe.cpp mode 9 did on
 * this tablet (2026-10-24; gpuContext, hwInit, cpStart) without NativeAdreno: the GPU's own SMMU context (bank 0 / ASID 2, the
 * DT iommus <0 0x401> as one SMR, stream 0 under mask 0x401, on slot 0), four kernel buffers at 32 MiB (outside the UCHE GMEM
 * window at 0), Linux v6.6 hw_init for the A650 (clock gating, CP protect, APRIV), a650_sqe.fw without its first dword, ring 0
 * with NO_UPDATE, CP_ME_INIT with its fence, then one CP_MEM_WRITE of 0xA6500C0D into the scratch page that the CPU reads back.
 * No zap shader (stage C2). Once per boot. Design: work/gpu_stage_c/DESIGN.md.
 *
 * `gpuprobe cpzap` (stage C2, after cpinit): the zap shader through TrustZone and the CP out of secure mode, as GpuProbe.cpp
 * mode 10 (zapLoad, leaveSecure; qcom_mdt_load + a6xx_zap_shader_init): a650_zap.elf (fwput; the vendor .mdt and .b02
 * reassembled on the host) parsed for its hash and loadable segments, init_image (PAS 13) with the ELF header and hash
 * segment as physically contiguous metadata, mem_setup for the relocatable image, the segment copied into the DT's
 * pil_gpu_region 0x9031a000 (+0x2000) through a device mapping that is gone before auth_and_reset, then
 * CP_SET_SECURE_MODE(0) through ring 0 and one more CP_MEM_WRITE. Needs pong_gpu_zap=1 (arm_vm_init.c keeps XNU out of the
 * region). Never PAS_SHUTDOWN: on this SoC a shutdown of a never-loaded image does not come back. Once per boot.
 */
#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/OSAtomic.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <IOKit/IOLib.h>
#include "adreno/A650Gmu.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void *IOMallocContiguous(vm_size_t size, vm_size_t alignment, IOPhysicalAddress *physicalAddress);
extern uint64_t kvtophys(vm_offset_t va);
extern boolean_t pmap_valid_page(ppnum_t pn);
extern void pmap_set_cache_attributes(ppnum_t pn, unsigned int cacheattr);
extern unsigned int pmap_cache_attributes(ppnum_t pn);
extern int pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len);
extern uint64_t mach_absolute_time(void);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);
extern vm_offset_t g_cmd_db_page;   /* pong_gpu_probe.c: mode 6 maps the AOP command DB (0x80860000, 0x20000) */

int pong_gpu_gmu_start(char *reply, size_t cap);
int pong_gpu_gmu_attempted(void);
int pong_gpu_gmu_gx(unsigned perf, char *reply, size_t cap);
int pong_gpu_gmu_perf(int perf, char *reply, size_t cap);   /* z162 */
int pong_gpu_cp_init(char *reply, size_t cap);
int pong_gpu_cp_zap(char *reply, size_t cap);
int pong_gpu_zap_auth(char *reply, size_t cap);
int pong_gpu_t970_ready(vm_offset_t *core, vm_offset_t *smmu);
int pong_gpu_a650_hw_init(void);

/* ---- the windows (device tree: qcom,gmu@3d6a000, gmu rscc 0x3de0000, gpu pdc 0xb290000, kgsl-smmu@3da0000) ---- */
#define GG_CORE_PHYS    0x03d6a000UL
#define GG_RSCC_PHYS    0x03de0000UL
#define GG_PDC_PHYS     0x0b290000UL
#define GG_SMMU_PHYS    0x03da0000UL
#define GG_SMMU_BYTES   0x10000UL
#define GG_CMDDB_BYTES  0x20000UL           /* mapped by pong_gpu_probe.c mode 6 */
#define GG_CMDDB_MAGIC  0x0c0330dbu
#define GG_CMDDB_DATA   0x90u

/* ---- the SMMU (ARM SMMUv2; the context bank sequence of pong_wifi_link.c `wifis3b bank`) ---- */
#define GG_IDR1         0x024
#define GG_IDR2         0x028
#define GG_SMR(n)       (0x800 + 4 * (n))
#define GG_S2CR(n)      (0xc00 + 4 * (n))
#define GG_CBAR(n)      (4 * (n))           /* in global space 1; CBA2R at +0x800 */
#define GG_CB_SCTLR     0x000
#define GG_CB_TCR2      0x010
#define GG_CB_TTBR0     0x020
#define GG_CB_TTBR1     0x028
#define GG_CB_TCR       0x030
#define GG_CB_CONTEXTIDR 0x034
#define GG_CB_MAIR0     0x038
#define GG_CB_FSR       0x058
#define GG_CB_FAR       0x060
#define GG_CB_FSYNR0    0x068
#define GG_CB_TLBIALL   0x618
#define GG_CB_TLBSYNC   0x7f0
#define GG_CB_TLBSTATUS 0x7f4
#define GG_BANK         1u
#define GG_ASID         1u
#define GG_SLOT         2u
#define GG_SMR_VAL      0x84000005u         /* valid, mask 0x400, stream 5 (covers 0x405) */
#define GG_S2CR_FREE    0x00020000u         /* type FAULT: a free slot */
#define GG_CBAR_VAL     0x1f300u            /* stage 1 translate, stage 2 bypass (as `wifis3b`) */
#define GG_TCR          0x00800020u         /* T0SZ 32, non-cacheable non-shareable walks, EPD1 */
#define GG_MAIR0        0x44u               /* attr 0: Normal non-cacheable */
#define GG_SCTLR        0x27u               /* CFRE AFE TRE M */
#define GG_LEAF         0x0060000000000c03ull   /* 4 KiB page, AF, nG, EL1-only RW (AP 00), XN; non-shareable, attr 0 */
#define GG_LEAF_X       0x0000000000000c03ull   /* the same, executable: the icache region. AP must stay 00: an EL0-writable
                                                 * page is implicitly privileged-execute-never (the GMU fetches as privileged;
                                                 * CakeAL GmuTables.h, rui ArmSmmu4K.c and Linux MSM_BO_MAP_PRIV agree). SCTLR.WXN = 0. */
#define GG_WIMG_WCOMB   0x6u

/* ---- the GMU's memory: one block, its IOVAs ---- */
#define GG_ICACHE_IOVA  0x00004000ull
#define GG_ICACHE_BYTES 0x15c000u           /* to 0x160000: a650_gmu.bin has a block at 0x157000 and declares working RAM
                                             * at 0x144000 (0x13000) and 0x157000 (0x9000), where the GMU runs code (CakeAL
                                             * UniXNU-sm-t970 v127: privileged fetches at 0x153e00/0x154600) */
#define GG_DUMMY_IOVA   0x60000000ull
#define GG_DUMMY_BYTES  0x4000u             /* 16 KiB: log and HFI start at 0x60004000 / 0x60008000 */
#define GG_LOG_IOVA     0x60004000ull
#define GG_LOG_BYTES    0x4000u
#define GG_HFI_IOVA     0x60008000ull
#define GG_HFI_BYTES    0x4000u
#define GG_BLOCK_BYTES  (GG_ICACHE_BYTES + GG_DUMMY_BYTES + GG_LOG_BYTES + GG_HFI_BYTES)
_Static_assert(GG_HFI_IOVA + GG_HFI_BYTES - GG_DUMMY_IOVA <= 0x200000u, "one L3 table covers 0x60000000..");
_Static_assert(GG_ICACHE_IOVA + GG_ICACHE_BYTES <= 0x200000u, "one L3 table covers 0..2 MiB");
#define GG_TABLE_BYTES  0x8000u             /* L1, L2 for 0..1 GiB, L2 for 1..2 GiB, L3 for 0..2 MiB, L3 for 0x60000000.. */

static struct {
	int attempted;
	volatile uint8_t *win[A650GmuWindows];
	vm_offset_t smmu, cmddb;
	uint8_t *block;
	uint64_t *table;
	IOPhysicalAddress table_pa;
	A650GmuDevice dev;
	A650GmuConfig cfg;
	AdrenoHfiStartupConfig startup;
	A650GmuStartupResult result;
	uint8_t aux[3][64];
	uint32_t aux_len[3], bcm[4];
	uint32_t s2_orig, rb_off, rb_got, gfsr0;
} gg;

/* `[PONG_GPU] G<tag> a b` to pmsg, then dsb: a hang or SError leaves the last step in pstore */
static void
gg_mark(char tag, uint32_t a, uint32_t b)
{
	char line[48];
	int n = snprintf(line, sizeof(line), "[PONG_GPU] G%c %x %x\n", tag, a, b);

	if (n > 0) {
		pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
		__asm__ volatile ("dsb sy" ::: "memory");
	}
}

static uint32_t gg_last_phase = 0xffffffffu, gg_last_stage = 0xffffffffu;
static int gc_t970_owner;   /* PongAdrenoCpT970.cpp took the GPU */
static int gg_gx_ok;

static void
gg_progress(unsigned w, size_t at)
{
	const uint32_t ph = gg.result.load.phase, stg = (uint32_t)gg.result.protocol.stage;

	if (ph != gg_last_phase || stg != gg_last_stage) {
		gg_last_phase = ph;
		gg_last_stage = stg;
		gg_mark('P', (ph << 16) | (stg & 0xffffu), ((uint32_t)w << 24) | (uint32_t)(at & 0xffffffu));
	}
}

static inline uint32_t
gg_rd(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static inline void
gg_wr(vm_offset_t base, uint32_t off, uint32_t v)
{
	gg_mark('S', off, v);
	*(volatile uint32_t *)(base + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* ---- A650Gmu.c's I/O and services ---- */
static int
gg_read32(void *cookie, unsigned w, size_t at, uint32_t *v)
{
	(void)cookie;
	if (w >= A650GmuWindows || !gg.win[w] || (at & 3) || at + 4 > gg.dev.io.bytes[w]) {
		return 1;
	}
	gg_progress(w, at);
	*v = *(volatile uint32_t *)(gg.win[w] + at);
	return 0;
}

static int
gg_write32(void *cookie, unsigned w, size_t at, uint32_t v)
{
	(void)cookie;
	if (w >= A650GmuWindows || !gg.win[w] || (at & 3) || at + 4 > gg.dev.io.bytes[w]) {
		return 1;
	}
	gg_progress(w, at);
	*(volatile uint32_t *)(gg.win[w] + at) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

static int
gg_barrier(void *cookie)
{
	(void)cookie;
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

static int
gg_now_us(void *cookie, uint64_t *us)
{
	uint64_t ns = 0;

	(void)cookie;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	*us = ns / 1000u;
	return 0;
}

static int
gg_wait_us(void *cookie, unsigned us)
{
	(void)cookie;
	IODelay(us);
	return 0;
}

/* ---- the AOP command DB: a resource's address and its aux data (32-bit reads only: device memory) ---- */
static int
gg_cmddb(const char *name, uint32_t *addr, uint8_t *aux, uint32_t aux_cap, uint32_t *aux_len)
{
	uint32_t key[2] = { 0, 0 };

	for (unsigned int i = 0; i < 8 && name[i] != '\0'; i++) {
		key[i / 4] |= (uint32_t)(uint8_t)name[i] << (8 * (i % 4));
	}
	if (gg_rd(gg.cmddb, 4) != GG_CMDDB_MAGIC) {
		return -1;
	}
	for (unsigned int s = 0; s < 8; s++) {
		const uint32_t h0 = gg_rd(gg.cmddb, 8u + s * 16u), h1 = gg_rd(gg.cmddb, 8u + s * 16u + 4u);
		const uint32_t heads = h0 >> 16, data = h1 & 0xffffu, count = h1 >> 16;

		if (!(h0 & 0xffffu)) {
			break;
		}
		if ((heads & 3u) || heads > GG_CMDDB_BYTES - GG_CMDDB_DATA || count > (GG_CMDDB_BYTES - GG_CMDDB_DATA - heads) / 24u) {
			return -1;
		}
		for (uint32_t e = 0; e < count; e++) {
			const uint32_t ent = GG_CMDDB_DATA + heads + e * 24u;

			if (gg_rd(gg.cmddb, ent) != key[0] || gg_rd(gg.cmddb, ent + 4u) != key[1]) {
				continue;
			}
			const uint32_t lo = gg_rd(gg.cmddb, ent + 20u), len = lo & 0xffffu, off = lo >> 16;
			const uint32_t at = GG_CMDDB_DATA + data + off;

			*addr = gg_rd(gg.cmddb, ent + 16u);
			if (aux) {
				if (len > aux_cap || at + len > GG_CMDDB_BYTES) {
					return -1;
				}
				for (uint32_t i = 0; i < len; i++) {   /* the aux data is not word aligned in general */
					const uint32_t w = gg_rd(gg.cmddb, (at + i) & ~3u);

					aux[i] = (uint8_t)(w >> (8 * ((at + i) & 3u)));
				}
				*aux_len = len;
			}
			return 0;
		}
	}
	return 1;
}

/* ---- the memory block and the tables ---- */
static int
gg_memory(void)
{
	uint64_t *t;
	static uint64_t pa_of[GG_BLOCK_BYTES / 4096];   /* static: a kernel stack is 16 KiB (CakeAL v126 overflowed one) */

	gg.block = kalloc_data(GG_BLOCK_BYTES + PAGE_SIZE, Z_WAITOK | Z_ZERO);
	if (!gg.block) {
		return -1;
	}
	gg.block = (uint8_t *)(((uintptr_t)gg.block + PAGE_SIZE - 1) & ~(uintptr_t)(PAGE_SIZE - 1));
	t = IOMallocContiguous(GG_TABLE_BYTES, 0x4000, &gg.table_pa);
	if (!t || !gg.table_pa || (gg.table_pa & 0xfffu) || gg.table_pa + GG_TABLE_BYTES > (1ull << 36)) {
		return -2;
	}
	gg.table = t;
	bzero(t, GG_TABLE_BYTES);
	for (uintptr_t p = (uintptr_t)gg.block; p < (uintptr_t)gg.block + GG_BLOCK_BYTES; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (uint32_t off = 0; off < GG_BLOCK_BYTES; off += (uint32_t)PAGE_SIZE) {
		const uint64_t pa = kvtophys((vm_offset_t)(gg.block + off));
		const ppnum_t pn = (ppnum_t)atop_64(pa);

		if (!pa || (pa & (PAGE_SIZE - 1)) || pa + PAGE_SIZE > (1ull << 36) || !pmap_valid_page(pn)) {
			return -3;
		}
		for (uint32_t sub = 0; sub < (uint32_t)PAGE_SIZE && off + sub < GG_BLOCK_BYTES; sub += 4096) {
			pa_of[(off + sub) / 4096] = pa + sub;
		}
		pmap_set_cache_attributes(pn, GG_WIMG_WCOMB);
		if ((pmap_cache_attributes(pn) & 0xffu) != GG_WIMG_WCOMB) {
			return -4;
		}
	}
	/* L1 at 0, L2 (0..1 GiB) at 0x1000, L2 (1..2 GiB) at 0x2000, L3 (0..2 MiB) at 0x3000, L3 (0x60000000..) at 0x4000 */
	t[0] = (gg.table_pa + 0x1000) | 3;
	t[1] = (gg.table_pa + 0x2000) | 3;
	t[512 + 0] = (gg.table_pa + 0x3000) | 3;
	t[1024 + ((GG_DUMMY_IOVA >> 21) & 511u)] = (gg.table_pa + 0x4000) | 3;
	for (uint32_t i = 0; i < GG_ICACHE_BYTES / 4096; i++) {
		t[1536 + ((GG_ICACHE_IOVA >> 12) & 511u) + i] = (pa_of[i] & 0x0000fffffffff000ull) | GG_LEAF_X;
	}
	{
		/* each region at its own IOVA (review 11-15: a run-on mapping put log and HFI 12 KiB below their IOVAs) */
		static const struct { uint32_t off, bytes; uint64_t iova; } rg[3] = {
			{ GG_ICACHE_BYTES, GG_DUMMY_BYTES, GG_DUMMY_IOVA },
			{ GG_ICACHE_BYTES + GG_DUMMY_BYTES, GG_LOG_BYTES, GG_LOG_IOVA },
			{ GG_ICACHE_BYTES + GG_DUMMY_BYTES + GG_LOG_BYTES, GG_HFI_BYTES, GG_HFI_IOVA },
		};

		for (unsigned int r = 0; r < 3; r++) {
			for (uint32_t i = 0; i < rg[r].bytes / 4096; i++) {
				t[2048 + ((rg[r].iova >> 12) & 511u) + i] = (pa_of[rg[r].off / 4096 + i] & 0x0000fffffffff000ull) | GG_LEAF;
			}
		}
	}
	for (uintptr_t p = (uintptr_t)t; p < (uintptr_t)t + GG_TABLE_BYTES; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

/* Context bank GG_BANK and SMR/S2CR slot GG_SLOT. Only programmed when the slot is free and the bank's translation is off. */
static int
gg_smmu(uint32_t *why)
{
	const uint32_t idr1 = gg_rd(gg.smmu, GG_IDR1), idr2 = gg_rd(gg.smmu, GG_IDR2);
	const uint32_t page = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
	const uint32_t cbs = page << (((idr1 >> 28) & 7u) + 1u);
	vm_offset_t cb;
	uint32_t tcr2, s2_orig;

	*why = 0;
	if (cbs + (GG_BANK + 1u) * page > GG_SMMU_BYTES) {
		*why = 1;
		return -1;
	}
	cb = gg.smmu + cbs + GG_BANK * page;
	if (gg_rd(gg.smmu, GG_SMR(GG_SLOT)) & (1u << 31)) {
		*why = 2;
		return -1;
	}
	s2_orig = gg_rd(gg.smmu, GG_S2CR(GG_SLOT));
	gg.s2_orig = s2_orig;
	if (gg_rd(cb, GG_CB_SCTLR) & 1u) {
		*why = 3;
		return -1;
	}
	/* each write read back, as `wifis3b bank` on the apps SMMU (pong_wifi_link.c); the bank is still off (SCTLR 0) */
	{
		struct { vm_offset_t base; uint32_t off, val; } w[10];
		unsigned int n = 0;

		tcr2 = (gg_rd(cb, GG_CB_TCR2) & ~0x38017u) | 0x38010u | (idr2 & 0xfu);
		w[n++] = (__typeof__(w[0])){ gg.smmu, page + 0x800 + GG_CBAR(GG_BANK), 1u };   /* CBA2R: VA64 */
		w[n++] = (__typeof__(w[0])){ gg.smmu, page + GG_CBAR(GG_BANK), GG_CBAR_VAL };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_TCR2, tcr2 };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_TTBR0, (uint32_t)gg.table_pa };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_TTBR0 + 4, (uint32_t)(gg.table_pa >> 32) | (GG_ASID << 16) };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_TTBR1, 0 };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_TTBR1 + 4, 0 };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_TCR, GG_TCR };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_CONTEXTIDR, GG_ASID };
		w[n++] = (__typeof__(w[0])){ cb, GG_CB_MAIR0, GG_MAIR0 };
		for (unsigned int i = 0; i < n; i++) {
			gg_wr(w[i].base, w[i].off, w[i].val);
			if (gg_rd(w[i].base, w[i].off) != w[i].val) {
				gg.rb_off = w[i].off;
				gg.rb_got = gg_rd(w[i].base, w[i].off);
				*why = 10u + i;
				return -1;
			}
		}
	}
	gg_wr(cb, GG_CB_FSR, ~0u);
	gg_wr(cb, GG_CB_TLBIALL, 0);
	gg_wr(cb, GG_CB_TLBSYNC, 0);
	for (unsigned int i = 0; i < 1000 && (gg_rd(cb, GG_CB_TLBSTATUS) & 1u); i++) {
		IODelay(1);
	}
	if (gg_rd(cb, GG_CB_TLBSTATUS) & 1u) {
		*why = 7;                                  /* SCTLR still 0: the bank is off */
		return -1;
	}
	gg_wr(cb, GG_CB_SCTLR, GG_SCTLR);
	if (gg_rd(cb, GG_CB_SCTLR) != GG_SCTLR) {
		gg_wr(cb, GG_CB_SCTLR, 0);
		*why = 4;
		return -1;
	}
	/* S2CR first (harmless while the SMR is invalid) and read back: a dropped write would leave the slot in bypass
	 * and a valid SMR would then let the GMU write physical memory directly */
	gg_wr(gg.smmu, GG_S2CR(GG_SLOT), GG_BANK);                 /* type translate, bank 1 */
	if ((gg_rd(gg.smmu, GG_S2CR(GG_SLOT)) & 0x0c0300ffu) != GG_BANK) {
		gg.rb_got = gg_rd(gg.smmu, GG_S2CR(GG_SLOT));
		gg_wr(gg.smmu, GG_S2CR(GG_SLOT), s2_orig);
		gg_wr(cb, GG_CB_SCTLR, 0);
		*why = 8;
		return -1;
	}
	gg_wr(gg.smmu, GG_SMR(GG_SLOT), GG_SMR_VAL);
	if (gg_rd(gg.smmu, GG_SMR(GG_SLOT)) != GG_SMR_VAL) {
		gg_wr(gg.smmu, GG_SMR(GG_SLOT), 0);
		gg_wr(gg.smmu, GG_S2CR(GG_SLOT), s2_orig);
		gg_wr(cb, GG_CB_SCTLR, 0);
		*why = 5;
		return -1;
	}
	if (gg_rd(cb, GG_CB_FSR) & 0xc000003eu) {        /* a fault already, before the GMU runs */
		gg.rb_got = gg_rd(cb, GG_CB_FSR);
		gg_wr(gg.smmu, GG_SMR(GG_SLOT), 0);
		gg_wr(gg.smmu, GG_S2CR(GG_SLOT), s2_orig);
		gg_wr(cb, GG_CB_SCTLR, 0);
		*why = 9;
		return -1;
	}
	return 0;
}

static vm_offset_t
gg_cb(void)
{
	const uint32_t idr1 = gg_rd(gg.smmu, GG_IDR1);
	const uint32_t page = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;

	return gg.smmu + (page << (((idr1 >> 28) & 7u) + 1u)) + GG_BANK * page;
}

int
pong_gpu_gmu_attempted(void)
{
	return gg.attempted != 0;
}

int
pong_gpu_gmu_start(char *reply, size_t cap)
{
	const uint8_t *fw = NULL;
	uint32_t fw_len = 0, why = 0;
	int rc;
	A650GmuStatus st;
	A650GmuStartupLimits limits = { 100, 100, 200000, 2000000 };
	static const char *const arc[3] = { "gfx.lvl", "mx.lvl", "cx.lvl" };
	static const char *const bcm[4] = { "MC0", "SH0", "ACV", "CN0" };

	if (gg.attempted) {
		snprintf(reply, cap, " gmustart[stop=once_per_boot status=%d phase=%u]", gg.attempted, gg.result.load.phase);
		return -1;
	}
	if (pong_fw_lookup("a650_gmu.bin", &fw, &fw_len) != 0 || !fw || fw_len < 16) {
		snprintf(reply, cap, " gmustart[stop=firmware_missing]");
		return -1;
	}
	gg.cmddb = g_cmd_db_page;
	if (!gg.cmddb) {
		snprintf(reply, cap, " gmustart[stop=cmddb_unmapped]");
		return -1;
	}
	if (!gg.smmu) {   /* once: a retry after a stop below must not map again. ml_io_map panics when the I/O map is
	                  * full (half26), so run gmustart early in a fresh boot, before Wi-Fi's large mappings */
		gg_mark('M', 0, 0);
		gg.win[A650GmuCore] = (volatile uint8_t *)ml_io_map(GG_CORE_PHYS, A650_GMU_CORE_BYTES);
		gg.win[A650GmuRscc] = (volatile uint8_t *)ml_io_map(GG_RSCC_PHYS, A650_GMU_RSCC_BYTES);
		gg.win[A650GmuPdc] = (volatile uint8_t *)ml_io_map(GG_PDC_PHYS, A650_GMU_PDC_BYTES);
		gg.smmu = ml_io_map(GG_SMMU_PHYS, GG_SMMU_BYTES);
	}
	for (unsigned int i = 0; i < 3; i++) {
		uint32_t addr = 0;

		if (gg_cmddb(arc[i], &addr, gg.aux[i], sizeof(gg.aux[i]), &gg.aux_len[i]) != 0 || !gg.aux_len[i]) {
			snprintf(reply, cap, " gmustart[stop=cmddb_%s]", arc[i]);
			return -1;
		}
	}
	for (unsigned int i = 0; i < 4; i++) {
		if (gg_cmddb(bcm[i], &gg.bcm[i], NULL, 0, NULL) != 0 || !gg.bcm[i]) {
			snprintf(reply, cap, " gmustart[stop=cmddb_%s]", bcm[i]);
			return -1;
		}
	}
	{   /* z162: pong_gpu_ddr=1 votes the top DDR level with the GPU's (A650Gmu.c); the tables are built once, here */
		unsigned ddr = 0;

		if (PE_parse_boot_argn("pong_gpu_ddr", &ddr, sizeof(ddr)) && ddr) {
			A650GmuDdrVote = 1;
		}
	}
	if (A650GmuBuildStartup(gg.aux[0], gg.aux_len[0], gg.aux[1], gg.aux_len[1], gg.aux[2], gg.aux_len[2],
	    gg.bcm[0], gg.bcm[1], gg.bcm[2], gg.bcm[3], &gg.startup) != AdrenoHfiStartupSuccess) {
		snprintf(reply, cap, " gmustart[stop=hfi_tables aux=%u/%u/%u]", gg.aux_len[0], gg.aux_len[1], gg.aux_len[2]);
		return -1;
	}
	gg.attempted = -1;   /* from here on the hardware or the kernel's memory changes: one attempt per boot */
	gg_mark('A', 0, 0);
	rc = gg_memory();
	if (rc) {
		snprintf(reply, cap, " gmustart[stop=memory rc=%d]", rc);
		return -1;
	}
	if (gg_smmu(&why)) {
		snprintf(reply, cap, " gmustart[stop=smmu why=%u smr2=%#x s2cr=%#x s2was=%#x rb=%#x:%#x sgfsr=%#x sgfsynr0=%#x]", why,
		    gg_rd(gg.smmu, GG_SMR(GG_SLOT)), gg_rd(gg.smmu, GG_S2CR(GG_SLOT)), gg.s2_orig, gg.rb_off, gg.rb_got,
		    gg_rd(gg.smmu, 0x48), gg_rd(gg.smmu, 0x50));
		return -1;
	}
	gg.gfsr0 = gg_rd(gg.smmu, 0x48);   /* sGFSR before the GMU runs (read only: clearing it would erase other devices' records) */
	gg.dev.io = (A650GmuIo){ NULL, { A650_GMU_CORE_BYTES, A650_GMU_RSCC_BYTES, A650_GMU_PDC_BYTES },
		                 gg_read32, gg_write32, gg_barrier };
	gg.dev.services = (A650GmuServices){ NULL, gg_now_us, gg_wait_us };
	gg.cfg.chip_id = A650_GMU_CHIP_ID;
	gg.cfg.firmware = fw;
	gg.cfg.firmware_bytes = fw_len;
	gg.cfg.icache = (A650GmuMemory){ (volatile uint32_t *)(void *)gg.block, GG_ICACHE_BYTES, GG_ICACHE_IOVA };
	gg.cfg.dummy = (A650GmuMemory){ (volatile uint32_t *)(void *)(gg.block + GG_ICACHE_BYTES), GG_DUMMY_BYTES, GG_DUMMY_IOVA };
	gg.cfg.log = (A650GmuMemory){ (volatile uint32_t *)(void *)(gg.block + GG_ICACHE_BYTES + GG_DUMMY_BYTES), GG_LOG_BYTES,
		                      GG_LOG_IOVA };
	gg.cfg.hfi = (A650GmuMemory){ (volatile uint32_t *)(void *)(gg.block + GG_ICACHE_BYTES + GG_DUMMY_BYTES + GG_LOG_BYTES),
		                      GG_HFI_BYTES, GG_HFI_IOVA };
	gg.cfg.poll_budget = 100;
	gg_last_phase = gg_last_stage = 0xffffffffu;
	gg_mark('C', 0, 0);
	st = A650GmuColdStart(&gg.dev, &gg.cfg, &gg.startup, &limits, &gg.result);
	gg_mark('D', (uint32_t)st, gg.result.load.phase);
	gg.attempted = (int)st + 1;
	{
		const vm_offset_t cb = gg_cb();
		const A650GmuResult *l = &gg.result.load;
		const AdrenoHfiStartupResult *p = &gg.result.protocol;

		snprintf(reply, cap,
		    " gmustart[status=%d phase=%u blocks=%u fwver=%#x init=%#x hfi=%#x rscstop=%u ack=%#x ao=%#x cm3=%#x"
		    " proto=%d stage=%d fwerr=%#x acks=%#x cmds=%u health=%d cb_fsr=%#x far=%#x:%#x fsynr=%#x bcm=%#x/%#x/%#x/%#x"
		    " s2cr=%#x gfsr=%#x>%#x gfsynr0=%#x]",
		    (int)st, l->phase, l->blocks, l->firmware_version, l->firmware_init_result, l->hfi_status, l->rsc_stop_status,
		    l->rscc_ack, l->ao_fault_status, l->cm3_fault_status, (int)gg.result.protocol_status, (int)p->stage,
		    p->firmware_error, p->acknowledged_stages, p->published_commands, (int)gg.result.health_status,
		    gg_rd(cb, GG_CB_FSR), gg_rd(cb, GG_CB_FAR + 4), gg_rd(cb, GG_CB_FAR), gg_rd(cb, GG_CB_FSYNR0),
		    gg.bcm[0], gg.bcm[1], gg.bcm[2], gg.bcm[3],
		    gg_rd(gg.smmu, GG_S2CR(GG_SLOT)), gg.gfsr0, gg_rd(gg.smmu, 0x48), gg_rd(gg.smmu, 0x50));
	}
	return st == A650GmuSuccess ? 0 : -1;
}

int
pong_gpu_gmu_gx(unsigned perf, char *reply, size_t cap)
{
	static int tries;
	A650GmuGxResult r;
	A650GmuStatus st;

	if (gg.attempted != 1) {   /* 1 = A650GmuSuccess + 1: a complete cold start this boot */
		snprintf(reply, cap, "gxon: stop=no_gmu attempted=%d (run `gpuprobe gmustart` first)\n", gg.attempted);
		return -1;
	}
	if (tries++) {
		uint32_t gx = 0;

		(void)gg_read32(NULL, A650GmuCore, 0x50d0u * 4u, &gx);
		snprintf(reply, cap, "gxon: stop=once_per_boot gx=%#x\n", gx);
		return -1;
	}
	gg_mark('X', perf, 0);
	st = A650GmuPowerGx(&gg.dev, perf, &r);
	gg_gx_ok = st == A650GmuSuccess && r.gx_on;
	gg_mark('Y', (uint32_t)st, r.gx_after);
	{
		const vm_offset_t cb = gg_cb();

		snprintf(reply, cap,
		    "gxon: status=%d perf=%u vote=%u err=%#x polls=%u info=%#x gx=%#x>%#x on=%u cb_fsr=%#x far=%#x:%#x fsynr=%#x"
		    " gfsr=%#x gfsynr0=%#x\n",
		    (int)st, perf, r.vote_status, r.vote_error, r.oob_polls, r.oob_info, r.gx_before, r.gx_after, r.gx_on,
		    gg_rd(cb, GG_CB_FSR), gg_rd(cb, GG_CB_FAR + 4), gg_rd(cb, GG_CB_FAR), gg_rd(cb, GG_CB_FSYNR0),
		    gg_rd(gg.smmu, 0x48), gg_rd(gg.smmu, 0x50));
	}
	if (gg_gx_ok) {   /* z162: the level the boot asks for, through the governor below */
		unsigned want = 0;
		char perf_reply[200];

		if (PE_parse_boot_argn("pong_gpu_perf", &want, sizeof(want)) && want > 1 && want <= 7) {
			(void)pong_gpu_gmu_perf((int)want, perf_reply, sizeof(perf_reply));
		}
	}
	return st == A650GmuSuccess ? 0 : -1;
}

/*
 * z162: the GPU level. GX comes up at level 1 (305 MHz), as before. Boot-arg pong_gpu_perf=N (2..7: 400, 441.6, 490, 525, 587,
 * 670 MHz) or USB `gpuprobe perf N` sets a target; a thread then climbs one level per 500 ms toward it and, like the CPU governor,
 * steps one level down per 500 ms while the hottest TSENS bank-0 sensor (CPU cores, cpuss, gpuss-0) is above pong_thermal_c
 * (default 85 C), holding within 5 C of it. The thread alone sends the votes (A650GmuVotePerf). pong_gpu_ddr=1 (before gmustart)
 * gives the bandwidth table its top DDR level, voted with every level. No DCVS: the level holds while the GPU idles.
 */
extern int pong_tsens_hot_dc(void);
static volatile uint32_t gp_target = 1, gp_started;
static uint32_t gp_level = 1, gp_votes, gp_throttles, gp_err, gp_fwerr, gp_limit = 85;
static volatile int gp_hot = -32768;

static void
gp_thread(__unused void *arg, __unused wait_result_t wr)
{
	for (;;) {
		const int hot = pong_tsens_hot_dc();
		uint32_t want = gp_level < gp_target ? gp_level + 1 : gp_target;

		gp_hot = hot;
		if (hot > (int)gp_limit * 10) {
			want = gp_level > 1 ? gp_level - 1 : 1;
			gp_throttles += want < gp_level;
		} else if (hot >= ((int)gp_limit - 5) * 10 && want > gp_level) {
			want = gp_level;
		}
		if (want != gp_level) {
			uint32_t fw = 0;
			const A650GmuStatus st = A650GmuVotePerf(&gg.dev, want, &fw);

			if (st == A650GmuSuccess) {
				gp_level = want;
				gp_votes++;
			} else {
				gp_err = (uint32_t)st;
				gp_fwerr = fw;
				if (st == A650GmuPoisoned || st == A650GmuTimeout) {
					return;   /* the HFI session is gone: the level stays where it is */
				}
			}
		}
		delay_for_interval(500, 1000000u);
	}
}

/* perf 1..7 sets the target (starting the thread once GX is on); any other value only reports */
int
pong_gpu_gmu_perf(int perf, char *reply, size_t cap)
{
	static const uint16_t mhz[8] = {0, 305, 400, 441, 490, 525, 587, 670};

	if (perf >= 1 && perf <= 7) {
		if (!gg_gx_ok) {
			snprintf(reply, cap, "gpuperf: stop=gx_off\n");
			return -1;
		}
		gp_target = (uint32_t)perf;
		if (OSCompareAndSwap(0, 1, &gp_started)) {
			thread_t th = THREAD_NULL;

			(void)PE_parse_boot_argn("pong_thermal_c", &gp_limit, sizeof(gp_limit));
			if (kernel_thread_start(gp_thread, NULL, &th) == KERN_SUCCESS) {
				thread_deallocate(th);
			}
		}
	}
	snprintf(reply, cap, "gpuperf: level=%u (%u MHz) target=%u ddr=%u hot=%d.%dC limit=%uC votes=%u throttles=%u err=%u fw=%#x thread=%u\n",
	    gp_level, mhz[gp_level & 7], gp_target, A650GmuDdrVote, gp_hot / 10, (gp_hot < 0 ? -gp_hot : gp_hot) % 10, gp_limit, gp_votes,
	    gp_throttles, gp_err, gp_fwerr, gp_started);
	return 0;
}

/* ---- stage C1: the GPU's context, hw_init, SQE, ring 0, CP_ME_INIT, one CP_MEM_WRITE ---- */
#define GC_CORE_PHYS    0x03d00000UL         /* qcom,kgsl-3d0 */
#define GC_CORE_BYTES   0x40000UL            /* dword registers up to 0xffff (SECVID 0xf810) */
#define GC_IOVA         0x02000000ull        /* 32 MiB: past the UCHE GMEM window at 0 (GpuProbe.cpp:774-778) */
#define GC_SQE_OFF      0x0000u              /* 32 KiB */
#define GC_RING_OFF     0x8000u              /* 32 KiB, 32 KiB aligned IOVA */
#define GC_MEMP_OFF     0x10000u             /* rptr shadow +0, fence +4 */
#define GC_SCR_OFF      0x11000u             /* the marker page */
#define GC_BYTES        0x14000u             /* a 16 KiB multiple */
#define GC_RING_BYTES   0x8000u
#define GC_LEAF_RW      0x0060000000000e43ull   /* page, nG, AF, outer shareable, AP EL0+EL1 RW, XN (ArmSmmu4K.c encoding) */
#define GC_LEAF_RX      0x0000000000000ec3ull   /* the SQE: read only for both, executable (no implicit PXN: not EL0-writable) */
#define GC_BANK         0u
#define GC_ASID         2u
#define GC_SLOT         0u
#define GC_SMR_VAL      0x84010000u          /* valid, mask 0x401, stream 0: streams 0, 1, 0x400, 0x401 */
#define GC_TCR          0x80802020u          /* TG1 4K, EPD1, SH0 outer, non-cacheable walks, T0SZ 32 (ArmSmmu4KContext.c) */
#define GC_MAIR0        0xff44u
#define GC_SCTLR        0x127u               /* HUPCF CFRE AFE TRE M; CFCFG (bit 7) 0 = terminate, no stall
                                             * (ArmSmmu4KContext.c 0x1067 | continue_after_fault << 8, less CFIE) */
#define GC_MARK         0xa6500c0du

static struct {
	vm_offset_t core;
	uint8_t *buf;
	uint64_t *table;
	IOPhysicalAddress table_pa;
	uint32_t rb_off, rb_got, s2_orig, actlr, sqe_bad, step, routes, wptr;
	int mem_ok;
} gc;

static inline void
gc_w(uint32_t reg, uint32_t v)
{
	*(volatile uint32_t *)(gc.core + reg * 4u) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline uint32_t
gc_r(uint32_t reg)
{
	return *(volatile uint32_t *)(gc.core + reg * 4u);
}

static inline void
gc_w64(uint32_t reg, uint64_t v)
{
	gc_w(reg, (uint32_t)v);
	gc_w(reg + 1u, (uint32_t)(v >> 32));
}

static vm_offset_t
gc_cb0(void)
{
	const uint32_t idr1 = gg_rd(gg.smmu, GG_IDR1);
	const uint32_t page = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;

	return gg.smmu + (page << (((idr1 >> 28) & 7u) + 1u)) + GC_BANK * page;
}

/* the PM4 parity bit (Linux PM4_PARITY): the field plus the bit has an odd number of ones */
static inline uint32_t
gc_odd(uint32_t v)
{
	return (__builtin_popcount(v) & 1) ? 0u : 1u;
}

static inline uint32_t
gc_pkt7(uint32_t op, uint32_t count)
{
	return 0x70000000u | count | (gc_odd(count) << 15) | (op << 16) | (gc_odd(op) << 23);
}

static inline uint32_t
gc_pkt4(uint32_t reg, uint32_t count)
{
	return 0x40000000u | count | (gc_odd(count) << 7) | (reg << 8) | (gc_odd(reg) << 27);
}

static int
gc_memory(void)
{
	static uint64_t pa_of[GC_BYTES / 4096];
	uint64_t *t;
	uint8_t *raw = kalloc_data(GC_BYTES + PAGE_SIZE, Z_WAITOK | Z_ZERO);

	if (!raw) {
		return -1;
	}
	gc.buf = (uint8_t *)(((uintptr_t)raw + PAGE_SIZE - 1) & ~(uintptr_t)(PAGE_SIZE - 1));
	t = IOMallocContiguous(0x4000, 0x4000, &gc.table_pa);
	if (!t || !gc.table_pa || (gc.table_pa & 0xfffu) || gc.table_pa + 0x4000 > (1ull << 36)) {
		return -2;
	}
	gc.table = t;
	bzero(t, 0x4000);
	for (uintptr_t p = (uintptr_t)gc.buf; p < (uintptr_t)gc.buf + GC_BYTES; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (uint32_t off = 0; off < GC_BYTES; off += (uint32_t)PAGE_SIZE) {
		const uint64_t pa = kvtophys((vm_offset_t)(gc.buf + off));
		const ppnum_t pn = (ppnum_t)atop_64(pa);

		if (!pa || (pa & (PAGE_SIZE - 1)) || pa + PAGE_SIZE > (1ull << 36) || !pmap_valid_page(pn)) {
			return -3;
		}
		for (uint32_t sub = 0; sub < (uint32_t)PAGE_SIZE; sub += 4096) {
			pa_of[(off + sub) / 4096] = pa + sub;
		}
		pmap_set_cache_attributes(pn, GG_WIMG_WCOMB);
		if ((pmap_cache_attributes(pn) & 0xffu) != GG_WIMG_WCOMB) {
			return -4;
		}
	}
	/* L1 at 0, L2 (0..1 GiB) at 0x1000, L3 (32..34 MiB) at 0x2000 */
	t[0] = (gc.table_pa + 0x1000) | 3;
	t[512 + ((GC_IOVA >> 21) & 511u)] = (gc.table_pa + 0x2000) | 3;
	for (uint32_t i = 0; i < GC_BYTES / 4096; i++) {
		t[1024 + ((GC_IOVA >> 12) & 511u) + i] = (pa_of[i] & 0x0000fffffffff000ull) |
		    (i * 4096u < GC_RING_OFF ? GC_LEAF_RX : GC_LEAF_RW);
	}
	for (uintptr_t p = (uintptr_t)t; p < (uintptr_t)t + 0x4000; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

/* Bank 0 / ASID 2 for the GPU, every write read back while the bank is off (as gg_smmu), then the route on SMR slot 0 */
static int
gc_smmu(uint32_t *why)
{
	const uint32_t idr1 = gg_rd(gg.smmu, GG_IDR1), idr2 = gg_rd(gg.smmu, GG_IDR2);
	const uint32_t page = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
	const vm_offset_t cb = gg.smmu + (page << (((idr1 >> 28) & 7u) + 1u)) + GC_BANK * page;
	uint32_t tcr2;

	*why = 0;
	for (unsigned int i = 0; i < 6; i++) {   /* the route must not overlap a valid one */
		if (i != GG_SLOT && (gg_rd(gg.smmu, GG_SMR(i)) & (1u << 31))) {
			gc.rb_got = gg_rd(gg.smmu, GG_SMR(i));
			gc.rb_off = i;
			*why = 2;
			return -1;
		}
	}
	gc.s2_orig = gg_rd(gg.smmu, GG_S2CR(GC_SLOT));
	if ((gc.s2_orig & 0x30000u) != 0x20000u) {   /* not a FAULT slot: someone's; leave it */
		*why = 3;
		return -1;
	}
	gg_wr(cb, GG_CB_SCTLR, 0);
	if (gg_rd(cb, GG_CB_SCTLR) & 1u) {
		*why = 4;
		return -1;
	}
	/* a clean TCR2 as ArmSmmu4KContext.c (SEP 7, AS 16-bit, PASize = OAS): bank 0 resets to garbage (half63 read 0x4003c064
	 * there), so no read-modify-write */
	tcr2 = 0x38010u | ((idr2 >> 4) & 0xfu);
	{
		struct { vm_offset_t base; uint32_t off, val, ignore; } w[11] = {
			{ gg.smmu, page + 0x800 + GG_CBAR(GC_BANK), 1u, 0 },
			{ gg.smmu, page + GG_CBAR(GC_BANK), GG_CBAR_VAL, 0 },
			{ cb, GG_CB_TCR2, tcr2, 0x60u },            /* TBI0/1 may read 1 (ArmSmmu4KValidateContextReadback) */
			{ cb, GG_CB_TTBR0, (uint32_t)gc.table_pa, 0 },
			{ cb, GG_CB_TTBR0 + 4, (uint32_t)(gc.table_pa >> 32) | (GC_ASID << 16), 0 },
			{ cb, GG_CB_TTBR1, 0, 0 },
			{ cb, GG_CB_TTBR1 + 4, GC_ASID << 16, 0 },
			{ cb, GG_CB_TCR, GC_TCR, 0 },
			{ cb, GG_CB_CONTEXTIDR, GC_ASID, 0 },
			{ cb, GG_CB_MAIR0, GC_MAIR0, 0 },
			{ cb, GG_CB_MAIR0 + 4, 0, 0 },
		};

		for (unsigned int i = 0; i < 11; i++) {
			gg_wr(w[i].base, w[i].off, w[i].val);
			if ((gg_rd(w[i].base, w[i].off) & ~w[i].ignore) != (w[i].val & ~w[i].ignore)) {
				gc.rb_off = w[i].off;
				gc.rb_got = gg_rd(w[i].base, w[i].off);
				*why = 10u + i;
				return -1;
			}
		}
	}
	gc.actlr = gg_rd(cb, 0x4);
	gg_wr(cb, 0x4, gc.actlr & ~2u);           /* ACTLR without CPRE (arm_mmu500_reset; GpuProbe.cpp:680-688) */
	gg_wr(cb, GG_CB_FSR, ~0u);
	gg_wr(cb, GG_CB_TLBIALL, 0);
	gg_wr(cb, GG_CB_TLBSYNC, 0);
	for (unsigned int i = 0; i < 1000 && (gg_rd(cb, GG_CB_TLBSTATUS) & 1u); i++) {
		IODelay(1);
	}
	if (gg_rd(cb, GG_CB_TLBSTATUS) & 1u) {
		*why = 7;
		return -1;
	}
	gg_wr(cb, GG_CB_SCTLR, GC_SCTLR);
	if (gg_rd(cb, GG_CB_SCTLR) != GC_SCTLR) {
		gg_wr(cb, GG_CB_SCTLR, 0);
		*why = 5;
		return -1;
	}
	gg_wr(gg.smmu, GG_S2CR(GC_SLOT), GC_BANK);   /* translate through bank 0, before the SMR goes valid */
	if ((gg_rd(gg.smmu, GG_S2CR(GC_SLOT)) & 0x0c0300ffu) != GC_BANK) {
		gc.rb_off = GG_S2CR(GC_SLOT);
		gc.rb_got = gg_rd(gg.smmu, GG_S2CR(GC_SLOT));
		gg_wr(gg.smmu, GG_S2CR(GC_SLOT), gc.s2_orig);
		gg_wr(cb, GG_CB_SCTLR, 0);
		*why = 8;
		return -1;
	}
	gg_wr(gg.smmu, GG_SMR(GC_SLOT), GC_SMR_VAL);
	if (gg_rd(gg.smmu, GG_SMR(GC_SLOT)) == GC_SMR_VAL) {
		gc.routes = 1;
		return 0;
	}
	gc.rb_off = GG_SMR(GC_SLOT);
	gc.rb_got = gg_rd(gg.smmu, GG_SMR(GC_SLOT));
	gg_wr(gg.smmu, GG_SMR(GC_SLOT), 0);
	{
		static const uint32_t slot[4] = { 0, 1, 4, 5 }, sid[4] = { 0, 1, 0x400, 0x401 };
		uint32_t orig[4];
		unsigned int n;

		for (n = 0; n < 4; n++) {
			orig[n] = gg_rd(gg.smmu, GG_S2CR(slot[n]));
			if ((orig[n] & 0x30000u) != 0x20000u) {
				break;
			}
			gg_wr(gg.smmu, GG_S2CR(slot[n]), GC_BANK);
			if ((gg_rd(gg.smmu, GG_S2CR(slot[n])) & 0x0c0300ffu) != GC_BANK) {
				gg_wr(gg.smmu, GG_S2CR(slot[n]), orig[n]);
				break;
			}
			gg_wr(gg.smmu, GG_SMR(slot[n]), 0x80000000u | sid[n]);
			if (gg_rd(gg.smmu, GG_SMR(slot[n])) != (0x80000000u | sid[n])) {
				gg_wr(gg.smmu, GG_SMR(slot[n]), 0);
				gg_wr(gg.smmu, GG_S2CR(slot[n]), orig[n]);
				break;
			}
		}
		if (n == 4) {
			gc.routes = 4;
			return 0;
		}
		while (n--) {
			gg_wr(gg.smmu, GG_SMR(slot[n]), 0);
			gg_wr(gg.smmu, GG_S2CR(slot[n]), orig[n]);
		}
	}
	gg_wr(gg.smmu, GG_S2CR(GC_SLOT), gc.s2_orig);
	gg_wr(cb, GG_CB_SCTLR, 0);
	*why = 9;
	return -1;
}

/* Linux v6.6 a650_protect (GpuProbe.cpp:697-712): A6XX_PROTECT_RDONLY / _NORDWR; the last entry goes to CP_PROTECT(47) */
#define GC_RO(reg, len) ((((uint32_t)(len) & 0x3fffu) << 18) | ((uint32_t)(reg) & 0x3ffffu))
#define GC_NO(reg, len) ((1u << 31) | GC_RO(reg, len))
static const uint32_t gc_protect[39] = {
	GC_RO(0x00000, 0x04ff), GC_RO(0x00501, 0x0005), GC_RO(0x0050b, 0x02f4), GC_NO(0x0050e, 0), GC_NO(0x00510, 0),
	GC_NO(0x00534, 0), GC_NO(0x00800, 0x0082), GC_NO(0x008a0, 0x0008), GC_NO(0x008ab, 0x0024), GC_RO(0x008de, 0x00ae),
	GC_NO(0x00900, 0x004d), GC_NO(0x0098d, 0x0272), GC_NO(0x00e00, 0x0001), GC_NO(0x00e03, 0x000c), GC_NO(0x03c00, 0x00c3),
	GC_RO(0x03cc4, 0x1fff), GC_NO(0x08630, 0x01cf), GC_NO(0x08e00, 0), GC_NO(0x08e08, 0), GC_NO(0x08e50, 0x001f),
	GC_NO(0x08e80, 0x027f), GC_NO(0x09624, 0x01db), GC_NO(0x09e60, 0x0011), GC_NO(0x09e78, 0x0187), GC_NO(0x0a630, 0x01cf),
	GC_NO(0x0ae02, 0), GC_NO(0x0ae50, 0x032f), GC_NO(0x0b604, 0), GC_NO(0x0b608, 0x0007), GC_NO(0x0be02, 0x0001),
	GC_NO(0x0be20, 0x17df), GC_NO(0x0f000, 0x0bff), GC_RO(0x0fc00, 0x1fff), GC_NO(0x18400, 0x1fff), GC_NO(0x1a800, 0x1fff),
	GC_NO(0x1f400, 0x0443), GC_RO(0x1f844, 0x007b), GC_NO(0x1f887, 0x001b), GC_NO(0x1f8c0, 0),
};
/* Linux v6.6 a650_hwcg (GpuProbe.cpp:718-733) */
static const uint32_t gc_hwcg[49][2] = {
	{0x00b0, 0x02222222}, {0x00b4, 0x02222220}, {0x00b8, 0x00000080}, {0x00bc, 0x0000f3cf},
	{0x00c0, 0x02222222}, {0x00c4, 0x22222222}, {0x00c8, 0x22222222}, {0x00cc, 0x00022222},
	{0x00d0, 0x11111111}, {0x00d4, 0x11111111}, {0x00d8, 0x11111111}, {0x00dc, 0x00011111},
	{0x00e0, 0x77777777}, {0x00e4, 0x77777777}, {0x00e8, 0x77777777}, {0x00ec, 0x00077777},
	{0x00f0, 0x22222222}, {0x00f4, 0x01002222}, {0x00f8, 0x00002220}, {0x0100, 0x00040f00},
	{0x0104, 0x25222022}, {0x0105, 0x00005555}, {0x0106, 0x00000011}, {0x0107, 0x00445044},
	{0x0108, 0x04222222}, {0x0111, 0x00002222}, {0x0114, 0x00222222}, {0x0117, 0x00000002},
	{0x011b, 0x00002222}, {0x0109, 0x00004000}, {0x0112, 0x00002222}, {0x0115, 0x00000200},
	{0x011c, 0x00000000}, {0x010a, 0x00000000}, {0x0113, 0x00000000}, {0x0116, 0x04104004},
	{0x011d, 0x00000000}, {0x0120, 0x00000222}, {0x0121, 0x00000111}, {0x0122, 0x00000777},
	{0x010b, 0x22222222}, {0x0110, 0x00000004}, {0x010f, 0x00000002}, {0x0533, 0x00000182},
	{0x0044, 0x00000000}, {0x0042, 0x00000000}, {0x0118, 0x00000222}, {0x0119, 0x00000111},
	{0x011a, 0x00000555},
};

/* hw_init of Linux v6.6 a6xx_gpu.c for the A650, as GpuProbe.cpp hwInit (757-812); RBBM_INT_0_MASK stays 0 (no handler yet) */
static void
gc_hw_init(void)
{
	static const uint32_t addr_mode[12] = { 0x842, 0xc01, 0x8601, 0x8e05, 0x9e01, 0xbe05, 0xa601, 0x9601, 0xe00, 0xae01, 0xb601,
		                                0xf810 };
	uint32_t v = 0;

	gc_w(0x3c45, 0); (void)gc_r(0x3c45);                 /* GBIF_HALT */
	gc_w(0x0016, 0); (void)gc_r(0x0016);                 /* RBBM_GBIF_HALT */
	gc_w(0xf803, 0);                                     /* RBBM_SECVID_TSB_CNTL */
	gc_w64(0xf800, 0); gc_w(0xf802, 0);                  /* TSB_TRUSTED_BASE, _SIZE */
	for (unsigned int i = 0; i < 12; i++) {
		gc_w(addr_mode[i], 1);                       /* *_ADDR_MODE_CNTL: 64-bit */
	}
	/* a6xx_set_hwcg: SP clock off (GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL bit 0), the table, SP clock on, RBBM_CLOCK_CNTL */
	(void)gg_read32(NULL, A650GmuCore, 0x80u * 4u, &v);
	(void)gg_write32(NULL, A650GmuCore, 0x80u * 4u, v & ~1u);
	for (unsigned int i = 0; i < 49; i++) {
		gc_w(gc_hwcg[i][0], gc_hwcg[i][1]);
	}
	(void)gg_read32(NULL, A650GmuCore, 0x80u * 4u, &v);
	(void)gg_write32(NULL, A650GmuCore, 0x80u * 4u, v | 1u);
	gc_w(0x00ae, 0x8aa8aa82);                            /* RBBM_CLOCK_CNTL */
	for (uint32_t reg = 0x3c03; reg <= 0x3c06; reg++) {
		gc_w(reg, 0x00071620);                       /* GBIF_QSB_SIDE0..3 */
	}
	gc_w(0x0011, 0x3);                                   /* RBBM_GBIF_CLIENT_QOS_CNTL */
	gc_w(0x050b, 0xffffffffu);                           /* RBBM_PERFCTR_GPU_BUSY_MASKED */
	gc_w64(0x0e05, 0x0001ffffffffffc0ull);               /* UCHE_WRITE_RANGE_MAX */
	gc_w64(0x0e09, 0x0001fffffffff000ull);               /* UCHE_TRAP_BASE */
	gc_w64(0x0e07, 0x0001fffffffff000ull);               /* UCHE_WRITE_THRU_BASE */
	gc_w(0x0e18, 0x804); gc_w(0x0e17, 0x4);              /* UCHE_FILTER_CNTL, UCHE_CACHE_WAYS */
	gc_w(0x08c2, 0x02000140); gc_w(0x08c1, 0x8040362c);  /* CP_ROQ_THRESHOLDS_2/_1 */
	gc_w(0x08c3, 128);                                   /* CP_MEM_POOL_SIZE */
	gc_w(0x9e00, 0x00300200);                            /* PC_DBG_ECO_CNTL (A650) */
	gc_w(0x098d, 1);                                     /* CP_AHB_CNTL */
	gc_w(0x0500, 1);                                     /* RBBM_PERFCTR_CNTL */
	gc_w(0x08d0, 0);                                     /* CP_PERFCTR_CP_SEL(0) */
	gc_w(0x8e08, 0x816); gc_w(0xb604, 0x6); gc_w(0xae02, 0x26);   /* RB, TPL1, SP _NC_MODE_CNTL (hbb 16) */
	gc_w(0x0e01, 3u << 21);                              /* UCHE_MODE_CNTL */
	gc_w(0x001f, (1u << 30) | 0x1fffff);                 /* RBBM_INTERFACE_HANG_INT_CNTL */
	gc_w(0x0e19, 1);                                     /* UCHE_CLIENT_PF */
	gc_w(0xb608, 0); gc_w(0xb609, 0x3fe05ff4); gc_w(0xb60a, 0x3fa0ebee);
	gc_w(0xb60b, 0x3f5193ed); gc_w(0xb60c, 0x3f0243f0);  /* TPL1_BICUBIC_WEIGHTS_TABLE_0..4 */
	(void)gg_write32(NULL, A650GmuCore, 0x930eu * 4u, 0xff000000u);       /* GPU_GMU_AO_GPU_CX_BUSY_MASK */
	(void)gg_read32(NULL, A650GmuCore, 0x5041u * 4u, &v);
	(void)gg_write32(NULL, A650GmuCore, 0x5041u * 4u, (v & ~0xffu) | (1u << 5));
	(void)gg_write32(NULL, A650GmuCore, 0x5040u * 4u, 1);
	gc_w(0x084f, (1u << 0) | (1u << 1) | (1u << 3));     /* CP_PROTECT_CNTL */
	for (unsigned int i = 0; i + 1 < 39; i++) {
		gc_w(0x0850 + i, gc_protect[i]);
	}
	gc_w(0x0850 + 47, gc_protect[38]);                   /* CP_PROTECT(47) */
	gc_w(0x0844, (1u << 6) | (1u << 5) | (1u << 3) | (1u << 2) | (1u << 1));   /* CP_APRIV_CNTL (a650 hw_apriv) */
	gc_w(0x0038, 0);                                     /* RBBM_INT_0_MASK: polled here */
}

/* words at ring index `at`, then CP_SCRATCH(2) and a CACHE_FLUSH_TS fence to memptrs+4 (NativeAdrenoRing emitFence, A6xx form) */
static uint32_t
gc_submit(uint32_t at, const uint32_t *words, uint32_t n, uint32_t seqno)
{
	volatile uint32_t *ring = (volatile uint32_t *)(void *)(gc.buf + GC_RING_OFF);
	const uint64_t fence = GC_IOVA + GC_MEMP_OFF + 4;
	const uint32_t tail[7] = { gc_pkt4(0x0885, 1), seqno, gc_pkt7(0x46, 4), 0x04u | (1u << 31), (uint32_t)fence,
		                   (uint32_t)(fence >> 32), seqno };

	for (uint32_t i = 0; i < n; i++) {
		ring[at++] = words[i];
	}
	for (uint32_t i = 0; i < 7; i++) {
		ring[at++] = tail[i];
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	gg_mark('W', at, seqno);
	gc_w(0x0807, at);                                    /* CP_RB_WPTR */
	return at;
}

/* 200 ms for the fence; 0 when memptrs+4 reads seqno */
static int
gc_wait(uint32_t seqno, uint32_t *polls)
{
	volatile uint32_t *memp = (volatile uint32_t *)(void *)(gc.buf + GC_MEMP_OFF);

	for (*polls = 0; *polls < 2000; (*polls)++) {
		__asm__ volatile ("dsb sy" ::: "memory");
		if (memp[1] == seqno) {
			return 0;
		}
		IODelay(100);
	}
	return -1;
}

int
pong_gpu_cp_init(char *reply, size_t cap)
{
	static int tries;
	const uint8_t *fw = NULL;
	uint32_t fw_len = 0, why = 0, polls1 = 0, polls2 = 0, at = 0, mark = 0, sptp = 0;
	int rc = -1;
	const char *stop = "none";
	volatile uint32_t *memp, *scr;

	if (gc_t970_owner) {
		snprintf(reply, cap, "cpinit: stop=t970_backend (gpustart owns the GPU)\n");
		return -1;
	}
	if (gg_read32(NULL, A650GmuCore, 0x50d0u * 4u, &sptp) || gg.attempted != 1 || !gg_gx_ok || (sptp & 0xc0u)) {
		snprintf(reply, cap, "cpinit: stop=no_gx gmu=%d gx=%d sptprac=%#x (gmustart, then gxon)\n", gg.attempted, gg_gx_ok, sptp);
		return -1;
	}
	if (tries) {   /* set at CP_SQE_CNTL: a stop before it leaves the bank off and no route, so it may run again */
		snprintf(reply, cap, "cpinit: stop=once_per_boot step=%u\n", gc.step);
		return -1;
	}
	if (pong_fw_lookup("a650_sqe.fw", &fw, &fw_len) != 0 || !fw || fw_len < 8 || fw_len - 4 > GC_RING_OFF) {
		snprintf(reply, cap, "cpinit: stop=sqe_missing len=%u\n", fw_len);
		return -1;
	}
	gc.step = 1;
	gg_mark('c', 1, 0);
	if (!gc.core) {
		gc.core = ml_io_map(GC_CORE_PHYS, GC_CORE_BYTES);
	}
	if (!gc.core) {
		stop = "iomap";
		goto out;
	}
	if (!gc.mem_ok) {
		if (gc_memory()) {
			stop = "memory";
			goto out;
		}
		gc.mem_ok = 1;
	}
	gc.step = 2;
	gg_mark('c', 2, 0);
	if (gc_smmu(&why)) {
		stop = "smmu";
		goto out;
	}
	gc.step = 3;                                         /* the SQE without its first dword, read back */
	gg_mark('c', 3, fw_len);
	gc.sqe_bad = 0;
	for (uint32_t i = 0; i < fw_len - 4; i++) {
		gc.buf[GC_SQE_OFF + i] = fw[4 + i];
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	for (uint32_t i = 0; i < fw_len - 4 && !gc.sqe_bad; i++) {
		if (gc.buf[GC_SQE_OFF + i] != fw[4 + i]) {
			gc.sqe_bad = i + 1;
		}
	}
	if (gc.sqe_bad) {
		stop = "sqe_readback";
		goto out;
	}
	gc.step = 4;
	gg_mark('c', 4, 0);
	gc_hw_init();
	gc_w64(0x0830, GC_IOVA + GC_SQE_OFF);                /* CP_SQE_INSTR_BASE, before CP_SQE_CNTL */
	if (gc_r(0x0830) != (uint32_t)(GC_IOVA + GC_SQE_OFF) || gc_r(0x0831) != (uint32_t)((GC_IOVA + GC_SQE_OFF) >> 32) ||
	    gc_r(0x0844) != 0x6eu) {
		stop = "hwinit_readback";
		goto out;
	}
	gc.step = 5;                                         /* ring 0: BASE, CNTL (BUFSZ 12, BLKSZ 2, NO_UPDATE), RPTR_ADDR, WPTR, SCRATCH(2) */
	gg_mark('c', 5, 0);
	gc_w64(0x0800, GC_IOVA + GC_RING_OFF);
	gc_w(0x0802, 12u | (2u << 8) | (1u << 27));
	gc_w64(0x0804, GC_IOVA + GC_MEMP_OFF);
	gc_w(0x0807, 0);
	gc_w(0x0885, 0);
	if (gc_r(0x0802) != (12u | (2u << 8) | (1u << 27)) || gc_r(0x0806) != 0 ||
	    gc_r(0x0800) != (uint32_t)(GC_IOVA + GC_RING_OFF) || gc_r(0x0801) != (uint32_t)((GC_IOVA + GC_RING_OFF) >> 32) ||
	    gc_r(0x0804) != (uint32_t)(GC_IOVA + GC_MEMP_OFF) || gc_r(0x0805) != (uint32_t)((GC_IOVA + GC_MEMP_OFF) >> 32)) {
		stop = "ring_readback";
		goto out;
	}
	gc.step = 6;                                         /* start the microcode, then CP_ME_INIT (a6xx_cp_init) with fence 1 */
	gg_mark('c', 6, 0);
	tries = 1;
	gc_w(0x0808, 1);                                     /* CP_SQE_CNTL */
	IODelay(1000);
	if ((gg_rd(gc_cb0(), GG_CB_FSR) & 0xc00001feu) || gc_r(0x0821)) {
		stop = "sqe_start_fault";
		goto out;
	}
	{
		const uint32_t me_init[9] = { gc_pkt7(0x48, 8), 0x2f, 0x00000003, 0x20000000, 0, 0, 0, 0, 0 };

		at = gc_submit(0, me_init, 9, 1);
	}
	if (gc_wait(1, &polls1)) {
		stop = "me_init_fence";
		goto out;
	}
	gc.step = 7;                                         /* CP_MEM_WRITE of the marker into the scratch page, fence 2 */
	gg_mark('c', 7, 0);
	scr = (volatile uint32_t *)(void *)(gc.buf + GC_SCR_OFF);
	scr[0] = 0;
	__asm__ volatile ("dsb sy" ::: "memory");
	{
		const uint64_t dst = GC_IOVA + GC_SCR_OFF;
		const uint32_t w[4] = { gc_pkt7(0x3d, 3), (uint32_t)dst, (uint32_t)(dst >> 32), GC_MARK };

		at = gc_submit(at, w, 4, 2);
	}
	if (gc_wait(2, &polls2)) {
		stop = "mem_write_fence";
		goto out;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	mark = scr[0];
	if (mark != GC_MARK) {
		stop = "marker";
		goto out;
	}
	gc.step = 8;
	gc.wptr = at;
	rc = 0;
out:
	gg_mark('d', gc.step, (uint32_t)rc);
	memp = gc.buf ? (volatile uint32_t *)(void *)(gc.buf + GC_MEMP_OFF) : NULL;
	{
		const vm_offset_t cb0 = gc_cb0();
		const int core = gc.core != 0 && gc.step >= 4;
		uint32_t sqe_pc = 0, sqe_op = 0;

		if (core && gc.step >= 6) {
			gc_w(0x0908, 0);                     /* CP_SQE_STAT_ADDR: then the SQE PC and the packet header */
			sqe_pc = gc_r(0x0909);
			sqe_op = gc_r(0x0909);
		}

		snprintf(reply, cap,
		    "cpinit: status=%d step=%u stop=%s why=%u rb=%#x:%#x routes=%u smr0=%#x s2cr0=%#x>%#x actlr=%#x>%#x sqe=%u bad=%u"
		    " wptr=%u rptr=%#x fence=%u polls=%u/%u mark=%#x scratch2=%#x rbbm=%#x int0=%#x hwfault=%#x cpint=%#x prot=%#x"
		    " sqe_stat=%#x/%#x pf=%#x rbbm3=%#x cb0[sctlr=%#x fsr=%#x far=%#x:%#x fsynr=%#x/%#x] gfsr=%#x\n",
		    rc, gc.step, stop, why, gc.rb_off, gc.rb_got, gc.routes, gg_rd(gg.smmu, GG_SMR(GC_SLOT)), gc.s2_orig,
		    gg_rd(gg.smmu, GG_S2CR(GC_SLOT)), gc.actlr, gg_rd(cb0, 0x4), fw_len ? fw_len - 4 : 0, gc.sqe_bad, at,
		    core ? gc_r(0x0806) : 0, memp ? memp[1] : 0, polls1, polls2, mark, core ? gc_r(0x0885) : 0,
		    core ? gc_r(0x0210) : 0, core ? gc_r(0x0201) : 0, core ? gc_r(0x0821) : 0, core ? gc_r(0x0823) : 0,
		    core ? gc_r(0x0824) : 0, sqe_pc, sqe_op, core ? gc_r(0x0e19) : 0, core ? gc_r(0x0213) : 0,
		    gg_rd(cb0, GG_CB_SCTLR), gg_rd(cb0, GG_CB_FSR), gg_rd(cb0, GG_CB_FAR + 4),
		    gg_rd(cb0, GG_CB_FAR), gg_rd(cb0, GG_CB_FSYNR0), gg_rd(cb0, 0x6c), gg_rd(gg.smmu, 0x48));
	}
	return rc;
}

/* ---- stage C2: the zap shader (PAS 13) and CP_SET_SECURE_MODE(0) ---- */
extern unsigned int pong_adreno_zap_reserved;            /* osfmk/arm64/arm_vm_init.c, pong_gpu_zap=1 */
extern uint64_t vm_first_phys, vm_last_phys;             /* the memory XNU manages */
extern boolean_t ml_set_interrupts_enabled(boolean_t enable);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
#define GZ_PHYS         0x9031a000ull                /* live FDT pil_gpu_region@8681a000 reg (Samsung moved it), no-map */
#define GZ_BYTES        0x2000u
#define GZ_PAS          13u                          /* DT qcom,kgsl-hyp qcom,pas-id */
#define GZ_PIL(cmd)     (0x42000000ull | (0x02u << 8) | (cmd))   /* SMC64 SIP, PIL service 2 */

static uint32_t gz_resumes;

/* qcom_scm SMC: INTERRUPTED (1) resumes with x0 = 1 and the returned x6, V2_EBUSY (-12) retries after 30 ms up to 20 times;
 * interrupts masked across the call and its resumes (GpuProbe.cpp:976-998) */
static int64_t
gz_scm(uint64_t fn, uint64_t arginfo, uint64_t p0, uint64_t p1, uint64_t p2, uint64_t *r1)
{
	const boolean_t was = ml_set_interrupts_enabled(FALSE);
	int64_t out = -1000;
	uint64_t first = fn, a6 = 0;
	unsigned int busy = 0;

	*r1 = 0;
	for (gz_resumes = 0; gz_resumes < 10000;) {
		register uint64_t x0 __asm__("x0") = first, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = p0;
		register uint64_t x3 __asm__("x3") = p1, x4 __asm__("x4") = p2, x5 __asm__("x5") = 0, x6 __asm__("x6") = a6;
		register uint64_t x7 __asm__("x7") = 0;

		__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
		    :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		if (x0 == 1) {
			first = 1;
			a6 = x6;
			gz_resumes++;
			continue;
		}
		if ((int64_t)x0 == -12 && busy++ < 20) {
			first = fn;
			a6 = 0;
			IODelay(30000);
			continue;
		}
		out = (int64_t)x0;
		*r1 = x1;
		break;
	}
	(void)ml_set_interrupts_enabled(was);
	return out;
}

static inline uint32_t
gz_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static int gz_run(int ring, char *reply, size_t cap);

int
pong_gpu_cp_zap(char *reply, size_t cap)
{
	return gz_run(1, reply, cap);
}

/* init_image .. auth_and_reset only: PongAdrenoCpT970.cpp sends CP_SET_SECURE_MODE(0) through its own ring */
int
pong_gpu_zap_auth(char *reply, size_t cap)
{
	return gz_run(0, reply, cap);
}

static int
gz_run(int ring, char *reply, size_t cap)
{
	static int tries;
	const uint8_t *fw = NULL;
	uint32_t size = 0, polls = 0, mark = 0, trust0 = 0, trust1 = 0;
	int step = 0, why = 0, relocate = 0;
	int64_t ia = 0, ma = 0, aa = 0;
	uint64_t i1 = 0, m1 = 0, a1 = 0, lo = ~0ull, hi = 0, meta_pa = 0;
	unsigned int phnum = 0, hash = 0;
	uint32_t phoff = 0;

	if (ring && gc.step != 8) {
		snprintf(reply, cap, "cpzap: stop=no_cp cpinit_step=%u (gmustart, gxon, cpinit first)\n", gc.step);
		return -1;
	}
	if (pong_adreno_zap_reserved != 1 || (GZ_PHYS + GZ_BYTES > vm_first_phys && GZ_PHYS < vm_last_phys)) {
		snprintf(reply, cap, "cpzap: stop=region reserved=%u managed=%#llx..%#llx (boot with pong_gpu_zap=1)\n",
		    pong_adreno_zap_reserved, (unsigned long long)vm_first_phys, (unsigned long long)vm_last_phys);
		return -1;
	}
	if (tries) {
		snprintf(reply, cap, "cpzap: stop=once_per_boot\n");
		return -1;
	}
	{
		uint32_t sptp = 0;

		/* GX powered and clocked, the ring drained and no CP fault before TrustZone is asked anything */
		if (gg_read32(NULL, A650GmuCore, 0x50d0u * 4u, &sptp) || (sptp & 0xc0u) || (ring && gc_r(0x0806) != gc.wptr) || gc_r(0x0821)) {
			snprintf(reply, cap, "cpzap: stop=gpu_state sptprac=%#x rptr=%#x wptr=%u hwfault=%#x\n", sptp, gc_r(0x0806),
			    gc.wptr, gc_r(0x0821));
			return -1;
		}
	}
	if (pong_fw_lookup("a650_zap.elf", &fw, &size) != 0 || !fw || size < 52 || fw[0] != 0x7f || fw[1] != 'E' ||
	    fw[2] != 'L' || fw[3] != 'F' || fw[4] != 1) {
		snprintf(reply, cap, "cpzap: stop=elf_missing len=%u\n", size);
		return -1;
	}
	/* the ELF: header, program headers, the hash segment and the loadable ones (qcom_mdt_load, GpuProbe.cpp:1042-1064) */
	phoff = gz_le32(fw + 28);
	phnum = (unsigned int)(fw[44] | fw[45] << 8);
	if ((fw[42] | fw[43] << 8) != 32 || phnum < 2 || phnum > 16 || (uint64_t)phoff + phnum * 32ull > size) {
		why = -2;
		goto out;
	}
#define GZ_PH(i, f) gz_le32(fw + phoff + (i) * 32u + (f) * 4u)   /* type off va pa filesz memsz flags */
	if (GZ_PH(0, 0) == 1) {
		why = -3;
		goto out;
	}
	for (unsigned int i = 1; i < phnum && !hash; i++) {
		if (((GZ_PH(i, 6) >> 24) & 7u) == 2u) {
			hash = i;
		}
	}
	if (!hash) {
		why = -4;
		goto out;
	}
	for (unsigned int i = 0; i < phnum; i++) {
		if (GZ_PH(i, 0) != 1 || ((GZ_PH(i, 6) >> 24) & 7u) == 2u || !GZ_PH(i, 5)) {
			continue;
		}
		if (GZ_PH(i, 6) & (1u << 27)) {
			relocate = 1;
		}
		lo = lo < GZ_PH(i, 3) ? lo : GZ_PH(i, 3);
		hi = hi > (((uint64_t)GZ_PH(i, 3) + GZ_PH(i, 5) + 0xfffu) & ~0xfffull) ? hi :
		    (((uint64_t)GZ_PH(i, 3) + GZ_PH(i, 5) + 0xfffu) & ~0xfffull);
	}
	if (lo >= hi || hi - lo > GZ_BYTES) {
		why = -5;
		goto out;
	}
	{
		const uint32_t ehdr = GZ_PH(0, 4), hbytes = GZ_PH(hash, 4), hoff = GZ_PH(hash, 1);
		IOPhysicalAddress pa = 0;
		uint8_t *meta;

		if (ehdr > size || (uint64_t)hoff + hbytes > size || (uint64_t)ehdr + hbytes > 0x4000u) {
			why = -6;
			goto out;
		}
		/* the metadata: physically contiguous, written back to the point of coherency, below 2^40 */
		step = 2;
		meta = IOMallocContiguous(0x4000, 0x1000, &pa);
		if (!meta || !pa || pa + 0x4000 > (1ull << 40)) {
			why = -7;
			goto out;
		}
		meta_pa = pa;
		bzero(meta, 0x4000);
		for (uint32_t i = 0; i < ehdr; i++) {
			meta[i] = fw[i];
		}
		for (uint32_t i = 0; i < hbytes; i++) {
			meta[ehdr + i] = fw[hoff + i];
		}
		for (uintptr_t p = (uintptr_t)meta; p < (uintptr_t)meta + 0x4000; p += 64) {
			__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
		}
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	tries = 1;                                           /* from here on TrustZone holds state for PAS 13 */
	trust0 = gc_r(0xf400);                               /* RBBM_SECVID_TRUST_CNTL as found */
	step = 3;                                            /* init_image: ARGS(2, VAL, RW) */
	gg_mark('z', 3, 0);
	ia = gz_scm(GZ_PIL(0x01), 2u | (2u << 6), GZ_PAS, meta_pa, 0, &i1);
	gg_mark('z', 30, (uint32_t)ia);
	if (ia || i1) {
		goto out;
	}
	if (relocate) {
		step = 4;                                    /* mem_setup: ARGS(3) */
		gg_mark('z', 4, 0);
		ma = gz_scm(GZ_PIL(0x02), 3, GZ_PAS, GZ_PHYS, hi - lo, &m1);
		gg_mark('z', 40, (uint32_t)ma);
		if (ma || m1) {
			goto out;
		}
	}
	step = 5;                                            /* the loadable segments into the region, device mapping, then unmapped */
	gg_mark('z', 5, 0);
	{
		/* kernel_map, write-combining (as GpuProbe.cpp:1099-1101): ml_io_map's io_submap entries are permanent and
		 * ml_io_unmap would panic freeing one (vm_map_delete on a permanent entry; review 11-15) */
		const vm_offset_t region = ml_io_map_unmappable(GZ_PHYS, GZ_BYTES, GG_WIMG_WCOMB);
		const uint64_t base = relocate ? lo : GZ_PHYS;

		if (!region) {
			why = -9;
			goto out;
		}
		for (unsigned int i = 0; i < phnum && !why; i++) {
			if (GZ_PH(i, 0) != 1 || ((GZ_PH(i, 6) >> 24) & 7u) == 2u || !GZ_PH(i, 5)) {
				continue;
			}
			const uint64_t at = (uint64_t)GZ_PH(i, 3) - base, file = GZ_PH(i, 4), mem = GZ_PH(i, 5), off = GZ_PH(i, 1);

			if (GZ_PH(i, 3) < base || at + mem > GZ_BYTES || file > mem || off + file > size) {
				why = -10;
				break;
			}
			for (uint64_t b = 0; b < mem; b++) {
				*(volatile uint8_t *)(region + at + b) = b < file ? fw[off + b] : 0;
			}
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		ml_io_unmap(region, GZ_BYTES);
		if (why) {
			goto out;
		}
	}
	step = 6;                                            /* auth_and_reset: ARGS(1) */
	gg_mark('z', 6, 0);
	aa = gz_scm(GZ_PIL(0x05), 1, GZ_PAS, 0, 0, &a1);
	gg_mark('z', 60, (uint32_t)aa);
	if (aa || a1) {
		goto out;
	}
	if (!ring) {
		step = 9;                                    /* authenticated; the caller's ring does the rest */
		goto out;
	}
	step = 7;                                            /* CP_SET_SECURE_MODE(0) through the ring, fence 3 */
	gg_mark('z', 7, 0);
	{
		const uint32_t w[2] = { gc_pkt7(0x66, 1), 0 };

		gc.wptr = gc_submit(gc.wptr, w, 2, 3);
	}
	if (gc_wait(3, &polls)) {
		why = -11;
		goto out;
	}
	step = 8;                                            /* one more CP_MEM_WRITE, now non-secure: fence 4 */
	{
		volatile uint32_t *scr = (volatile uint32_t *)(void *)(gc.buf + GC_SCR_OFF);
		const uint64_t dst = GC_IOVA + GC_SCR_OFF;
		const uint32_t w[4] = { gc_pkt7(0x3d, 3), (uint32_t)dst, (uint32_t)(dst >> 32), GC_MARK + 1 };
		uint32_t p2 = 0;

		scr[0] = 0;
		__asm__ volatile ("dsb sy" ::: "memory");
		gc.wptr = gc_submit(gc.wptr, w, 4, 4);
		if (gc_wait(4, &p2)) {
			why = -12;
			goto out;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		mark = scr[0];
		if (mark != GC_MARK + 1) {
			why = -13;
			goto out;
		}
	}
	step = 9;
#undef GZ_PH
out:
	gg_mark('Z', (uint32_t)step, (uint32_t)why);
	trust1 = gc_r(0xf400);
	{
		const vm_offset_t cb0 = gc_cb0();

		snprintf(reply, cap,
		    "cpzap: status=%d step=%d why=%d phnum=%u hash=%u reloc=%d span=%#llx meta=%#llx init=%lld/%#llx mem=%lld/%#llx"
		    " auth=%lld/%#llx resumes=%u trust=%#x>%#x wptr=%u rptr=%#x polls=%u mark=%#x hwfault=%#x int0=%#x"
		    " cb0_fsr=%#x gfsr=%#x\n",
		    step == 9 ? 0 : -1, step, why, phnum, hash, relocate, (unsigned long long)(hi > lo ? hi - lo : 0),
		    (unsigned long long)meta_pa, (long long)ia, (unsigned long long)i1, (long long)ma, (unsigned long long)m1,
		    (long long)aa, (unsigned long long)a1, gz_resumes, trust0, trust1, gc.wptr, gc_r(0x0806), polls, mark,
		    gc_r(0x0821), gc_r(0x0201), gg_rd(cb0, GG_CB_FSR), gg_rd(gg.smmu, 0x48));
	}
	return step == 9 ? 0 : -1;
}

/* ---- stage D0: what PongAdrenoCpT970.cpp (libPongAdrenoPlatform.a) takes from this file ---- */
/* GMU up and GX powered and clocked this boot, and this file's own CP path (cpinit) not used: the GPU core window (mapped here)
 * and the GPU SMMU window */
int
pong_gpu_t970_ready(vm_offset_t *core, vm_offset_t *smmu)
{
	uint32_t sptp = 0;

	if (gg.attempted != 1 || !gg_gx_ok || gc.step != 0 || !gg.smmu) {
		return -1;
	}
	if (gg_read32(NULL, A650GmuCore, 0x50d0u * 4u, &sptp) || (sptp & 0xc0u)) {
		return -1;
	}
	if (!gc.core) {
		gc.core = ml_io_map(GC_CORE_PHYS, GC_CORE_BYTES);
	}
	if (!gc.core) {
		return -1;
	}
	*core = gc.core;
	*smmu = gg.smmu;
	gc_t970_owner = 1;   /* `gpuprobe cpinit` stays out from here on */
	return 0;
}

int
pong_gpu_a650_hw_init(void)
{
	if (!gc.core) {
		return -1;
	}
	gg_mark('h', 0, 0);
	gc_hw_init();
	return gc_r(0x0844) == 0x6eu && gc_r(0x00ae) == 0x8aa8aa82u ? 0 : -1;   /* CP_APRIV_CNTL, RBBM_CLOCK_CNTL */
}

#endif /* PONG */
