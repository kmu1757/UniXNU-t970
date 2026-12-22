/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Minimal persistent console mirror for SM8250 / Pong. It does not touch VBAR, TTBR,
 * the framebuffer, scheduler state, IOKit, or storage. */
#include <arm/caches_internal.h>
#include <machine/machine_routines.h>
#include <pexpert/device_tree.h>

#define PONG_RAMOOPS_PHYS_BASE          0x9FA00000ULL
#define PONG_RAMOOPS_RESERVED_BYTES     0x00100000U
#define PONG_RAMOOPS_CONSOLE_OFFSET     0x00040000U
#define PONG_RAMOOPS_CONSOLE_BYTES      0x00040000U
#define PONG_RAMOOPS_DIAG_OFFSET        0x000C0000U
#define PONG_RAMOOPS_DIAG_BYTES         0x00040000U

#define PONG_RAMOOPS_HEADER_BYTES       12U
#define PONG_RAMOOPS_MAGIC              0x43474244U

struct pong_ramoops_header {
	volatile uint32_t sig;
	volatile uint32_t start;
	volatile uint32_t size;
};

static vm_offset_t pong_ramoops_base;
static uint32_t pong_ramoops_capacity;
static uint32_t pong_ramoops_start;
static uint32_t pong_ramoops_size;
static volatile uint32_t pong_ramoops_busy;

static vm_offset_t pong_diagnostic_base;
static uint32_t pong_diagnostic_capacity;
static volatile uint32_t pong_diagnostic_busy;
static uint32_t pong_diagnostic_size;

/* Keep a bounded record in the pmsg zone so console traffic does not evict early diagnostic data.
 * Linux pstore exposes this as pmsg-ramoops-0.
 */
void pong_ramoops_diagnostic_write(const char *, int);
void
pong_ramoops_diagnostic_write(const char *text, int length)
{
	if (!text || length <= 0 || length > 2048 || !pong_diagnostic_base ||
	    __atomic_exchange_n(&pong_diagnostic_busy, 1, __ATOMIC_ACQUIRE)) return;
	vm_offset_t base = pong_diagnostic_base;
	struct pong_ramoops_header *header = (struct pong_ramoops_header *)(uintptr_t)base;
	volatile uint8_t *data = (volatile uint8_t *)(uintptr_t)(base + PONG_RAMOOPS_HEADER_BYTES);
	uint32_t cap = pong_diagnostic_capacity ? pong_diagnostic_capacity : (PONG_RAMOOPS_DIAG_BYTES - PONG_RAMOOPS_HEADER_BYTES);
	uint32_t count = (uint32_t)length;
	if (count > cap - pong_diagnostic_size)
		count = cap - pong_diagnostic_size;
	if (count) {
		for (uint32_t i = 0; i < count; i++) data[pong_diagnostic_size + i] = (uint8_t)text[i];
		FlushPoC_DcacheRegion(base + PONG_RAMOOPS_HEADER_BYTES + pong_diagnostic_size, count);
		__asm__ volatile("dsb sy" ::: "memory");
		pong_diagnostic_size += count;
		header->start = pong_diagnostic_size;
		header->size = pong_diagnostic_size;
		header->sig = PONG_RAMOOPS_MAGIC;
		FlushPoC_DcacheRegion(base, PONG_RAMOOPS_HEADER_BYTES);
		__asm__ volatile("dsb sy" ::: "memory");
	}
	__atomic_store_n(&pong_diagnostic_busy, 0, __ATOMIC_RELEASE);
}

struct pong_state_data {
	volatile uint32_t timer_ticks;
	volatile uint32_t thread_hb;
	volatile uint64_t last_timer_ms;
	volatile uint32_t cs_slot;
	volatile uint32_t cs_nslots;
	volatile uint64_t cs_offset;
	volatile uint64_t cs_limit;
	volatile uint32_t free_pages;
	volatile uint32_t latch;
	volatile int32_t  pong_stage;
	volatile int32_t  cpu;
};

struct pong_state_data pong_live_state;
static volatile uint32_t pong_state_updating;

void pong_ramoops_update_state(void);
void
pong_ramoops_update_state(void)
{
	if (!pong_diagnostic_base) {
		return;
	}
	if (__atomic_exchange_n(&pong_state_updating, 1, __ATOMIC_ACQUIRE)) {
		return;
	}
	char buf[128];
	int len = snprintf(buf, sizeof(buf),
	    "PONG_STAT: t=%u th=%u cs=%u/%u off=0x%llx/0x%llx free=%u L=%u stg=%d cpu=%d\n",
	    pong_live_state.timer_ticks,
	    pong_live_state.thread_hb,
	    pong_live_state.cs_slot,
	    pong_live_state.cs_nslots,
	    pong_live_state.cs_offset,
	    pong_live_state.cs_limit,
	    pong_live_state.free_pages,
	    pong_live_state.latch,
	    pong_live_state.pong_stage,
	    pong_live_state.cpu);
	if (len > 0) {
		if (len > (int)sizeof(buf) - 1) {
			len = (int)sizeof(buf) - 1;
		}
		volatile uint8_t *slot = (volatile uint8_t *)(uintptr_t)
		    (pong_diagnostic_base + PONG_RAMOOPS_HEADER_BYTES + 64);
		for (int i = 0; i < len; i++) {
			slot[i] = (uint8_t)buf[i];
		}
		for (int i = len; i < 128; i++) {
			slot[i] = (i == 127) ? '\n' : ' ';
		}
		FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)slot, 128);
		__asm__ volatile("dsb sy" ::: "memory");
		struct pong_ramoops_header *header =
		    (struct pong_ramoops_header *)(uintptr_t)pong_diagnostic_base;
		if (header->size < 256) {
			header->size = 256;
			header->start = 256;
			header->sig = PONG_RAMOOPS_MAGIC;
			FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)header, PONG_RAMOOPS_HEADER_BYTES);
			__asm__ volatile("dsb sy" ::: "memory");
		}
	}
	__atomic_store_n(&pong_state_updating, 0, __ATOMIC_RELEASE);
}

int pong_ufs_stat = 0;
static volatile uint32_t pong_ufs_updating = 0;

void pong_ufs_stat_record(int cpu, uint32_t tag, uint8_t op, uint64_t lba, uint32_t len,
                          uint32_t stage, uint32_t polls, uint32_t db, uint32_t is);
void
pong_ufs_stat_record(int cpu, uint32_t tag, uint8_t op, uint64_t lba, uint32_t len,
                     uint32_t stage, uint32_t polls, uint32_t db, uint32_t is)
{
	if (!pong_ufs_stat || !pong_diagnostic_base) {
		return;
	}
	if (__atomic_exchange_n(&pong_ufs_updating, 1, __ATOMIC_ACQUIRE)) {
		return;
	}
	char buf[64];
	int n = snprintf(buf, sizeof(buf),
	    "PONG_UFS: c=%d tg=%u op=%02x lba=0x%llx ln=%u st=%u pl=%u db=%x is=%x\n",
	    cpu, tag, (unsigned int)op, (unsigned long long)lba, len, stage, polls, db, is);
	if (n > 0) {
		if (n > (int)sizeof(buf) - 1) {
			n = (int)sizeof(buf) - 1;
		}
		volatile uint8_t *slot = (volatile uint8_t *)(uintptr_t)
		    (pong_diagnostic_base + PONG_RAMOOPS_HEADER_BYTES + 192);
		for (int i = 0; i < n; i++) {
			slot[i] = (uint8_t)buf[i];
		}
		for (int i = n; i < 64; i++) {
			slot[i] = (i == 63) ? '\n' : ' ';
		}
		FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)slot, 64);
		__asm__ volatile("dsb sy" ::: "memory");
		struct pong_ramoops_header *header =
		    (struct pong_ramoops_header *)(uintptr_t)pong_diagnostic_base;
		if (header->size < 256) {
			header->size = 256;
			header->start = 256;
			header->sig = PONG_RAMOOPS_MAGIC;
			FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)header, PONG_RAMOOPS_HEADER_BYTES);
			__asm__ volatile("dsb sy" ::: "memory");
		}
	}
	__atomic_store_n(&pong_ufs_updating, 0, __ATOMIC_RELEASE);
}

void pong_ramoops_console_write(const char *, int);
void
pong_ramoops_console_write(const char *text, int length)
{
	if (!text || length <= 0 || !pong_ramoops_base ||
	    __atomic_exchange_n(&pong_ramoops_busy, 1, __ATOMIC_ACQUIRE)) {
		return;
	}

	const uint32_t capacity = pong_ramoops_capacity ? pong_ramoops_capacity : (PONG_RAMOOPS_CONSOLE_BYTES - PONG_RAMOOPS_HEADER_BYTES);
	uint32_t old_size = pong_ramoops_size;
	uint32_t write_at = old_size < capacity ?
	    (pong_ramoops_start + old_size) % capacity : pong_ramoops_start;
	uint32_t count = (uint32_t)length;
	uint32_t skip = 0;
	if (count > capacity) {
		skip = count - capacity;
		count = capacity;
	}
	uint32_t data_at = (write_at + skip) % capacity;
	const char *source = text + skip;
	volatile uint8_t *data = (volatile uint8_t *)(uintptr_t)
	    (pong_ramoops_base + PONG_RAMOOPS_HEADER_BYTES);
	uint32_t first = capacity - data_at;
	if (first > count) {
		first = count;
	}
	for (uint32_t i = 0; i < first; i++) {
		data[data_at + i] = (uint8_t)source[i];
	}
	uint32_t second = count - first;
	for (uint32_t i = 0; i < second; i++) {
		data[i] = (uint8_t)source[first + i];
	}

	if (first) {
		FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)(data + data_at), first);
	}
	if (second) {
		FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)data, second);
	}
	__asm__ volatile("dsb sy" ::: "memory");

	uint64_t total = (uint64_t)old_size + (uint32_t)length;
	uint32_t new_size = total >= capacity ? capacity : (uint32_t)total;
	uint32_t new_start = total > capacity ?
	    (uint32_t)((pong_ramoops_start + total - capacity) % capacity) : pong_ramoops_start;
	struct pong_ramoops_header *header =
	    (struct pong_ramoops_header *)(uintptr_t)pong_ramoops_base;
	header->start = new_start;
	header->size = new_size;
	__asm__ volatile("dsb sy" ::: "memory");
	FlushPoC_DcacheRegion(pong_ramoops_base, PONG_RAMOOPS_HEADER_BYTES);
	__asm__ volatile("dsb sy" ::: "memory");
	pong_ramoops_start = new_start;
	pong_ramoops_size = new_size;
	__atomic_store_n(&pong_ramoops_busy, 0, __ATOMIC_RELEASE);
}

int
pong_ramoops_console_init(void)
{
	if (pong_ramoops_base) {
		return 1;
	}

	uint64_t phys_base = PONG_RAMOOPS_PHYS_BASE;
	uint32_t reserved_bytes = PONG_RAMOOPS_RESERVED_BYTES;
	uint32_t console_offset = PONG_RAMOOPS_CONSOLE_OFFSET;
	uint32_t console_bytes = PONG_RAMOOPS_CONSOLE_BYTES;
	uint32_t diag_offset = PONG_RAMOOPS_DIAG_OFFSET;
	uint32_t diag_bytes = PONG_RAMOOPS_DIAG_BYTES;

	DTEntry chosen;
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess) {
		void const *prop = NULL;
		unsigned int plen = 0;
		if (SecureDTGetProperty(chosen, "pong,ramoops-phys", &prop, &plen) == kSuccess &&
		    prop && plen == 16) {
			const uint64_t *val = (const uint64_t *)prop;
			if (val[0] && val[1]) {
				phys_base = val[0];
				reserved_bytes = (uint32_t)val[1];
			}
		}
		if (SecureDTGetProperty(chosen, "pong,ramoops-layout", &prop, &plen) == kSuccess &&
		    prop && plen == 16) {
			const uint32_t *l = (const uint32_t *)prop;
			console_offset = l[0];
			console_bytes = l[1];
			diag_offset = l[2];
			diag_bytes = l[3];
		}
	}

	vm_offset_t mapped = ml_io_map_wcomb(phys_base, reserved_bytes);
	if (!mapped) {
		return 0;
	}

	pong_ramoops_base = mapped + console_offset;
	pong_ramoops_capacity = console_bytes > PONG_RAMOOPS_HEADER_BYTES ?
	    (console_bytes - PONG_RAMOOPS_HEADER_BYTES) : 0;

	struct pong_ramoops_header *c_header =
	    (struct pong_ramoops_header *)(uintptr_t)pong_ramoops_base;
	c_header->sig = 0;
	c_header->start = 0;
	c_header->size = 0;
	__asm__ volatile("dsb sy" ::: "memory");
	FlushPoC_DcacheRegion(pong_ramoops_base, PONG_RAMOOPS_HEADER_BYTES);
	c_header->sig = PONG_RAMOOPS_MAGIC;
	__asm__ volatile("dsb sy" ::: "memory");
	FlushPoC_DcacheRegion(pong_ramoops_base, PONG_RAMOOPS_HEADER_BYTES);
	__asm__ volatile("dsb sy" ::: "memory");

	pong_ramoops_start = 0;
	pong_ramoops_size = 0;

	if (diag_bytes > PONG_RAMOOPS_HEADER_BYTES && diag_offset + diag_bytes <= reserved_bytes) {
		pong_diagnostic_base = mapped + diag_offset;
		pong_diagnostic_capacity = diag_bytes - PONG_RAMOOPS_HEADER_BYTES;
		struct pong_ramoops_header *d_header =
		    (struct pong_ramoops_header *)(uintptr_t)pong_diagnostic_base;
		d_header->sig = 0;
		d_header->start = 0;
		d_header->size = 0;
		__asm__ volatile("dsb sy" ::: "memory");
		FlushPoC_DcacheRegion(pong_diagnostic_base, PONG_RAMOOPS_HEADER_BYTES);
		d_header->sig = PONG_RAMOOPS_MAGIC;
		__asm__ volatile("dsb sy" ::: "memory");
		FlushPoC_DcacheRegion(pong_diagnostic_base, PONG_RAMOOPS_HEADER_BYTES);
		__asm__ volatile("dsb sy" ::: "memory");
		pong_diagnostic_size = 0;
	}

	static const char ready[] = "XNU T970 RAMOOPS CONSOLE READY (0x9FA40000, 256K)\n";
	pong_ramoops_console_write(ready, (int)sizeof(ready)-1);
	pong_ramoops_diagnostic_write(ready, (int)sizeof(ready)-1);
	PE_parse_boot_argn("pong_ufs_stat", &pong_ufs_stat, sizeof(pong_ufs_stat));
	if (pong_diagnostic_base) {
		pong_diagnostic_size = 256;
		struct pong_ramoops_header *header =
		    (struct pong_ramoops_header *)(uintptr_t)pong_diagnostic_base;
		header->size = 256;
		header->start = 256;
		header->sig = PONG_RAMOOPS_MAGIC;
		FlushPoC_DcacheRegion((vm_offset_t)(uintptr_t)header, PONG_RAMOOPS_HEADER_BYTES);
		__asm__ volatile("dsb sy" ::: "memory");
		pong_ramoops_update_state();
		if (pong_ufs_stat) {
			pong_ufs_stat_record(-1, 0, 0, 0, 0, 0, 0, 0, 0);
		}
	}
	return 1;
}
