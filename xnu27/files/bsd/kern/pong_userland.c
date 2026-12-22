#include <pexpert/arm64/board_config.h>
/* Bounded kernel-side progress, without a private sysctl or user copy. */
#if defined(PONG) && (DEVELOPMENT || DEBUG)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/user.h>
#include <kern/startup.h>
#include <kern/clock.h>
#include <kern/timer_call.h>
#include <machine/machine_routines.h>

volatile int pong_init_user_seen;
static TUNABLE(bool, pong_init_notes, "pong_init_trace", false);
TUNABLE_WRITEABLE(int, pong_syscall_trace, "pong_syscall_trace", 0);
TUNABLE_WRITEABLE(int, pong_heartbeat, "pong_heartbeat", 0);
TUNABLE_WRITEABLE(int, pong_pmsg_exec, "pong_pmsg_exec", 0);
TUNABLE_WRITEABLE(int, pong_boot_snapshot, "pong_boot_snapshot", 0);
TUNABLE_WRITEABLE(int, pong_msg_trace, "pong_msg_trace", 0);

TUNABLE_WRITEABLE(int, pong_cs4k_yield, "pong_cs4k_yield", 0);
TUNABLE_WRITEABLE(int, pong_cs4k_trust, "pong_cs4k_trust", 0);
TUNABLE_WRITEABLE(int, pong_cs4k_drop, "pong_cs4k_drop", 0);
TUNABLE_WRITEABLE(int, pong_mmio_quiet, "pong_mmio_quiet", 0);
TUNABLE_WRITEABLE(uint32_t, pong_reset_after_chunk, "pong_reset_after_chunk", 0);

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
extern struct pong_state_data pong_live_state;
extern void pong_ramoops_update_state(void);
extern int cpu_number(void);
extern unsigned int real_ncpus;
extern unsigned int vm_page_free_count;
extern unsigned int vm_page_free_target;
extern unsigned int memorystatus_level;

extern thread_t pong_get_task_first_thread(task_t task, int *out_state, uint64_t *out_wait_event,
    uint64_t *out_continuation, uint64_t *frames, int max_frames, int *out_nframes);
extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern void thread_deallocate(thread_t thread);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern struct uthread *get_bsdthread_info(thread_t);

const char *
pong_thread_get_wmesg(thread_t th)
{
	struct uthread *ut = get_bsdthread_info(th);
	return (ut && ut->uu_wmesg) ? ut->uu_wmesg : "";
}

typedef int (*proc_iterate_fn_t)(proc_t, void *);
#define PROC_ALLPROCLIST  (1U << 0)
#define PROC_RETURNED     (0)
extern void proc_iterate(unsigned int flags, proc_iterate_fn_t callout,
    void *arg, proc_iterate_fn_t filterfn, void *filterarg);
extern void pong_dump_task_threads_pmsg(task_t task, const char *comm, int pid, uint32_t snap_sec);

static int
pong_snap_proc_callback(proc_t p, void *arg)
{
	const char *comm = p->p_comm;
	if (!comm) return PROC_RETURNED;
	int pid = proc_pid(p);
	if (pid == 1 ||
	    strcmp(comm, "SpringBoard") == 0 ||
	    strcmp(comm, "backboardd") == 0 ||
	    strcmp(comm, "runningboardd") == 0 ||
	    strcmp(comm, "lockdownd") == 0 ||
	    strcmp(comm, "keybagd") == 0 ||
	    strcmp(comm, "containermanagerd") == 0 ||
	    strcmp(comm, "PurpleBuddy") == 0 ||
	    strcmp(comm, "mobileactivationd") == 0 ||
	    strcmp(comm, "cfprefsd") == 0 ||
	    strcmp(comm, "lsd") == 0 ||
	    strncmp(comm, "MobileGestaltHel", 15) == 0 ||
	    strcmp(comm, "configd") == 0 ||
	    strcmp(comm, "wifid") == 0 ||
	    strcmp(comm, "usermanagerd") == 0) {
		task_t task = proc_task(p);
		if (task != TASK_NULL) {
			uint32_t target_sec = *(uint32_t *)arg;
			pong_dump_task_threads_pmsg(task, comm, pid, target_sec);
		}
	}
	return PROC_RETURNED;
}

static timer_call_data_t pong_timer_call_entry;
static volatile uint32_t pong_timer_ticks = 0;

static void
pong_timer_call_func(__unused timer_call_param_t p0, __unused timer_call_param_t p1)
{
	uint64_t now_ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	uint64_t boot_ms = now_ns / 1000000ULL;

	uint32_t ticks = __atomic_add_fetch(&pong_timer_ticks, 1, __ATOMIC_RELAXED);
	pong_live_state.timer_ticks = ticks;
	pong_live_state.last_timer_ms = boot_ms;
	pong_live_state.free_pages = vm_page_free_count;
	pong_live_state.cpu = cpu_number();

	pong_ramoops_update_state();

	uint64_t interval_abs = 0;
	clock_interval_to_absolutetime_interval(1, NSEC_PER_SEC, &interval_abs);
	timer_call_enter(&pong_timer_call_entry, mach_absolute_time() + interval_abs, TIMER_CALL_SYS_CRITICAL);
}

void pong_init_note(const char *);
void
pong_init_note(const char *stage)
{
    static unsigned count;
    if (!pong_init_notes || !pong_init_user_seen || count >= 32 ||
        !ml_get_interrupts_enabled()) return;
    proc_t p = current_proc();
    if (!p || proc_pid(p) != 1) return;
    ++count;
    pong_live_state.pong_stage = (int)count;
    pong_live_state.free_pages = vm_page_free_count;
    pong_ramoops_update_state();
    printf("Pong init: %s\n", stage);
}

static void
pong_heartbeat_thread(__unused void *param, __unused wait_result_t wr)
{
	uint32_t hb_count = 0;
	int interval = pong_heartbeat > 0 ? pong_heartbeat : 1;
	bool snap_done[4] = { false, false, false, false };
	static const uint32_t snap_targets[4] = { 35, 90, 180, 300 };

	while (1) {
		uint64_t now_ns = 0;
		absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
		uint64_t boot_ms = now_ns / 1000000ULL;
		uint32_t boot_sec = (uint32_t)(boot_ms / 1000ULL);
		int cur_cpu = cpu_number();

		pong_live_state.thread_hb = hb_count;
		pong_live_state.free_pages = vm_page_free_count;
		pong_live_state.cpu = cur_cpu;
		pong_ramoops_update_state();

		if (pong_boot_snapshot || pong_msg_trace) {
			for (int s = 0; s < 4; s++) {
				if (!snap_done[s] && boot_sec >= snap_targets[s]) {
					snap_done[s] = true;
					uint32_t tsec = snap_targets[s];
					proc_iterate(PROC_ALLPROCLIST, pong_snap_proc_callback, &tsec, NULL, NULL);
				}
			}
		}

		if (pong_heartbeat > 0) {
		proc_t p = proc_find(1);
		if (p == PROC_NULL) {
			printf("[PONG_HB] +%llums #%u cpu=%d free=%u/%u memstat=%u pid=1: not found\n",
			    boot_ms, hb_count, cur_cpu, vm_page_free_count, vm_page_free_target, memorystatus_level);
		} else {
			task_t task = proc_task(p);
			const char *comm = p->p_comm ? p->p_comm : "unknown";

			int th_state = 0;
			uint64_t wait_event = 0;
			uint64_t continuation = 0;
			uint64_t frames[8] = { 0 };
			int nframes = 0;

			thread_t th = pong_get_task_first_thread(task, &th_state, &wait_event,
			    &continuation, frames, 8, &nframes);
			if (th == THREAD_NULL) {
				printf("[PONG_HB] +%llums #%u cpu=%d free=%u/%u memstat=%u [1(%s)] has no active threads\n",
				    boot_ms, hb_count, cur_cpu, vm_page_free_count, vm_page_free_target, memorystatus_level, comm);
			} else {
				struct uthread *ut = get_bsdthread_info(th);
				const char *wmesg = (ut && ut->uu_wmesg) ? ut->uu_wmesg : "";

				const char *state_str = "UNK";
				if (th_state & 0x01 /* TH_WAIT */) {
					state_str = "WAIT";
				} else if (th_state & 0x04 /* TH_RUN */) {
					state_str = "RUN";
				} else if (th_state & 0x02 /* TH_SUSP */) {
					state_str = "SUSP";
				}

				if (th_state & 0x01 /* TH_WAIT */) {
					printf("[PONG_HB] +%llums #%u cpu=%d free=%u/%u memstat=%u [1(%s)] state=%s event=0x%llx wmesg='%s'",
					    boot_ms, hb_count, cur_cpu, vm_page_free_count, vm_page_free_target, memorystatus_level, comm, state_str, wait_event, wmesg);
				} else {
					printf("[PONG_HB] +%llums #%u cpu=%d free=%u/%u memstat=%u [1(%s)] state=%s",
					    boot_ms, hb_count, cur_cpu, vm_page_free_count, vm_page_free_target, memorystatus_level, comm, state_str);
				}

				if (continuation != 0) {
					printf(" cont=0x%llx", continuation);
				}

				if (nframes > 0) {
					printf(" bt=[");
					for (int i = 0; i < nframes; i++) {
						printf("%s0x%llx", (i > 0 ? "," : ""), frames[i]);
					}
					printf("]");
				}
				printf("\n");

				thread_deallocate(th);
			}
			proc_rele(p);
		}
		}

		hb_count++;
		delay_for_interval((uint32_t)interval, NSEC_PER_SEC);
	}
}

void pong_heartbeat_init(void);
void
pong_heartbeat_init(void)
{
	int hb = 0;
	if (PE_parse_boot_argn("pong_heartbeat", &hb, sizeof(hb)) && hb > 0) {
		pong_heartbeat = hb;
	}
	int bs = 0;
	if (PE_parse_boot_argn("pong_boot_snapshot", &bs, sizeof(bs))) {
		pong_boot_snapshot = bs;
	}
	int mt = 0;
	if (PE_parse_boot_argn("pong_msg_trace", &mt, sizeof(mt))) {
		pong_msg_trace = mt;
	}
	int st = 0;
	if (PE_parse_boot_argn("pong_syscall_trace", &st, sizeof(st))) {
		pong_syscall_trace = st;
	}
	int y = 0;
	if (PE_parse_boot_argn("pong_cs4k_yield", &y, sizeof(y))) {
		pong_cs4k_yield = y;
	}
	int tr = 0;
	if (PE_parse_boot_argn("pong_cs4k_trust", &tr, sizeof(tr))) {
		pong_cs4k_trust = tr;
	}
	int dr = 0;
	if (PE_parse_boot_argn("pong_cs4k_drop", &dr, sizeof(dr))) {
		pong_cs4k_drop = dr;
	}
	int mq = 0;
	if (PE_parse_boot_argn("pong_mmio_quiet", &mq, sizeof(mq))) {
		pong_mmio_quiet = mq;
	}
	uint32_t rst = 0;
	if (PE_parse_boot_argn("pong_reset_after_chunk", &rst, sizeof(rst))) {
		pong_reset_after_chunk = rst;
	}

	printf("[PONG_CS4K_MODE] nocache=1 yield=%d trust=%d drop=%d mmio_quiet=%d reset_chunk=%u\n",
	    pong_cs4k_yield, pong_cs4k_trust, pong_cs4k_drop, pong_mmio_quiet, pong_reset_after_chunk);

	if (pong_heartbeat <= 0 && pong_boot_snapshot <= 0 && pong_msg_trace <= 0) {
		return;
	}

	timer_call_setup(&pong_timer_call_entry, pong_timer_call_func, NULL);
	uint64_t interval_abs = 0;
	clock_interval_to_absolutetime_interval(1, NSEC_PER_SEC, &interval_abs);
	timer_call_enter(&pong_timer_call_entry, mach_absolute_time() + interval_abs, TIMER_CALL_SYS_CRITICAL);

	thread_t thread = THREAD_NULL;
	kern_return_t kr = kernel_thread_start(
		(thread_continue_t)pong_heartbeat_thread,
		NULL,
		&thread);
	uint64_t init_ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &init_ns);
	if (kr == KERN_SUCCESS) {
		printf("[PONG_HB] +%llums heartbeat thread started (interval=%ds, cpus=%u, boot_cpu=%d)\n",
		    init_ns / 1000000ULL, pong_heartbeat, real_ncpus, cpu_number());
		thread_deallocate(thread);
	} else {
		printf("[PONG_HB] +%llums failed to start heartbeat thread: kr=%d\n",
		    init_ns / 1000000ULL, kr);
	}
}
#endif
