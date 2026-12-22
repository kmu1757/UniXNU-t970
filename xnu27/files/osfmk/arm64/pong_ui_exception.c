/* Bounded UI crash capture derived from the earlier user_exception_trace.c.
 * Exception delivery is unchanged; no polling threads or periodic probes.
 */
#include <pexpert/arm64/board_config.h>
#if (defined(ARM64_BOARD_CONFIG_PONG) || defined(PONG)) && (DEVELOPMENT || DEBUG)
#include <arm/thread.h>
#include <kern/misc_protos.h>
#include <kern/queue.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/exception_types.h>
#include <machine/machine_routines.h>
#include <string.h>
#include <vm/vm_map.h>
#include <vm/vm_shared_region_xnu.h>
#include <kern/clock.h>
#include <ipc/ipc_port.h>
#include <ipc/ipc_object.h>
#include <ipc/ipc_space.h>

extern char *proc_name_address(struct proc *p);
extern int proc_pid(struct proc *p);
void pong_ui_exception(exception_type_t, mach_exception_data_t,
    mach_msg_type_number_t, thread_t);
thread_t pong_get_task_first_thread(task_t task, int *out_state, uint64_t *out_wait_event,
    uint64_t *out_continuation, uint64_t *frames, int max_frames, int *out_nframes);

void
pong_ui_exception(exception_type_t exception, mach_exception_data_t code,
    mach_msg_type_number_t count, thread_t thread)
{
	static const char * const names[] = { "SpringBoard", "backboardd", "containermanagerd", "contextstored", "biomed", "notifyd" };
	static unsigned records[sizeof(names) / sizeof(names[0])];
	static const unsigned message_regs[] = { 0, 1, 2, 3, 8, 16, 20, 21 };
	if (!ml_get_interrupts_enabled() || thread != current_thread() ||
	    (exception != EXC_BREAKPOINT && exception != EXC_BAD_INSTRUCTION)) return;
	task_t task = get_threadtask(thread);
	const arm_saved_state_t *state = get_user_regs(thread);
	struct proc *proc = get_bsdtask_info(task);
	if (task == kernel_task || proc == NULL || state == NULL || !is_saved_state64(state)) return;
	const char *name = proc_name_address(proc);
	unsigned which;
	for (which = 0; which < sizeof(names) / sizeof(names[0]) && strcmp(name, names[which]) != 0; which++) { }
	if (which == sizeof(names) / sizeof(names[0]) || __atomic_fetch_add(&records[which], 1, __ATOMIC_RELAXED) >= 4) return;
	vm_shared_region_t region = vm_shared_region_get(task);
	uint32_t slide = region ? region->sr_slide : 0;
	if (region) vm_shared_region_deallocate(region);
	printf("Pong UI crash: %s[%d] exception=%d code=0x%llx/0x%llx pc=0x%llx lr=0x%llx sp=0x%llx cache_slide=0x%x\n",
	    name, proc_pid(proc), exception, count ? code[0] : 0, count > 1 ? code[1] : 0,
	    (uint64_t)get_saved_state_pc(state), (uint64_t)get_saved_state_lr(state),
	    (uint64_t)get_saved_state_sp(state), slide);
	for (unsigned i = 0; i < sizeof(message_regs) / sizeof(message_regs[0]); i++) {
		user_addr_t address = get_saved_state_reg(state, message_regs[i]);
		char text[128] = { 0 };
		vm_size_t length = 0;
		if (address < 0x100000000ULL || address >= MACH_VM_MAX_ADDRESS ||
		    copyinstr(address, text, sizeof(text) - 1, &length) != 0 || length < 7) continue;
		bool printable = true;
		for (unsigned c = 0; c < 6; c++) printable &= text[c] >= 0x20 && text[c] < 0x7f;
		if (printable) printf("Pong UI crash: x%u text=%s\n", message_regs[i], text);
	}
	uint64_t fp = get_saved_state_fp(state), sp = get_saved_state_sp(state), frame[2];
	for (unsigned depth = 0; depth < 12; depth++) {
		if (fp < sp || fp - sp > 1024 * 1024 || fp >= MACH_VM_MAX_ADDRESS - sizeof(frame) ||
		    (fp & 15) || copyin(fp, frame, sizeof(frame)) != 0) break;
		printf("Pong UI crash: frame%u lr=0x%llx\n", depth, frame[1]);
		if (frame[0] <= fp) break;
		fp = frame[0];
	}
}

thread_t
pong_get_task_first_thread(task_t task, int *out_state, uint64_t *out_wait_event,
    uint64_t *out_continuation, uint64_t *frames, int max_frames, int *out_nframes)
{
	*out_state = 0;
	*out_wait_event = 0;
	*out_continuation = 0;
	*out_nframes = 0;

	if (task == TASK_NULL) {
		return THREAD_NULL;
	}

	task_lock(task);
	if (!task->active) {
		task_unlock(task);
		return THREAD_NULL;
	}

	thread_t th = (thread_t)(void *)queue_first(&task->threads);
	if (queue_end(&task->threads, (queue_entry_t)th)) {
		task_unlock(task);
		return THREAD_NULL;
	}

	thread_reference(th);
	task_unlock(task);

	*out_state = th->state;
	*out_wait_event = (uint64_t)th->wait_event;
	*out_continuation = th->continuation ? (uint64_t)VM_KERNEL_UNSLIDE(th->continuation) : 0;

	if (th->continuation != NULL) {
		if (max_frames > 0) {
			frames[0] = *out_continuation;
			*out_nframes = 1;
		}
	} else if (th->kernel_stack != 0) {
		vm_offset_t kstack_bottom = th->kernel_stack;
		vm_offset_t kstack_top = kstack_bottom + kernel_stack_size;
		arm_kernel_saved_state_t *kstate = &thread_get_kernel_state(th)->machine.ss;
		uint64_t fp = kstate->fp;
		uint64_t lr = kstate->lr;
		int count = 0;

		if (lr != 0 && count < max_frames) {
#if defined(HAS_APPLE_PAC)
			lr = (uint64_t)ptrauth_strip((void *)lr, ptrauth_key_return_address);
#endif
			frames[count++] = (uint64_t)VM_KERNEL_UNSLIDE(lr);
		}

		while (count < max_frames) {
			if (fp < kstack_bottom || fp + 16 > kstack_top || (fp & 7) != 0) {
				break;
			}
			uint64_t next_fp = *(uint64_t *)fp;
			uint64_t next_lr = *(uint64_t *)(fp + 8);
#if defined(HAS_APPLE_PAC)
			next_lr = (uint64_t)ptrauth_strip((void *)next_lr, ptrauth_key_return_address);
#endif
			next_lr = (uint64_t)VM_KERNEL_UNSLIDE(next_lr);
			if (next_lr == 0) {
				break;
			}
			frames[count++] = next_lr;
			if (next_fp <= fp || next_fp >= kstack_top) {
				break;
			}
			fp = next_fp;
		}
		*out_nframes = count;
	}

	return th;
}

extern int pong_msg_trace;
extern void *get_bsdtask_info(task_t);

#define PONG_MSG_TRACE_MAX_SLOTS 64

struct pong_msg_trace_slot {
	thread_t            thread;
	uint64_t            tid;
	mach_msg_id_t       msgh_id;
	uint32_t            timestamp_ms;
	int                 dst_pid;
	uint16_t            kobject_type;
	uint8_t             has_reply;
	uint8_t             is_kobject;
	uint8_t             is_transit;
	char                dst_comm[16];
};

static struct pong_msg_trace_slot pong_msg_slots[PONG_MSG_TRACE_MAX_SLOTS];

/* The trace prints ipc_object_type_t values. They are not the legacy IKOT_* numbers older kernels printed. */
static const char *
pong_kobject_type_name(uint16_t type)
{
	switch (type) {
	case IKOT_THREAD_CONTROL: return "thread_ctrl";
	case IKOT_TASK_CONTROL: return "task_ctrl";
	case IKOT_HOST: return "host";
	case IKOT_HOST_PRIV: return "host_priv";
	case IKOT_TASK_NAME: return "task_name";
	case IKOT_SEMAPHORE: return "semaphore";
	case IKOT_CLOCK: return "clock";
	case IKOT_IOKIT_IDENT: return "iokit_ident";
	case IKOT_NAMED_ENTRY: return "named_entry";
	case IKOT_IOKIT_CONNECT: return "iokit_conn";
	case IKOT_IOKIT_OBJECT: return "iokit_obj";
	case IKOT_FILEPORT: return "fileport";
	case IKOT_EVENTLINK: return "eventlink";
	case IKOT_TASK_INSPECT: return "task_inspect";
	default: return "kobj";
	}
}

void pong_msg_trace_send(thread_t th, mach_msg_header_t *hdr, ipc_port_t port);
void
pong_msg_trace_send(thread_t th, mach_msg_header_t *hdr, ipc_port_t port)
{
	if (!pong_msg_trace) {
		return;
	}
	if (th == THREAD_NULL || hdr == NULL || !IP_VALID(port)) {
		return;
	}
	task_t task = get_threadtask(th);
	if (task == TASK_NULL || task == kernel_task) {
		return;
	}
	void *bsd_info = get_bsdtask_info(task);
	if (!bsd_info) {
		return;
	}
	const char *comm = proc_name_address(bsd_info);
	if (!comm || (comm[0] != 'S' && comm[0] != 'b' && comm[0] != 'l')) {
		return;
	}
	if (strcmp(comm, "SpringBoard") != 0 && strcmp(comm, "backboardd") != 0 && strcmp(comm, "lsd") != 0) {
		return;
	}

	int slot_idx = -1;
	for (int i = 0; i < PONG_MSG_TRACE_MAX_SLOTS; i++) {
		if (pong_msg_slots[i].thread == th) {
			slot_idx = i;
			break;
		}
	}
	if (slot_idx < 0) {
		for (int i = 0; i < PONG_MSG_TRACE_MAX_SLOTS; i++) {
			if (os_atomic_cmpxchg(&pong_msg_slots[i].thread, THREAD_NULL, th, seq_cst)) {
				slot_idx = i;
				break;
			}
		}
	}
	if (slot_idx < 0) {
		slot_idx = (int)(((uintptr_t)th >> 4) % PONG_MSG_TRACE_MAX_SLOTS);
		pong_msg_slots[slot_idx].thread = th;
	}

	struct pong_msg_trace_slot *s = &pong_msg_slots[slot_idx];
	s->tid = th->thread_id;
	s->msgh_id = hdr->msgh_id;

	uint64_t now_ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	s->timestamp_ms = (uint32_t)(now_ns / 1000000ULL);

	s->has_reply = (hdr->msgh_local_port != MACH_PORT_NULL && MACH_PORT_VALID(hdr->msgh_local_port)) ? 1 : 0;
	s->is_transit = 0;

	if (ip_is_kobject(port)) {
		s->is_kobject = 1;
		s->kobject_type = (uint16_t)ip_type(port);
		s->dst_pid = 0;
		s->dst_comm[0] = '\0';
	} else {
		s->is_kobject = 0;
		s->kobject_type = 0;
		s->dst_pid = -1;
		s->dst_comm[0] = '\0';

		if (ip_in_a_space(port)) {
			ipc_space_t dst_space = ip_get_receiver(port);
			if (dst_space != IS_NULL && dst_space->is_task != TASK_NULL) {
				void *dst_bsd = get_bsdtask_info(dst_space->is_task);
				if (dst_bsd) {
					s->dst_pid = proc_pid(dst_bsd);
					strlcpy(s->dst_comm, proc_name_address(dst_bsd), sizeof(s->dst_comm));
				}
			}
		} else if (ip_is_special_reply_port(port)) {
			s->dst_pid = port->ip_pid;
			strlcpy(s->dst_comm, "srp", sizeof(s->dst_comm));
		} else if (ip_in_transit(port)) {
			s->is_transit = 1;
			ipc_port_t dest = ip_get_destination(port);
			bool resolved = false;
			int hops = 0;
			while (hops < 8 && dest != IP_NULL && IP_VALID(dest) && ip_active(dest)) {
				if (!ip_mq_lock_try(dest)) {
					break;
				}
				hops++;
				if (ip_is_kobject(dest)) {
					s->is_kobject = 1;
					s->kobject_type = (uint16_t)ip_type(dest);
					s->dst_pid = 0;
					strlcpy(s->dst_comm, "kobj", sizeof(s->dst_comm));
					ip_mq_unlock(dest);
					resolved = true;
					break;
				}
				if (ip_in_a_space(dest)) {
					ipc_space_t dst_space = ip_get_receiver(dest);
					if (dst_space != IS_NULL && dst_space->is_task != TASK_NULL) {
						void *dst_bsd = get_bsdtask_info(dst_space->is_task);
						if (dst_bsd) {
							s->dst_pid = proc_pid(dst_bsd);
							strlcpy(s->dst_comm, proc_name_address(dst_bsd), sizeof(s->dst_comm));
							resolved = true;
						}
					}
					ip_mq_unlock(dest);
					break;
				}
				if (ip_is_special_reply_port(dest)) {
					s->dst_pid = dest->ip_pid;
					strlcpy(s->dst_comm, "srp", sizeof(s->dst_comm));
					ip_mq_unlock(dest);
					resolved = true;
					break;
				}
				if (ip_in_transit(dest)) {
					ipc_port_t next = ip_get_destination(dest);
					ip_mq_unlock(dest);
					dest = next;
				} else {
					ip_mq_unlock(dest);
					break;
				}
			}
			if (!resolved && s->dst_comm[0] == '\0') {
				s->dst_pid = -1;
				strlcpy(s->dst_comm, "in_transit", sizeof(s->dst_comm));
			}
		} else if (ip_in_limbo(port)) {
			s->dst_pid = -1;
			strlcpy(s->dst_comm, "in_limbo", sizeof(s->dst_comm));
		}
	}
}

extern void pong_ramoops_diagnostic_write(const char *, int);
extern const char *pong_thread_get_wmesg(thread_t);

void pong_dump_task_threads_pmsg(task_t task, const char *comm, int pid, uint32_t snap_sec);
void
pong_dump_task_threads_pmsg(task_t task, const char *comm, int pid, uint32_t snap_sec)
{
	if (task == TASK_NULL || comm == NULL) {
		return;
	}

	task_lock(task);
	if (!task->active) {
		task_unlock(task);
		return;
	}

	thread_t th_list[32];
	uint32_t nth = 0;
	thread_t th = THREAD_NULL;

	queue_iterate(&task->threads, th, thread_t, task_threads) {
		if (nth < 32) {
			thread_reference(th);
			th_list[nth++] = th;
		}
	}
	task_unlock(task);

	for (uint32_t i = 0; i < nth; i++) {
		thread_t cur_th = th_list[i];
		int th_state = cur_th->state;
		uint64_t wait_event = (uint64_t)cur_th->wait_event;
		uint64_t continuation = cur_th->continuation ? (uint64_t)VM_KERNEL_UNSLIDE(cur_th->continuation) : 0;

		const char *wmesg = pong_thread_get_wmesg(cur_th);

		const char *state_str = "UNK";
		if (th_state & 0x01 /* TH_WAIT */) {
			state_str = "WAIT";
		} else if (th_state & 0x04 /* TH_RUN */) {
			state_str = "RUN";
		} else if (th_state & 0x02 /* TH_SUSP */) {
			state_str = "SUSP";
		}

		uint64_t kframes[4] = { 0 };
		int nkframes = 0;
		if (continuation != 0) {
			kframes[0] = continuation;
			nkframes = 1;
		} else if (cur_th->kernel_stack != 0) {
			vm_offset_t kstack_bottom = cur_th->kernel_stack;
			vm_offset_t kstack_top = kstack_bottom + kernel_stack_size;
			arm_kernel_saved_state_t *kstate = &thread_get_kernel_state(cur_th)->machine.ss;
			uint64_t fp = kstate->fp;
			uint64_t lr = kstate->lr;
			if (lr != 0) {
#if defined(HAS_APPLE_PAC)
				lr = (uint64_t)ptrauth_strip((void *)lr, ptrauth_key_return_address);
#endif
				kframes[nkframes++] = (uint64_t)VM_KERNEL_UNSLIDE(lr);
			}
			while (nkframes < 4) {
				if (fp < kstack_bottom || fp + 16 > kstack_top || (fp & 7) != 0) {
					break;
				}
				uint64_t next_fp = *(uint64_t *)fp;
				uint64_t next_lr = *(uint64_t *)(fp + 8);
#if defined(HAS_APPLE_PAC)
				next_lr = (uint64_t)ptrauth_strip((void *)next_lr, ptrauth_key_return_address);
#endif
				next_lr = (uint64_t)VM_KERNEL_UNSLIDE(next_lr);
				if (next_lr == 0) break;
				kframes[nkframes++] = next_lr;
				if (next_fp <= fp || next_fp >= kstack_top) break;
				fp = next_fp;
			}
		}

		uint64_t user_pc = 0;
		uint64_t user_lr = 0;
		const arm_saved_state_t *ustate = get_user_regs(cur_th);
		if (ustate != NULL && is_saved_state64(ustate)) {
			user_pc = (uint64_t)get_saved_state_pc(ustate);
			user_lr = (uint64_t)get_saved_state_lr(ustate);
		}

		char line[384];
		int n = snprintf(line, sizeof(line),
		    "[SNAP %us] %s[%d] th#%u st=%s ev=0x%llx wm='%s' u_pc=0x%llx u_lr=0x%llx",
		    snap_sec, comm, pid, i, state_str, wait_event, wmesg, user_pc, user_lr);
		if (n > 0 && n < (int)sizeof(line) && nkframes > 0) {
			int used = snprintf(line + n, sizeof(line) - (size_t)n, " k_bt=[");
			if (used > 0 && n + used < (int)sizeof(line)) {
				n += used;
				for (int f = 0; f < nkframes; f++) {
					used = snprintf(line + n, sizeof(line) - (size_t)n, "%s0x%llx", (f > 0 ? "," : ""), kframes[f]);
					if (used > 0 && n + used < (int)sizeof(line)) {
						n += used;
					}
				}
				used = snprintf(line + n, sizeof(line) - (size_t)n, "]");
				if (used > 0 && n + used < (int)sizeof(line)) {
					n += used;
				}
			}
		}
		if (n > 0 && n < (int)sizeof(line)) {
			line[n++] = '\n';
			line[n] = '\0';
		}
		if (n > 0) {
			pong_ramoops_diagnostic_write(line, n < (int)sizeof(line) ? n : (int)sizeof(line) - 1);
		}

		if (pong_msg_trace &&
		    (strcmp(comm, "SpringBoard") == 0 ||
		     strcmp(comm, "backboardd") == 0 ||
		     strcmp(comm, "lsd") == 0)) {
			struct pong_msg_trace_slot *ts = NULL;
			for (int s = 0; s < PONG_MSG_TRACE_MAX_SLOTS; s++) {
				if (pong_msg_slots[s].thread == cur_th) {
					ts = &pong_msg_slots[s];
					break;
				}
			}
			if (ts && ts->timestamp_ms > 0) {
				char tline[192];
				int tn;
				if (ts->is_kobject) {
					tn = snprintf(tline, sizeof(tline),
					    "[PONG_TRACE] %s[%d] th#%u last_snd id=0x%x dst=%s(%u)%s rep=%u +%ums\n",
					    comm, pid, i, ts->msgh_id, pong_kobject_type_name(ts->kobject_type),
					    ts->kobject_type, ts->is_transit ? "(tr)" : "", ts->has_reply, ts->timestamp_ms);
				} else if (ts->dst_comm[0] != '\0') {
					if (ts->dst_pid >= 0) {
						tn = snprintf(tline, sizeof(tline),
						    "[PONG_TRACE] %s[%d] th#%u last_snd id=0x%x dst=%s[%d]%s rep=%u +%ums\n",
						    comm, pid, i, ts->msgh_id, ts->dst_comm, ts->dst_pid,
						    ts->is_transit ? "(tr)" : "", ts->has_reply, ts->timestamp_ms);
					} else {
						tn = snprintf(tline, sizeof(tline),
						    "[PONG_TRACE] %s[%d] th#%u last_snd id=0x%x dst=%s rep=%u +%ums\n",
						    comm, pid, i, ts->msgh_id, ts->dst_comm,
						    ts->has_reply, ts->timestamp_ms);
					}
				} else {
					tn = snprintf(tline, sizeof(tline),
					    "[PONG_TRACE] %s[%d] th#%u last_snd id=0x%x dst=none rep=%u +%ums\n",
					    comm, pid, i, ts->msgh_id, ts->has_reply, ts->timestamp_ms);
				}
				if (tn > 0) {
					pong_ramoops_diagnostic_write(tline, tn < (int)sizeof(tline) ? tn : (int)sizeof(tline) - 1);
				}
			}

			ipc_object_t rcv_obj = cur_th->ith_object;
			mach_port_name_t rcv_name = cur_th->ith_receiver_name;
			if (IPC_OBJECT_VALID(rcv_obj) && (th_state & 0x01 /* TH_WAIT */)) {
				ipc_object_type_t otype = io_type(rcv_obj);
				if (io_is_any_port_type(otype)) {
					ipc_port_t rport = ip_object_to_port(rcv_obj);
					const char *ptype = "PORT";
					if (ip_is_special_reply_port(rport)) {
						ptype = "SRP";
					} else if (ip_is_reply_port(rport)) {
						ptype = "RP";
					}

					int link = rport->ip_sync_link_state;
					char link_buf[64] = "NONE";
					if (link == PORT_SYNC_LINK_PORT /* 1 */) {
						ipc_port_t inh_port = rport->ip_sync_inheritor_port;
						if (inh_port != IP_NULL && IP_VALID(inh_port) && ip_active(inh_port)) {
							if (ip_is_kobject(inh_port)) {
								snprintf(link_buf, sizeof(link_buf), "PORT(kobj:%u)", ip_type(inh_port));
							} else if (ip_in_a_space(inh_port)) {
								/* ip_get_receiver() asserts the port lock, which is not held here: raw read, as ip_in_space_noauth() */
								void *inh_raw = ptrauth_strip(*(void **)&inh_port->ip_receiver, ptrauth_key_process_independent_data);
								ipc_space_t inh_sp = (ipc_space_t)inh_raw;
								if (inh_sp && inh_sp->is_task) {
									void *inh_bsd = get_bsdtask_info(inh_sp->is_task);
									if (inh_bsd) {
										snprintf(link_buf, sizeof(link_buf), "PORT(%s[%d])",
										    proc_name_address(inh_bsd), proc_pid(inh_bsd));
									} else {
										snprintf(link_buf, sizeof(link_buf), "PORT(task)");
									}
								} else {
									snprintf(link_buf, sizeof(link_buf), "PORT(sp)");
								}
							} else {
								snprintf(link_buf, sizeof(link_buf), "PORT(0x%llx)", (uint64_t)VM_KERNEL_UNSLIDE(inh_port));
							}
						} else {
							snprintf(link_buf, sizeof(link_buf), "PORT(null)");
						}
					} else if (link == PORT_SYNC_LINK_WORKLOOP_KNOTE /* 2 */) {
						strlcpy(link_buf, "WL_KN", sizeof(link_buf));
					} else if (link == PORT_SYNC_LINK_WORKLOOP_STASH /* 3 */) {
						strlcpy(link_buf, "WL_TS", sizeof(link_buf));
					} else if (link == PORT_SYNC_LINK_NO_LINKAGE /* 4 */) {
						strlcpy(link_buf, "NO_LINK", sizeof(link_buf));
					} else if (link == PORT_SYNC_LINK_RCV_THREAD /* 5 */) {
						strlcpy(link_buf, "RCV_TH", sizeof(link_buf));
					}

					char wline[192];
					int wn = snprintf(wline, sizeof(wline),
					    "[PONG_WAIT] %s[%d] th#%u rcv_port=0x%llx name=0x%x type=%s link=%s\n",
					    comm, pid, i, (uint64_t)VM_KERNEL_UNSLIDE(rport), rcv_name, ptype, link_buf);
					if (wn > 0) {
						pong_ramoops_diagnostic_write(wline, wn < (int)sizeof(wline) ? wn : (int)sizeof(wline) - 1);
					}
				} else {
					char wline[192];
					int wn = snprintf(wline, sizeof(wline),
					    "[PONG_WAIT] %s[%d] th#%u rcv_port=0x%llx name=0x%x type=PSET link=NONE\n",
					    comm, pid, i, (uint64_t)VM_KERNEL_UNSLIDE(rcv_obj), rcv_name);
					if (wn > 0) {
						pong_ramoops_diagnostic_write(wline, wn < (int)sizeof(wline) ? wn : (int)sizeof(wline) - 1);
					}
				}
			}
		}

		thread_deallocate(cur_th);
	}
}
#endif
