#include <pexpert/arm64/board_config.h>
#if defined(PONG) && (DEVELOPMENT || DEBUG) && !SECURE_KERNEL
/*
 * Stand-ins for the two closed security policies user space cannot do
 * without: AMFI and the Sandbox. On a device they are kexts that register
 * MAC policies of those names; system software talks to them through
 * __mac_syscall() and relies on what they decide.
 *
 * Neither stand-in is a security mechanism. This kernel runs whatever it is
 * given (see libkern/amfi/miniamfi.c); these only give the answers the iOS
 * user space needs in order to run at all:
 *
 *   AMFI     The binaries of the operating system carry ad hoc signatures
 *            (no certificate chain); on a device AMFI finds their hashes
 *            in the trust cache and flags them as platform binaries.
 *            launchd panics if a system daemon is not one. There is no
 *            trust cache here, so every ad hoc signed binary is taken for
 *            a platform binary. Unsigned programs (our own) are not.
 *
 *   Sandbox  Every query (may this process look up that service?) is
 *            answered "allowed", and every request to apply a profile
 *            succeeds without applying anything. The one question with
 *            an answer of its own is which container a process is in.
 */

#include <sys/param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/codesign.h>
#include <sys/errno.h>
#include <sys/kpi_socket.h>
#include <sys/priv.h>
#include <sys/proc_internal.h>
#include <sys/random.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/ubc_internal.h>
#include <sys/vnode_internal.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/startup.h>
#include <kern/task.h>
#include <kern/kalloc.h>
#include <kern/cs_blobs.h>
#include <mach/vm_param.h>
#include <vm/vm_kern_xnu.h>
#include <vm/vm_map_xnu.h>
#include <security/mac_framework.h>
#include <security/mac_policy.h>

void minimac_policy_init(void);

static int
miniamfi_vnode_check_signature(__unused struct vnode *vp, __unused struct label *label, __unused cpu_type_t cpu_type,
    struct cs_blob *cs_blob, unsigned int *cs_flags, __unused unsigned int *signer_type, __unused int flags,
    __unused unsigned int platform, __unused char **fatal_failure_desc, __unused size_t *fatal_failure_desc_len)
{
	if (cs_blob == NULL) {
		return 0;
	}
	/*
	 * Accepting a signature is what marks the process as signed; the
	 * kernel consults the signature of a process only when that is set.
	 */
	*cs_flags |= CS_SIGNED;
	if (*cs_flags & CS_ADHOC) {
		*cs_flags |= CS_PLATFORM_BINARY;
	}
	/* Darwin24 consumers query CS_OPS_VALIDATION_CATEGORY in addition to
	 * CS_PLATFORM_BINARY. Describe the policy above consistently rather
	 * than leaving a successfully classified development blob INVALID. */
	if (*cs_flags & CS_PLATFORM_BINARY) {
		return csblob_set_validation_category(cs_blob, CS_VALIDATION_CATEGORY_PLATFORM);
	}
	return csblob_set_validation_category(cs_blob, CS_VALIDATION_CATEGORY_NONE);
}

/* 22H374 libxpc calls amfi_launch_constraint_matches_process, mac syscall
 * 0x66. Its request is { audit_token[8], DER pointer, uint32 length/pad,
 * result pointer, uint32 result size/pad }; the result is uint32 + 1024
 * bytes of explanation. iOS16's 0x5a/0x60 adapter has no such request.
 *
 * Under the explicitly selected amfi_get_out_of_my_way development policy,
 * additional launch constraints are disabled. Report that policy, not an
 * Apple signature/trust-cache verification. Bad user memory, malformed DER
 * envelope, dead targets and reused PIDs still fail normally. */
#define AMFI_SYSCALL_MATCH_LAUNCH_CONSTRAINT 0x66

static int
miniamfi_match_launch_constraint(user_addr_t argument)
{
	struct {
		audit_token_t token;
		user_addr_t constraint;
		uint32_t constraint_size, reserved;
		user_addr_t result;
		uint32_t result_size, reserved_result;
	} request;
	struct { uint32_t error; char explanation[1024]; } result = { 0 };
	_Static_assert(sizeof(request) == 0x40, "22H374 launch constraint request");
	_Static_assert(sizeof(result) == 0x404, "22H374 launch constraint result");
	uint32_t enabled = 0;
	if (!PE_parse_boot_argn("amfi_get_out_of_my_way", &enabled, sizeof(enabled)) || !enabled)
		return ENOPOLICY;
	int error = copyin(argument, &request, sizeof(request));
	if (error) return error;
	if (request.constraint == USER_ADDR_NULL || request.result == USER_ADDR_NULL ||
	    request.constraint_size < 2 || request.constraint_size > 16384 ||
	    request.result_size != sizeof(result)) return EINVAL;
	proc_t target = proc_find((pid_t)request.token.val[5]);
	if (target == PROC_NULL) return ESRCH;
	bool current = (uint32_t)proc_pidversion(target) == request.token.val[7];
	proc_rele(target);
	if (!current) return ESRCH;
	/* Read the complete bounded input so inaccessible trailing pages do not
	 * appear accepted. Only DER framing is needed when constraints are off. */
	uint8_t *der = kalloc_data(request.constraint_size, Z_WAITOK);
	if (!der) return ENOMEM;
	error = copyin(request.constraint, der, request.constraint_size);
	if (!error) {
		uint32_t header = 2, length = der[1];
		if (length & 0x80) {
			uint32_t count = length & 0x7f;
			if (count == 0 || count > 4 || count > request.constraint_size - 2) {
				error = EINVAL;
			} else {
				header += count;
				length = 0;
				for (uint32_t i = 0; i < count; i++) length = (length << 8) | der[2 + i];
			}
		}
		/* CoreEntitlements also uses constructed application tags. Do not
		 * assume that a versioned CE dictionary is a universal SEQUENCE. */
		if (!error && (length != request.constraint_size - header ||
		    !(der[0] & 0x20) || (der[0] & 0x1f) == 0x1f)) error = EINVAL;
	}
	kfree_data(der, request.constraint_size);
	if (error) return error;
	strlcpy(result.explanation, "Pong development boot: launch constraints disabled by amfi_get_out_of_my_way=1",
	    sizeof(result.explanation));
	error = copyout(&result, request.result, sizeof(result));
	static uint32_t reported;
	if (!error && __atomic_fetch_add(&reported, 1, __ATOMIC_RELAXED) == 0)
		printf("Pong AMFI: Darwin24 XPC launch-constraint development policy active\n");
	return error;
}

/*
 * dyld asks AMFI what it may do for the process it is starting (request 0x5a, "check dyld
 * policy"): the argument is { flags in, pointer to flags out }. Everything is allowed --
 * @paths, the DYLD_* variables, inserted libraries and interposing -- which is what lets
 * our own library be loaded into stock daemons (DYLD_INSERT_LIBRARIES).
 */
#define AMFI_SYSCALL_CHECK_DYLD_POLICY  0x5a
#define AMFI_DYLD_OUTPUT_ALLOW_ALL      0xffULL

/*
 * Request 0x60, "query boot-arg state" (amfi_interface_query_bootarg_state() in libamfi): the
 * argument points to 64 bits of flags, one for each boot-arg that switches a part of AMFI off
 * (amfi_get_out_of_my_way and its kin). ExtensionKit asks, and unless one of the bits 0x86 is set
 * it wants the signature of the system's table of extension points
 * (/System/Library/xpc/extensions.plist.sig) verified by AMFI's IOKit service. There is no such
 * service here ("Unable to find AMFI"); the table is then not read and LaunchServices knows no
 * extension point: every application extension is refused when the applications are registered
 * ("does not correspond to a known extension point"), pkd cannot make a record for any extension
 * point, and Shortcuts dies on a nil one. Nothing is enforced by this kernel, so that is what it
 * says. (Which of the three bits stands for which boot-arg is not known; ExtensionKit takes any
 * of them.)
 */
#define AMFI_SYSCALL_QUERY_BOOTARG_STATE 0x60
#define AMFI_BOOTARG_STATE_NOT_ENFORCING 0x86ULL

static int
miniamfi_policy_syscall(__unused struct proc *p, int call, user_addr_t arg)
{
	struct {
		uint64_t input_flags;
		user_addr_t output_flags;
	} args;
	uint64_t flags = AMFI_DYLD_OUTPUT_ALLOW_ALL;
	uint64_t state = AMFI_BOOTARG_STATE_NOT_ENFORCING;
	int error;

	if (call == AMFI_SYSCALL_MATCH_LAUNCH_CONSTRAINT) {
		return miniamfi_match_launch_constraint(arg);
	}
	if (call == AMFI_SYSCALL_QUERY_BOOTARG_STATE) {
		return copyout(&state, arg, sizeof(state));
	}
	if (call != AMFI_SYSCALL_CHECK_DYLD_POLICY) {
		return ENOPOLICY;               /* what user space got before there was a handler */
	}
	error = copyin(arg, &args, sizeof(args));
	if (error == 0) {
		error = copyout(&flags, args.output_flags, sizeof(flags));
	}
	return error;
}

/*
 * The policy tables name only the hooks they answer. Between versions 87 and 93 nine reserved slots became
 * hooks (cryptex grafts, rename swap, data protection class, remount flags, lookup postflight, I/O policy);
 * all of them only refuse, notify or clamp, so a policy without them allows. A later version needs the same look.
 */
_Static_assert(MAC_POLICY_OPS_VERSION == 93 && sizeof(struct mac_policy_ops) == 335 * sizeof(void *),
    "check the MAC hooks that are new in this version");

static const struct mac_policy_ops miniamfi_ops = {
	.mpo_vnode_check_signature = miniamfi_vnode_check_signature,
	.mpo_policy_syscall = miniamfi_policy_syscall,
};

SECURITY_READ_ONLY_LATE(static struct mac_policy_conf) miniamfi_conf = {
	.mpc_name = "AMFI",
	.mpc_fullname = "Apple Mobile File Integrity (stand-in)",
	.mpc_ops = &miniamfi_ops,
};
SECURITY_READ_ONLY_LATE(static mac_policy_handle_t) miniamfi_handle;

/*
 * Request 4, "container path of a process": sandbox_container_path_for_pid() and
 * sandbox_container_path_for_audit_token() of libsystem_sandbox. The argument is
 * { pid, version of the pid, buffer, its size, whether the version is to be compared }.
 *
 * On a device the Sandbox learns the container when the program is executed (it asks
 * containermanagerd) and confines the process to it. Nothing is confined here, but the question
 * is still asked and the answer matters: an application extension hosted by PlugInKit does not
 * run without a container. It gives the buffer a "?" to start with and wants a longer string
 * back, else "plugin has invalid sandbox or container" (-[PKService checkEnvironment:]) -- the
 * end of every Intents extension while this request "succeeded" without writing anything.
 *
 * Whoever starts a program that lives in a container -- RunningBoard an application, pkd an
 * extension -- has had the path from containermanagerd and passes it in the environment as
 * CFFIXED_USER_HOME, which is where Foundation takes the home directory from. So that is the
 * answer: it is looked up among the strings exec left at the top of the stack of the process.
 * A process without the variable has no container. Report ENOENT and clear the
 * output instead of claiming success with the caller's untouched stack bytes.
 * In 20G81, syncdefaultsd uses a successful result as a UTF-8 path before
 * constructing an NSURL; an undefined result aborts the daemon instead of
 * taking its existing uncontainerized-store fallback.
 */
#define SANDBOX_SYSCALL_CONTAINER_PATH  4
#define SANDBOX_CONTAINER_VARIABLE      "CFFIXED_USER_HOME="

static int
minisandbox_container_path(user_addr_t arg)
{
	struct {
		int64_t     pid;
		uint64_t    pidversion;
		user_addr_t buffer;
		user_size_t size;
		uint64_t    check_pidversion;
	} args;
	const size_t prefix_len = sizeof(SANDBOX_CONTAINER_VARIABLE) - 1;
	proc_t p;
	task_t task;
	vm_map_t map;
	vm_map_copy_t copy = NULL;
	vm_offset_t strings = 0;
	vm_size_t strings_size;
	user_addr_t user_stack;
	size_t argslen, len;
	const char *s, *end;
	int error;

	error = copyin(arg, &args, sizeof(args));
	if (error) {
		return error;
	}
	if (args.size == 0) {
		return ENAMETOOLONG;
	}
	const char empty = 0;
	error = copyout(&empty, args.buffer, sizeof(empty));
	if (error) {
		return error;
	}
	if (args.pid <= 0 || args.pid > INT_MAX) {
		return ESRCH;
	}
	p = proc_find((int)args.pid);
	if (p == PROC_NULL) {
		return ESRCH;
	}
	if (args.check_pidversion && (uint64_t)proc_pidversion(p) != args.pidversion) {
		proc_rele(p);
		return ESRCH;
	}
	user_stack = p->user_stack;
	argslen = p->p_argslen;
	task = proc_task(p);
	if (user_stack == 0 || argslen == 0 || task == TASK_NULL) {
		proc_rele(p);
		return ENOENT;
	}
	if (argslen > ARG_MAX || argslen > user_stack) {
		proc_rele(p);
		return EINVAL;
	}
	/* the same way as sysctl_procargsx(): the task keeps the map alive once the process is let go */
	task_reference(task);
	proc_rele(p);
	map = get_task_map_reference(task);
	task_deallocate(task);
	if (map == VM_MAP_NULL) {
		return ESRCH;
	}
	strings_size = vm_map_round_page(argslen, vm_map_page_mask(map));
	if (strings_size > user_stack) {
		vm_map_deallocate(map);
		return EINVAL;
	}
	if (kmem_alloc(kernel_map, &strings, strings_size, KMA_DATA_SHARED | KMA_ZERO, VM_KERN_MEMORY_BSD) != KERN_SUCCESS) {
		vm_map_deallocate(map);
		return ENOMEM;
	}
	if (vm_map_copyin(map, (vm_map_address_t)(user_stack - strings_size), strings_size, FALSE, &copy) != KERN_SUCCESS) {
		copy = NULL;
	}
	vm_map_deallocate(map);
	if (copy == NULL || vm_map_copy_overwrite(kernel_map, strings, copy, strings_size, FALSE) != KERN_SUCCESS) {
		if (copy != NULL) {
			vm_map_copy_discard(copy);
		}
		kmem_free(kernel_map, strings, strings_size);
		return EFAULT;                  /* the process is exiting or unmapped its argument strings */
	}

	end = (const char *)(strings + strings_size);
	error = ENOENT;
	for (s = end - argslen; s < end; s += len + 1) {
		len = strnlen(s, end - s);
		if (len > prefix_len && s + len < end && strncmp(s, SANDBOX_CONTAINER_VARIABLE, prefix_len) == 0) {
			s += prefix_len;
			len -= prefix_len;
			/* Only the actual absolute container home is a successful answer. */
			error = s[0] != '/' ? EINVAL :
			    (len < args.size ? copyout(s, args.buffer, len + 1) : ENAMETOOLONG);
			break;
		}
	}
	kmem_free(kernel_map, strings, strings_size);
	return error;
}

/* Which request numbers have been seen: one log line each, to learn what user space asks for (27 goes up to 264;
 * the last bit stands for everything above). */
static uint64_t minisandbox_seen[8];

/*
 * Two requests of 27 (18.7 has neither) for which 0 would be a made-up answer. The iPad kernel of 27.3.1 answers:
 * 87, is this open file in this storage class: one byte copied out, or ENOENT for a file whose class it does not know,
 *     which is every file here. libsystem_sandbox reads 0 without the byte as a definite "no".
 * 89, register app data protection: ENOTSUP, the kernel has no such request.
 */
#define SANDBOX_SYSCALL_CHECK_STORAGE_CLASS     87
#define SANDBOX_SYSCALL_APP_DATA_PROTECTION     89

static int
minisandbox_answer(int call)
{
	switch (call) {
	case SANDBOX_SYSCALL_CHECK_STORAGE_CLASS:
		return ENOENT;
	case SANDBOX_SYSCALL_APP_DATA_PROTECTION:
		return ENOTSUP;
	default:
		return 0;
	}
}

static int
minisandbox_policy_syscall(struct proc *p, int call, user_addr_t arg)
{
	const unsigned n = MIN((unsigned)call, 8 * 64 - 1u);

	if ((minisandbox_seen[n / 64] & (1ULL << (n % 64))) == 0) {
		minisandbox_seen[n / 64] |= 1ULL << (n % 64);
		printf("minisandbox: request %d (first seen from %s[%d]): %s\n", call, p->p_comm, proc_getpid(p),
		    call == SANDBOX_SYSCALL_CONTAINER_PATH ? "answered" :
			minisandbox_answer(call) ? "refused" : "allowed");
	}
	if (call == SANDBOX_SYSCALL_CONTAINER_PATH) {
		return minisandbox_container_path(arg);
	}
	return minisandbox_answer(call);
}

/*
 * Privileges for processes that are not root. On a device the sandbox hands them out by
 * entitlement: a privilege is granted to a process whose code signature has the entitlement
 * that goes with it. The table is the same pairing: the names are the entitlements iOS's own
 * programs carry for them (dasd "vm-pressure-level", symptomsd and aggregated
 * com.apple.private.network.statistics, mediaserverd and mDNSResponder
 * com.apple.private.network.socket-delegate -- without which NECP said "does not hold the
 * necessary entitlement to delegate network traffic" -- and so on).
 *
 * That NECP line is worth knowing for what it is NOT: it costs nothing. The macro that prints it
 * (bsd/net/necp.c, NECP_VERIFY_DELEGATION_ENTITLEMENT) only breaks out of the parameter it was
 * reading, so the delegation is dropped and the policy is matched against the caller itself; no
 * error is returned and no connection is refused. A session where trustd prints it four hundred
 * times is a session where trustd's own connections all go through. A stock iPhone prints it too.
 * It is noise, not a wall -- do not go looking for a daemon's missing network behind it.
 *
 *   PRIV_WORK_INTERVAL    is granted to every process, entitlement or not: telling the scheduler
 *                         about the work of drawing a frame. UIKit does it as soon as anything
 *                         scrolls, and takes a refusal for a programming error ("Failed to create
 *                         work interval"): SpringBoard died of it on the first swipe between
 *                         pages of the home screen.
 *
 * Whatever is refused is said once, to learn what there is. Boot-arg privs=0: only
 * PRIV_WORK_INTERVAL, as before.
 */
extern kern_return_t miniamfi_entitlement_boolean(struct proc *proc, const char *name);

static const struct {
	int priv;
	const char *entitlement;
} minisandbox_privileges[] = {
	{ PRIV_PROC_UUID_POLICY, "com.apple.private.kernel.uuid-policy" },
	{ PRIV_GLOBAL_PROC_INFO, "com.apple.private.kernel.global-proc-info" },
	{ PRIV_SYSTEM_OVERRIDE, "com.apple.private.kernel.system-override" },
	{ PRIV_HW_DEBUG_DATA, "com.apple.private.kernel.hw-debug-data" },
	{ PRIV_SELECTIVE_FORCED_IDLE, "com.apple.private.kernel.selective-forced-idle" },
	{ PRIV_DARKBOOT, "com.apple.private.kernel.darkboot" },
	{ PRIV_AUDIO_LATENCY, "com.apple.private.kernel.audio_latency" },
	{ PRIV_KTRACE_BACKGROUND, "com.apple.private.kernel.ktrace-background" },
	{ PRIV_SETPRIORITY_DARWIN_ROLE, "com.apple.private.kernel.setpriority-darwin-role" },
	{ PRIV_PACKAGE_EXTENSIONS, "com.apple.private.kernel.set-package-extensions" },
	{ PRIV_TRIM_ACTIVE_FILE, "com.apple.private.apfs.trim-active-file" },
	{ PRIV_PROC_CPUMON_OVERRIDE, "com.apple.private.kernel.override-cpumon" },
	{ PRIV_VM_PRESSURE, "vm-pressure-level" },
	{ PRIV_VM_JETSAM, "com.apple.private.kernel.jetsam" },
	{ PRIV_NET_PRIVILEGED_TRAFFIC_CLASS, "com.apple.private.network.privileged-traffic-class" },
	{ PRIV_NET_PRIVILEGED_SOCKET_DELEGATE, "com.apple.private.network.socket-delegate" },
	{ PRIV_NET_INTERFACE_CONTROL, "com.apple.private.network.interface-control" },
	{ PRIV_NET_PRIVILEGED_NETWORK_STATISTICS, "com.apple.private.network.statistics" },
	{ PRIV_NET_PRIVILEGED_NECP_POLICIES, "com.apple.private.necp.policies" },
	{ PRIV_NET_RESTRICTED_AWDL, "com.apple.private.network.awdl.restricted" },
	{ PRIV_NET_QOSMARKING_POLICY_OVERRIDE, "com.apple.private.network.qos-marking-policy-override" },
	{ PRIV_NET_RESTRICTED_MULTIPATH_EXTENDED, "com.apple.developer.networking.multipath_extended" },
	{ PRIV_NET_RESTRICTED_ROUTE_NC_READ, "com.apple.developer.networking.route_nc_read" },
	{ PRIV_NET_VALIDATED_RESOLVER, "com.apple.private.validated-resolver" },
	{ PRIV_NET_CUSTOM_PROTOCOL, "com.apple.developer.networking.custom-protocol" },
	{ PRIV_NET_PRIVILEGED_NECP_DROP_ALL_BYPASS, "com.apple.private.necp.drop_all_bypass" },
	{ PRIV_NET_PRIVILEGED_IPSEC_WAKE_PACKET, "com.apple.private.network.ipsec-wake-packet" },
	{ PRIV_NETINET_RESERVEDPORT, "com.apple.private.network.reserved-port" },
	{ PRIV_NETINET_TCP_KA_OFFLOAD, "com.apple.developer.networking.tcp_ka_offload" },
	{ PRIV_SKYWALK_REGISTER_USER_PIPE, "com.apple.private.skywalk.register-user-pipe" },
	{ PRIV_SKYWALK_REGISTER_KERNEL_PIPE, "com.apple.private.skywalk.register-kernel-pipe" },
	{ PRIV_SKYWALK_REGISTER_NET_IF, "com.apple.private.skywalk.register-net-if" },
	{ PRIV_SKYWALK_REGISTER_FLOW_SWITCH, "com.apple.private.skywalk.register-flow-switch" },
	{ PRIV_SKYWALK_OBSERVE_ALL, "com.apple.private.skywalk.observe-all" },
	{ PRIV_SKYWALK_OBSERVE_STATS, "com.apple.private.skywalk.observe-stats" },
	{ PRIV_VFS_OPEN_BY_ID, "com.apple.private.vfs.open-by-id" },
	{ PRIV_VFS_MOVE_DATA_EXTENTS, "com.apple.private.vfs.move-data-extents" },
	{ PRIV_VFS_SNAPSHOT, "com.apple.private.vfs.snapshot" },
	{ PRIV_VFS_DATALESS_RESOLVER, "com.apple.private.vfs.dataless-resolver" },
	{ PRIV_VFS_SETSIZE, "com.apple.private.vfs.setsize" },
};
static TUNABLE(uint32_t, minisandbox_by_entitlement, "privs", 1);

static int
minisandbox_priv_grant(kauth_cred_t cred, int priv)
{
	static int seen[32];
	static unsigned seen_count;
	proc_t proc = current_proc();

	if (priv == PRIV_WORK_INTERVAL) {
		return 0;
	}
	/* (the entitlements are the current process's: only for a question about its own credential) */
	for (unsigned i = 0; minisandbox_by_entitlement && cred == kauth_cred_get() &&
	    i < sizeof(minisandbox_privileges) / sizeof(minisandbox_privileges[0]); i++) {
		if (minisandbox_privileges[i].priv == priv) {
			if (miniamfi_entitlement_boolean(proc, minisandbox_privileges[i].entitlement) == KERN_SUCCESS) {
				return 0;
			}
			break;
		}
	}
	for (unsigned i = 0; i < seen_count; i++) {
		if (seen[i] == priv) {
			return EPERM;
		}
	}
	if (seen_count < sizeof(seen) / sizeof(seen[0])) {
		seen[seen_count++] = priv;
		printf("minisandbox: privilege %d refused to %s[%d] (first time)\n", priv, proc->p_comm,
		    proc_getpid(proc));
	}
	return EPERM;
}

/*
 * Values the kexts and the PMU driver of a device publish and the 27 user space reads. In 18.7 they stay unknown
 * (ENOENT), as they were. So they do for the kernel: clock_initialize_calendar() asks for the monotonic clock before
 * launchd is loaded, and would count sleep by it from then on.
 *
 * There is no PMU clock here. The three clock values are what CoreTime works out for itself on a device without one:
 * the continuous time, and the distance from it to the calendar.
 */
extern bool pong_user_is_27(void);      /* kern_exec.c */

enum {
	VALUE_DEVELOPER_MODE,
	VALUE_DEVELOPER_MODE_RESOLVED,
	VALUE_RESTRICTED_EXECUTION_MODE,
	VALUE_SANDBOX_SENTINEL,
	VALUE_CLOCK_USECS,
	VALUE_CLOCK_RATE,
	VALUE_CLOCK_OFFSET,
};

static int
minimac_value_27(__unused struct sysctl_oid *oidp, __unused void *arg1, int arg2, struct sysctl_req *req)
{
	/* CoreTime reads 8 bytes, or 16 when it wants to know when the clock was read. */
	struct { uint64_t usecs, mach_time; } now;
	uint64_t ns;
	int64_t offset, ignored;
	clock_sec_t secs;
	clock_usec_t usecs;
	int error, value = 1;

	if (!pong_user_is_27()) {
		return ENOENT;
	}
	switch (arg2) {
	case VALUE_DEVELOPER_MODE:
		value = developer_mode_state();
		return SYSCTL_OUT(req, &value, sizeof(value));
	case VALUE_DEVELOPER_MODE_RESOLVED:
		return SYSCTL_OUT(req, &value, sizeof(value));
	case VALUE_RESTRICTED_EXECUTION_MODE:
		value = 0;                      /* there is no such mode here; without an answer logd may redact its log */
		return SYSCTL_OUT(req, &value, sizeof(value));
	case VALUE_SANDBOX_SENTINEL: {
		/* the middle of the temporary names of libsystem_sandbox; one per boot */
		static uint32_t boot_random;
		uint32_t none = 0, fresh;
		char sentinel[sizeof(".sb-01234567")];

		read_random(&fresh, sizeof(fresh));
		__atomic_compare_exchange_n(&boot_random, &none, fresh | 1, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED);
		snprintf(sentinel, sizeof(sentinel), ".sb-%08x", boot_random);
		return SYSCTL_OUT(req, sentinel, sizeof(sentinel));
	}
	case VALUE_CLOCK_RATE:
		now.usecs = 1;                  /* the step of the value below; the counter itself is finer */
		return SYSCTL_OUT(req, &now.usecs, sizeof(now.usecs));
	default:
		break;
	}

	/* all three from one reading of the counter */
	clock_get_calendar_absolute_and_microtime(&secs, &usecs, &now.mach_time);
	absolutetime_to_nanoseconds(absolutetime_to_continuoustime(now.mach_time), &ns);
	now.usecs = ns / NSEC_PER_USEC;
	if (arg2 == VALUE_CLOCK_USECS) {
		return SYSCTL_OUT(req, &now, req->oldlen > sizeof(now.usecs) ? sizeof(now) : sizeof(now.usecs));
	}
	/* A new offset is taken and dropped: settimeofday() has already moved the calendar, and with it this value. */
	offset = (int64_t)secs * (int64_t)USEC_PER_SEC + (int64_t)usecs - (int64_t)now.usecs;
	error = SYSCTL_OUT(req, &offset, sizeof(offset));
	if (error == 0 && req->newptr != USER_ADDR_NULL) {
		error = SYSCTL_IN(req, &ignored, sizeof(ignored));
	}
	return error;
}

SYSCTL_DECL(_security_mac);
SYSCTL_NODE(_security_mac, OID_AUTO, amfi, CTLFLAG_RD | CTLFLAG_LOCKED, 0, "AMFI (stand-in)");
SYSCTL_NODE(_security_mac, OID_AUTO, sandbox, CTLFLAG_RD | CTLFLAG_LOCKED, 0, "Sandbox (stand-in)");
SYSCTL_PROC(_security_mac_amfi, OID_AUTO, developer_mode_status, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, VALUE_DEVELOPER_MODE, minimac_value_27, "I", "");
SYSCTL_PROC(_security_mac_amfi, OID_AUTO, developer_mode_resolved, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, VALUE_DEVELOPER_MODE_RESOLVED, minimac_value_27, "I", "");
SYSCTL_PROC(_security_mac_amfi, OID_AUTO, restricted_execution_mode_status, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, VALUE_RESTRICTED_EXECUTION_MODE, minimac_value_27, "I", "");
SYSCTL_PROC(_security_mac_sandbox, OID_AUTO, sentinel, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, VALUE_SANDBOX_SENTINEL, minimac_value_27, "A", "");
SYSCTL_PROC(_kern, OID_AUTO, monotonicclock_usecs, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, VALUE_CLOCK_USECS, minimac_value_27, "Q", "");
SYSCTL_PROC(_kern, OID_AUTO, monotonicclock_rate_usecs, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, VALUE_CLOCK_RATE, minimac_value_27, "Q", "");
SYSCTL_PROC(_kern, OID_AUTO, monotoniclock_offset_usecs, CTLTYPE_QUAD | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, VALUE_CLOCK_OFFSET, minimac_value_27, "Q", "");

static const struct mac_policy_ops minisandbox_ops = {
	.mpo_policy_syscall = minisandbox_policy_syscall,
	.mpo_priv_grant = minisandbox_priv_grant,
};

SECURITY_READ_ONLY_LATE(static struct mac_policy_conf) minisandbox_conf = {
	.mpc_name = "Sandbox",
	.mpc_fullname = "Seatbelt sandbox policy (stand-in)",
	.mpc_ops = &minisandbox_ops,
};
SECURITY_READ_ONLY_LATE(static mac_policy_handle_t) minisandbox_handle;

/* Called from kernel_bootstrap_thread() once the MAC framework is up. */
void
minimac_policy_init(void)
{
	uint32_t enabled = 0;
	if (!PE_parse_boot_argn("amfi_get_out_of_my_way", &enabled, sizeof(enabled)) || !enabled) return;
	mac_policy_register(&miniamfi_conf, &miniamfi_handle, NULL);
	mac_policy_register(&minisandbox_conf, &minisandbox_handle, NULL);
}

#endif
