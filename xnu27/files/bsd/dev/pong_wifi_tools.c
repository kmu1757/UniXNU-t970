/*
 * SM-T970: Wi-Fi without hands on the tablet.
 *
 *  1. `fwsave`: the firmware images uploaded with `fwput` (amss20.bin, m3.bin, bdwlan.elf, bdwlan.e05) are written to
 *     the writable Data volume, /private/var/mobile/Library/Pong/qca6390-<name>, read back and compared.
 *  2. At boot a thread waits for those files (the Data volume is mounted by Pong init, some tens of seconds in), loads
 *     them, and starts the Wi-Fi stack (pong_wifi_stack.c) by itself, so iOS can join a known network unattended.
 *     Boot argument pong_wifi_auto=0 turns this off. pong_fw_store_lookup() serves the loaded images to ws_fw_get().
 *  3. `nettest`: from a kernel thread, a DNS query (UDP, 1.1.1.1) and an HTTP request (TCP, port 80) with their times,
 *     into the Wi-Fi log (`wifilog`), so the connection can be judged without opening Safari.
 * The images are never shown: only names, lengths and results go to the log.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <sys/dirent.h>
#include <sys/vnode_if.h>
#include <libkern/OSAtomic.h>
#include <kern/debug.h>
#include <sys/vnode.h>
#include <sys/kauth.h>
#include <sys/mount.h>
#include <sys/proc.h>
#include <sys/socket.h>
#include <sys/kpi_socket.h>
#include <netinet/in.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/crc.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern int pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len);     /* pong_usb_ctl.c: fwput slots */
extern void pong_ramoops_diagnostic_write(const char *buf, int len);
extern int pong_wifi_stack_usb(char *reply, size_t reply_cap, int what);              /* pong_wifi_stack.c */
extern void native_wifi_logf(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

int pong_fw_store_lookup(const char *name, const uint8_t **data, uint32_t *len);
int pong_wifi_tools_usb(char *reply, size_t reply_cap, int what);
int pong_wifi_tools_nettest(char *reply, size_t cap, const char *args);
int pong_wifi_tools_fileget(char *reply, size_t cap, const char *args);
int pong_wifi_tools_fileraw(char *reply, size_t cap, const char *args, const uint8_t **data, uint32_t *len);
int pong_proc_diag_usb(char *reply, size_t cap, const char *cmd);
int pong_launch_policy_usb(char *reply, size_t cap, const char *args);
int pong_stackshot_usb(char *reply, size_t cap, const char *cmd);
extern int pong_publish_bare_accelerator(void);   /* iokit/Kernel/PongBareAccel.cpp */
void pong_exit_note(int pid, const char *name, int rv, uint32_t ns, uint64_t code, const char *why);
void pong_wifi_tools_init(void);
int pong_gpu_store_lookup(const char *name, const uint8_t **data, uint32_t *len);
int pong_gpu_tools_usb(char *reply, size_t cap, int what);
extern int pong_gpu_probe_usb(char *reply, size_t reply_cap, int mode);
extern int pong_gpu_gmu_gx(unsigned perf, char *reply, size_t cap);
extern int pong_t970_gpu_start(char *reply, size_t cap);
extern int pong_t970_gpu_selftest(char *reply, size_t cap);

#define FW_DIR       "/private/var/mobile/Library/Pong/qca6390-"
#define GPU_DIR      "/private/var/mobile/Library/Pong/gpu-"   /* the A650 firmware: a650_gmu.bin, a650_sqe.fw, a650_zap.elf */
#define FW_MAX       (8u << 20)
#define FW_COUNT     4u

static const char *const fw_names[FW_COUNT] = { "amss20.bin", "m3.bin", "bdwlan.elf", "bdwlan.e05" };

static struct {
	uint8_t *data[FW_COUNT];
	uint32_t len[FW_COUNT];
	volatile int loaded;            /* all FW_COUNT images are in data[] */
	volatile int nettest_busy;
	int auto_state;                 /* 0 off, 1 waiting for the files, 2 started the stack, 3 gave up */
	int auto_tries;
	int last_rc;
	int lp_rc;                      /* launch policy: -1 not written yet, else the write's error */
} wt = { .lp_rc = -1 };

static void
fw_path(char *out, size_t cap, const char *name)
{
	(void)snprintf(out, cap, "%s%s", strncmp(name, "a650_", 5) == 0 ? GPU_DIR : FW_DIR, name);
}

static int
fw_write(const char *name, const uint8_t *data, uint32_t len)
{
	char path[128];
	vfs_context_t ctx = vfs_context_create(NULL);
	vnode_t vp = NULLVP;
	int e;

	fw_path(path, sizeof(path), name);
	e = vnode_open(path, O_CREAT | O_TRUNC | FWRITE | O_NOFOLLOW, S_IRUSR | S_IWUSR, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);
	if (e == 0) {
		int resid = 0;
		int e2;

		e = vn_rdwr(UIO_WRITE, vp, (caddr_t)(uintptr_t)data, (int)len, 0, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT | IO_SYNC,
		    vfs_context_ucred(ctx), &resid, current_proc());
		if (e == 0 && resid != 0) {
			e = EIO;
		}
		e2 = vnode_close(vp, FWRITE, ctx);
		if (e == 0) {
			e = e2;
		}
	}
	vfs_context_rele(ctx);
	return e;
}

/* Reads one image into a new buffer; *out is the caller's (kfree_data with *outlen). */
static int
fw_read(const char *name, uint8_t **out, uint32_t *outlen)
{
	char path[128];
	vfs_context_t ctx = vfs_context_create(NULL);
	vnode_t vp = NULLVP;
	struct vnode_attr va;
	uint8_t *buf = NULL;
	uint32_t len = 0;
	int e;

	*out = NULL;
	*outlen = 0;
	fw_path(path, sizeof(path), name);
	e = vnode_open(path, FREAD | O_NOFOLLOW, 0, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);
	if (e == 0) {
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_data_size);
		e = vnode_getattr(vp, &va, ctx);
		if (e == 0 && (!VATTR_IS_SUPPORTED(&va, va_data_size) || va.va_data_size == 0 || va.va_data_size > FW_MAX)) {
			e = EFBIG;
		}
		if (e == 0) {
			len = (uint32_t)va.va_data_size;
			buf = kalloc_data(len, Z_WAITOK);
			if (!buf) {
				e = ENOMEM;
			}
		}
		if (e == 0) {
			int resid = 0;

			e = vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)len, 0, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT,
			    vfs_context_ucred(ctx), &resid, current_proc());
			if (e == 0 && resid != 0) {
				e = EIO;
			}
		}
		(void)vnode_close(vp, FREAD, ctx);
	}
	vfs_context_rele(ctx);
	if (e != 0) {
		if (buf) {
			kfree_data(buf, len);
		}
		return e;
	}
	*out = buf;
	*outlen = len;
	return 0;
}

/* All images from the Data volume into wt.data[]; on any failure nothing is kept. */
static int
fw_load_all(void)
{
	uint8_t *data[FW_COUNT] = { NULL };
	uint32_t len[FW_COUNT] = { 0 };
	int e = 0;

	for (uint32_t i = 0; i < FW_COUNT && e == 0; i++) {
		e = fw_read(fw_names[i], &data[i], &len[i]);
	}
	if (e != 0) {
		for (uint32_t i = 0; i < FW_COUNT; i++) {
			if (data[i]) {
				kfree_data(data[i], len[i]);
			}
		}
		return e;
	}
	for (uint32_t i = 0; i < FW_COUNT; i++) {
		wt.data[i] = data[i];
		wt.len[i] = len[i];
	}
	__atomic_store_n(&wt.loaded, 1, __ATOMIC_RELEASE);
	return 0;
}

int
pong_fw_store_lookup(const char *name, const uint8_t **data, uint32_t *len)
{
	if (!name || !__atomic_load_n(&wt.loaded, __ATOMIC_ACQUIRE)) {
		return -1;
	}
	for (uint32_t i = 0; i < FW_COUNT; i++) {
		if (strcmp(name, fw_names[i]) == 0) {
			if (data) {
				*data = wt.data[i];
			}
			if (len) {
				*len = wt.len[i];
			}
			return 0;
		}
	}
	return -1;
}

/* `fwsave`: every uploaded image to the Data volume, then read back and compared byte for byte. */
/* appends to reply without ever running past cap */
static size_t
fw_add(size_t cap, size_t n, int wrote)
{
	if (wrote < 0) {
		return n;
	}
	n += (size_t)wrote;
	return n < cap ? n : cap - 1;
}

static int
fw_save(char *reply, size_t cap)
{
	size_t n = 0;
	int bad = 0;

	n = fw_add(cap, n, snprintf(reply + n, cap - n, "fwsave:"));
	for (uint32_t i = 0; i < FW_COUNT; i++) {
		const uint8_t *data = NULL;
		uint32_t len = 0;
		uint8_t *back = NULL;
		uint32_t back_len = 0;
		int e;

		if (pong_fw_lookup(fw_names[i], &data, &len) != 0 || !data || !len) {
			n = fw_add(cap, n, snprintf(reply + n, cap - n, " %s missing", fw_names[i]));
			bad++;
			continue;
		}
		e = fw_write(fw_names[i], data, len);
		if (e == 0) {
			e = fw_read(fw_names[i], &back, &back_len);
			if (e == 0 && (back_len != len || memcmp(back, data, len) != 0)) {
				e = EIO;
			}
			if (back) {
				kfree_data(back, back_len);
			}
		}
		n = fw_add(cap, n, snprintf(reply + n, cap - n, " %s %u %s", fw_names[i], len, e ? "FAIL" : "ok"));
		if (e) {
			n = fw_add(cap, n, snprintf(reply + n, cap - n, "(%d)", e));
			bad++;
		}
	}
	(void)snprintf(reply + n, cap - n, "%s\n", bad ? " -> not saved" : " -> saved");
	return bad ? -1 : 0;
}

/*
 * Launch policy (launchd's own overrides file on the Data volume, as `launchctl disable` writes it): daemons that have nothing
 * to work with on this tablet and exit at once are disabled, so that a Mach lookup of their services fails instead of hanging.
 *   com.apple.fairplayd.A2  exits 0 at once (no FairPlayIOKit user client; ref/G986N-iOS userland/src/inject_fairplay.c). launchd
 *                           throttles the restarts, and a message to com.apple.fairplayd.versioned then waits: all five Settings
 *                           freezes on 11-14 were a thread blocked there holding an unfair lock the main thread needed.
 *   com.apple.bluetoothd    exits every 10 s (no Bluetooth transport yet); Settings > Bluetooth froze the same way.
 * Optional, off by default, not yet tried on the device: boot argument pong_lp_extra bit 0 also disables
 *   com.apple.spaceattributiond  restarted every 10 s on 11-14; StorageUI (Settings > General > iPad Storage) links its
 *                                framework, so that screen is the likeliest to freeze the same way.
 * and pong_lp_extra bit 1 (smooth session, 11-17) disables
 *   com.apple.PerfPowerServices  power logging; on half95m (11-17) it took 11 of 16 s of CPU during a drag and 53 of 70 s idle,
 *                                restarted once (PID 76 -> 3813), about as busy as backboardd. Its plxpclogger lookups then fail.
 *   com.apple.locationd     back in the root image for GPS / location (work/gps_camera_scope/DESIGN.md); kept disabled
 *                           unless boot argument pong_loc bit 0 (then dev.unixnu.pong.locd feeds it), so images without
 *                           pong_loc behave as before from their second boot on.
 * launchd reads the file when it starts, so this takes effect from the next boot. Boot argument pong_launch_policy=0 writes an
 * empty policy instead (everything enabled again on the boot after). ref/rui-gts7xlwifi package/BootWatchdogPolicy.c does the same.
 */
#define LP_DIR "/private/var/db/com.apple.xpc.launchd/"
static const char lp_head[] = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
    "<plist version=\"1.0\"><dict>";
static const char lp_jobs[] = "<key>com.apple.fairplayd.A2</key><true/>";
/* left out with boot argument pong_bt bit 0: bsd/dev/pong_bt.c then serves UART.SK (z101, not tried on the device) */
static const char lp_bt[] = "<key>com.apple.bluetoothd</key><true/>";
static const char lp_storage[] = "<key>com.apple.spaceattributiond</key><true/>";   /* pong_lp_extra bit 0 */
static const char lp_perf[] = "<key>com.apple.PerfPowerServices</key><true/>";     /* pong_lp_extra bit 1 */
static const char lp_loc[] = "<key>com.apple.locationd</key><true/>";              /* left out with pong_loc bit 0 */
static const char lp_tail[] = "</dict></plist>\n";

static uint32_t
lp_extra(void)
{
	uint32_t v = 0;

	(void)PE_parse_boot_argn("pong_lp_extra", &v, sizeof(v));
	return v;
}

static int
lp_bt_served(void)
{
	uint32_t v = 0;

	return PE_parse_boot_argn("pong_bt", &v, sizeof(v)) && (v & 1u) ? 1 : 0;
}

static int
lp_loc_on(void)
{
	uint32_t v = 0;

	return PE_parse_boot_argn("pong_loc", &v, sizeof(v)) && (v & 1u) ? 1 : 0;
}

static int
lp_put(const char *path, const char *data, size_t len, int trunc)
{
	vfs_context_t ctx = vfs_context_create(NULL);
	vnode_t vp = NULLVP;
	int e = vnode_open(path, O_CREAT | (trunc ? O_TRUNC : 0) | FWRITE | O_NOFOLLOW, 0644, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);

	if (e == 0) {
		int resid = 0, e2;

		if (len) {
			e = vn_rdwr(UIO_WRITE, vp, (caddr_t)(uintptr_t)data, (int)len, 0, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT | IO_SYNC,
			    vfs_context_ucred(ctx), &resid, current_proc());
			if (e == 0 && resid != 0) {
				e = EIO;
			}
		}
		e2 = vnode_close(vp, FWRITE, ctx);
		if (e == 0) {
			e = e2;
		}
	}
	vfs_context_rele(ctx);
	return e;
}

static int
lp_write(int disable)
{
	char body[512];
	int n = snprintf(body, sizeof(body), "%s%s%s%s%s%s%s", lp_head, disable ? lp_jobs : "", disable && !lp_bt_served() ? lp_bt : "",
	    disable && (lp_extra() & 1) ? lp_storage : "", disable && (lp_extra() & 2) ? lp_perf : "",
	    disable && !lp_loc_on() ? lp_loc : "", lp_tail);
	int e;

	if (n <= 0 || n >= (int)sizeof(body)) {
		return EINVAL;
	}
	e = lp_put(LP_DIR "disabled.plist", body, (size_t)n, 1);
	if (e == 0) {
		/* an empty migration marker selects launchd's current override loader (as on a stock device) */
		e = lp_put(LP_DIR "disabled.migrated", "", 0, 0);
	}
	wt.lp_rc = e;
	return e;
}

/* `launchpolicy [write|clear]` */
int
pong_launch_policy_usb(char *reply, size_t cap, const char *args)
{
	while (args && *args == ' ') {
		args++;
	}
	if (args && strncmp(args, "write", 5) == 0) {
		(void)lp_write(1);
	} else if (args && strncmp(args, "clear", 5) == 0) {
		(void)lp_write(0);
	}
	(void)snprintf(reply, cap, "launchpolicy: %s (rc %d); disables com.apple.fairplayd.A2, com.apple.bluetoothd%s%s from the next boot\n",
	    wt.lp_rc < 0 ? "not written this boot" : wt.lp_rc == 0 ? "written" : "write failed", wt.lp_rc,
	    (lp_extra() & 1) ? ", com.apple.spaceattributiond" : "", (lp_extra() & 2) ? ", com.apple.PerfPowerServices" : "");
	return wt.lp_rc > 0 ? -1 : 0;
}

static void
wt_idle_forever(void)
{
	for (;;) {
		delay_for_interval(60000, 1000000u);
	}
}

static void wifi_join_loop(void);   /* below: save the daemon's last join, join it again after a restart (z92) */
static int gpu_auto_running(void);   /* below: the GPU boot start (pong_gpu_auto=1) has begun and not ended (z131) */
static void wifi_mac_prepare(void); /* below: the station address kept on the Data volume (z96) */

static void
fw_auto_thread(__unused void *arg, __unused wait_result_t wr)
{
	char reply[96];

	wt.auto_state = 1;
	{
		/*
		 * z131, SM-T970: boot argument pong_wifi_early=1 starts the stack once the GPU's boot start is over (it must map
		 * its windows first) and at least 20 s after boot, instead of 90 s: Wi-Fi was the last thing up (setup assistant
		 * lists, clock, first menus). Default off: 90 s, the time the stack was always started at.
		 */
		uint32_t early = 0;

		(void)PE_parse_boot_argn("pong_wifi_early", &early, sizeof(early));
		if (early) {
			delay_for_interval(20000, 1000000u);
			for (int i = 0; i < 120 && gpu_auto_running(); i++) {
				delay_for_interval(1000, 1000000u);
			}
			native_wifi_logf(6, "wifi-auto: early start (GPU boot start %s)", gpu_auto_running() ? "still running after 140 s" : "done or off");
		} else {
			/* not earlier than the hand-started stack ever ran (about two minutes after boot, never tried sooner) */
			delay_for_interval(90000, 1000000u);
		}
	}
	/* pmsg marks between the steps (11-19 half100m stopped between +86 s and +139 s, around this start); each tag twice */
	native_wifi_logf(6, "wa1 wa1 wait over");
	/* the Data volume appears some tens of seconds after boot; try every 2 s for up to 5 minutes */
	for (wt.auto_tries = 0; wt.auto_tries < 150; wt.auto_tries++) {
		delay_for_interval(2000, 1000000u);
		wt.last_rc = fw_load_all();
		if (wt.last_rc == 0) {
			break;
		}
	}
	if (wt.last_rc != 0) {
		wt.auto_state = 3;
		native_wifi_logf(4, "wifi-auto: firmware files not readable (%d) after %d tries; start with fwput + wifistack",
		    wt.last_rc, wt.auto_tries);
		wt_idle_forever();
	}
	native_wifi_logf(6, "wa2 wa2 firmware read (%d tries)", wt.auto_tries + 1);
	{
		uint32_t lp = 1;

		(void)PE_parse_boot_argn("pong_launch_policy", &lp, sizeof(lp));
		native_wifi_logf(6, "launch policy: %s%s (%d)", lp ? "fairplayd.A2 disabled from the next boot" : "cleared",
		    lp && !lp_bt_served() ? ", bluetoothd too" : "", lp_write(lp != 0));
	}
	reply[0] = '\0';
	native_wifi_logf(6, "wa3 wa3 mac");
	wifi_mac_prepare();
	native_wifi_logf(6, "wa4 wa4 stack");
	(void)pong_wifi_stack_usb(reply, sizeof(reply), 1);
	wt.auto_state = 2;
	native_wifi_logf(6, "wifi-auto: firmware loaded from the Data volume after %d tries (%u+%u+%u+%u bytes); %s",
	    wt.auto_tries + 1, wt.len[0], wt.len[1], wt.len[2], wt.len[3], reply);
	wifi_join_loop();
}

/*
 * The GPU without hands (stage D2a): `gpusave` writes the A650 firmware uploaded with `fwput` to the Data volume (GPU_DIR, read
 * back and compared); with boot argument pong_gpu_auto=1 a thread loads it at boot and runs, before the Wi-Fi stack maps its windows,
 * what the USB commands do by hand: gpuprobe gmustart (mode 11), gxon, gpustart (PongAdrenoCpT970.cpp), selftest. Each result line
 * is kept for USB `gpuauto` and written to pmsg. Default off.
 */
#define GPU_FW_COUNT 3u
static const char *const gpu_fw_names[GPU_FW_COUNT] = { "a650_gmu.bin", "a650_sqe.fw", "a650_zap.elf" };
static struct {
	uint8_t *data[GPU_FW_COUNT];
	uint32_t len[GPU_FW_COUNT];
	volatile int loaded;
	int state, tries, rc;           /* state: 0 off, 1 waiting, 2 ran, 3 no firmware */
	char line[4][320];
} gs;

int
pong_gpu_store_lookup(const char *name, const uint8_t **data, uint32_t *len)
{
	if (!name || !__atomic_load_n(&gs.loaded, __ATOMIC_ACQUIRE)) {
		return -1;
	}
	for (uint32_t i = 0; i < GPU_FW_COUNT; i++) {
		if (strcmp(name, gpu_fw_names[i]) == 0) {
			if (data) {
				*data = gs.data[i];
			}
			if (len) {
				*len = gs.len[i];
			}
			return 0;
		}
	}
	return -1;
}

static int
gpu_fw_load_all(void)
{
	uint8_t *data[GPU_FW_COUNT] = { NULL };
	uint32_t len[GPU_FW_COUNT] = { 0 };
	int e = 0;

	for (uint32_t i = 0; i < GPU_FW_COUNT && e == 0; i++) {
		e = fw_read(gpu_fw_names[i], &data[i], &len[i]);
	}
	if (e != 0) {
		for (uint32_t i = 0; i < GPU_FW_COUNT; i++) {
			if (data[i]) {
				kfree_data(data[i], len[i]);
			}
		}
		return e;
	}
	for (uint32_t i = 0; i < GPU_FW_COUNT; i++) {
		gs.data[i] = data[i];
		gs.len[i] = len[i];
	}
	__atomic_store_n(&gs.loaded, 1, __ATOMIC_RELEASE);
	return 0;
}

static void
gpu_keep(unsigned i, const char *text)
{
	(void)strlcpy(gs.line[i], text, sizeof(gs.line[i]));
	pong_ramoops_diagnostic_write(gs.line[i], (int)strlen(gs.line[i]));
}

static void
gpu_auto_thread(__unused void *arg, __unused wait_result_t wr)
{
	static char reply[1024];

	gs.state = 1;
	delay_for_interval(20000, 1000000u);
	for (gs.tries = 0; gs.tries < 150; gs.tries++) {
		gs.rc = gpu_fw_load_all();
		if (gs.rc == 0) {
			break;
		}
		delay_for_interval(2000, 1000000u);
	}
	if (gs.rc != 0) {
		gs.state = 3;
		wt_idle_forever();
	}
	reply[0] = '\0';
	(void)pong_gpu_probe_usb(reply, sizeof(reply), 11);
	{
		const char *g = strnstr(reply, "gmustart[", sizeof(reply));

		gpu_keep(0, g ? g : reply);
	}
	if (strnstr(reply, "gmustart[status=0 ", sizeof(reply))) {
		reply[0] = '\0';
		(void)pong_gpu_gmu_gx(1, reply, sizeof(reply));
		gpu_keep(1, reply);
		if (strnstr(reply, "status=0 ", sizeof(reply))) {
			reply[0] = '\0';
			(void)pong_t970_gpu_start(reply, sizeof(reply));
			gpu_keep(2, reply);
			if (strnstr(reply, "status=0 ", sizeof(reply))) {
				reply[0] = '\0';
				(void)pong_t970_gpu_selftest(reply, sizeof(reply));
				gpu_keep(3, reply);
			}
		}
	}
	gs.state = 2;
	wt_idle_forever();
}

static int
gpu_auto_running(void)
{
	return gs.state == 1;
}

/* what 0: `gpuauto` (the boot-time results), 1: `gpusave` */
int
pong_gpu_tools_usb(char *reply, size_t cap, int what)
{
	size_t n = 0;
	int bad = 0;

	if (what == 1) {
		n = fw_add(cap, n, snprintf(reply + n, cap - n, "gpusave:"));
		for (uint32_t i = 0; i < GPU_FW_COUNT; i++) {
			const uint8_t *data = NULL;
			uint32_t len = 0;
			uint8_t *back = NULL;
			uint32_t back_len = 0;
			int e;

			if (pong_fw_lookup(gpu_fw_names[i], &data, &len) != 0 || !data || !len) {
				n = fw_add(cap, n, snprintf(reply + n, cap - n, " %s missing", gpu_fw_names[i]));
				bad++;
				continue;
			}
			e = fw_write(gpu_fw_names[i], data, len);
			if (e == 0) {
				e = fw_read(gpu_fw_names[i], &back, &back_len);
				if (e == 0 && (back_len != len || memcmp(back, data, len) != 0)) {
					e = EIO;
				}
				if (back) {
					kfree_data(back, back_len);
				}
			}
			n = fw_add(cap, n, snprintf(reply + n, cap - n, " %s %u %s", gpu_fw_names[i], len, e ? "FAIL" : "ok"));
			bad += e != 0;
		}
		(void)snprintf(reply + n, cap - n, "%s\n", bad ? " -> not saved" : " -> saved (pong_gpu_auto=1 starts the GPU at boot)");
		return bad ? -1 : 0;
	}
	n = fw_add(cap, n, snprintf(reply + n, cap - n, "gpuauto: state=%d tries=%d rc=%d\n", gs.state, gs.tries, gs.rc));
	for (unsigned i = 0; i < 4; i++) {
		if (gs.line[i][0]) {
			n = fw_add(cap, n, snprintf(reply + n, cap - n, "%s%s", gs.line[i],
			    gs.line[i][strlen(gs.line[i]) - 1] == '\n' ? "" : "\n"));
		}
	}
	return 0;
}

/* The IOAcceleratorES stand-in, a few seconds into boot (before Safari, widgets and posters first draw). */
static void
accel_standin_thread(__unused void *arg, __unused wait_result_t wr)
{
	delay_for_interval(3000, 1000000u);
	native_wifi_logf(6, "accel stand-in: %d", pong_publish_bare_accelerator());
}

void
pong_wifi_tools_init(void)
{
	uint32_t on = 1;
	thread_t th = THREAD_NULL;

	{
		uint32_t accel = 0;   /* off until USB `bareaccel` has been seen to work; pong_accel_standin=1 turns it on */
		thread_t at = THREAD_NULL;

		(void)PE_parse_boot_argn("pong_accel_standin", &accel, sizeof(accel));
		if (accel && kernel_thread_start(accel_standin_thread, NULL, &at) == KERN_SUCCESS) {
			thread_deallocate(at);
		}
	}
	{
		uint32_t gpu = 0;   /* pong_gpu_auto=1: the A650 started at boot from the firmware `gpusave` stored */
		thread_t gt = THREAD_NULL;

		(void)PE_parse_boot_argn("pong_gpu_auto", &gpu, sizeof(gpu));
		if (gpu && kernel_thread_start(gpu_auto_thread, NULL, &gt) == KERN_SUCCESS) {
			thread_deallocate(gt);
		}
	}
	(void)PE_parse_boot_argn("pong_wifi_auto", &on, sizeof(on));
	if (!on) {
		return;
	}
	if (kernel_thread_start(fw_auto_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}

/* ---- nettest ---- */

static uint64_t
nt_ms(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000u;
}

static void
nt_timeouts(socket_t so, int seconds)
{
	struct timeval tv = { .tv_sec = seconds, .tv_usec = 0 };

	(void)sock_setsockopt(so, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	(void)sock_setsockopt(so, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

static int
nt_xfer(socket_t so, void *buf, size_t len, int out, size_t *done)
{
	struct iovec iov = { .iov_base = buf, .iov_len = len };
	struct msghdr msg;

	bzero(&msg, sizeof(msg));
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1;
	*done = 0;
	return out ? sock_send(so, &msg, 0, done) : sock_receive(so, &msg, 0, done);
}

static void
nt_addr(struct sockaddr_in *sin, uint32_t ip, uint16_t port)
{
	bzero(sin, sizeof(*sin));
	sin->sin_len = sizeof(*sin);
	sin->sin_family = AF_INET;
	sin->sin_port = htons(port);
	sin->sin_addr.s_addr = htonl(ip);
}

static uint32_t nt_dns_server = 0xa87e3f01u;   /* 168.126.63.1 (what the access point hands out) unless named */

/* DNS A query for name to server; returns the first address (host order) or 0. */
static uint32_t
nt_dns(uint32_t server, const char *name)
{
	uint8_t q[300];
	uint8_t a[512];
	struct sockaddr_in sin;
	socket_t so = NULL;
	size_t qn = 12, done = 0;
	uint64_t t0 = nt_ms();
	uint32_t ip = 0;
	int e;

	bzero(q, sizeof(q));
	q[0] = 0x51;
	q[1] = 0x97;
	q[2] = 0x01;                        /* recursion desired */
	q[5] = 0x01;                        /* one question */
	for (const char *s = name; *s && qn + 70 < sizeof(q); ) {
		size_t len = 0;

		while (s[len] && s[len] != '.' && len < 63) {
			len++;
		}
		q[qn++] = (uint8_t)len;
		memcpy(q + qn, s, len);
		qn += len;
		s += len;
		if (*s == '.') {
			s++;
		}
	}
	q[qn++] = 0;
	q[qn++] = 0;
	q[qn++] = 1;                        /* type A */
	q[qn++] = 0;
	q[qn++] = 1;                        /* class IN */
	e = sock_socket(PF_INET, SOCK_DGRAM, IPPROTO_UDP, NULL, NULL, &so);
	if (e == 0) {
		nt_timeouts(so, 3);
		nt_addr(&sin, server, 53);
		e = sock_connect(so, (struct sockaddr *)&sin, 0);
	}
	if (e == 0) {
		e = nt_xfer(so, q, qn, 1, &done);
	}
	if (e == 0) {
		e = nt_xfer(so, a, sizeof(a), 0, &done);
	}
	if (e == 0 && done >= qn + 16 && a[0] == q[0] && a[1] == q[1] && (a[3] & 0x0f) == 0 && (a[6] | a[7])) {
		/* the answers follow the echoed question; take the first A record (type 1, length 4) */
		for (size_t at = qn; at + 16 <= done; ) {
			size_t rd = at + 2;

			if ((a[at] & 0xc0) != 0xc0) {
				break;
			}
			if (a[rd] == 0 && a[rd + 1] == 1 && a[rd + 8] == 0 && a[rd + 9] == 4) {
				ip = (uint32_t)a[rd + 10] << 24 | (uint32_t)a[rd + 11] << 16 | (uint32_t)a[rd + 12] << 8 | a[rd + 13];
				break;
			}
			at = rd + 10 + ((size_t)a[rd + 8] << 8 | a[rd + 9]);
		}
	}
	native_wifi_logf(6, "nettest: dns %u.%u.%u.%u %s -> %s%u.%u.%u.%u (rc %d, %lu bytes, %llu ms)",
	    server >> 24, (server >> 16) & 0xff, (server >> 8) & 0xff, server & 0xff, name, ip ? "" : "none ",
	    ip >> 24, (ip >> 16) & 0xff, (ip >> 8) & 0xff, ip & 0xff, e, (unsigned long)done, (unsigned long long)(nt_ms() - t0));
	if (so) {
		sock_close(so);
	}
	return ip;
}

/* HTTP/1.0 GET path from ip:80; logs the status line, the first bytes of the body, bytes received and times. */
static void
nt_http(uint32_t ip, const char *host, const char *path)
{
	char req[200];
	static uint8_t buf[4096];
	static uint8_t head[1024];
	char status[48], body[48];
	struct sockaddr_in sin;
	socket_t so = NULL;
	size_t done = 0, total = 0, kept = 0;
	uint64_t t0 = nt_ms(), t_conn = 0;
	int e, len;

	status[0] = body[0] = '\0';
	len = snprintf(req, sizeof(req), "GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: pong-nettest\r\n\r\n", path, host);
	e = sock_socket(PF_INET, SOCK_STREAM, IPPROTO_TCP, NULL, NULL, &so);
	if (e == 0) {
		nt_timeouts(so, 5);
		nt_addr(&sin, ip, 80);
		e = sock_connect(so, (struct sockaddr *)&sin, 0);
		t_conn = nt_ms() - t0;
	}
	if (e == 0) {
		e = nt_xfer(so, req, (size_t)len, 1, &done);
	}
	while (e == 0) {
		e = nt_xfer(so, buf, sizeof(buf), 0, &done);
		if (e != 0 || done == 0) {
			break;
		}
		if (kept < sizeof(head)) {
			size_t take = done < sizeof(head) - kept ? done : sizeof(head) - kept;

			memcpy(head + kept, buf, take);
			kept += take;
		}
		total += done;
		if (total > (4u << 20)) {
			break;
		}
	}
	for (size_t k = 0; k < kept && k + 1 < sizeof(status) && head[k] != '\r' && head[k] != '\n'; k++) {
		status[k] = (char)(head[k] >= 32 && head[k] < 127 ? head[k] : '.');
		status[k + 1] = '\0';
	}
	for (size_t k = 0; k + 4 <= kept; k++) {
		if (head[k] == '\r' && head[k + 1] == '\n' && head[k + 2] == '\r' && head[k + 3] == '\n') {
			size_t o = 0;

			for (size_t b = k + 4; b < kept && o + 1 < sizeof(body); b++) {
				body[o++] = (char)(head[b] >= 32 && head[b] < 127 ? head[b] : '.');
			}
			body[o] = '\0';
			break;
		}
	}
	{
		uint64_t ms = nt_ms() - t0;
		uint64_t kbps = ms ? (uint64_t)total * 1000u / 1024u / ms : 0;

		native_wifi_logf(6, "nettest: http %s%s (%u.%u.%u.%u) connect %llu ms, %lu bytes in %llu ms = %llu KB/s, rc %d, \"%s\" body \"%s\"",
		    host, path, ip >> 24, (ip >> 16) & 0xff, (ip >> 8) & 0xff, ip & 0xff, (unsigned long long)t_conn, (unsigned long)total,
		    (unsigned long long)ms, (unsigned long long)kbps, e, status, body);
	}
	if (so) {
		sock_close(so);
	}
}

static void
nt_thread(__unused void *arg, __unused wait_result_t wr)
{
	uint32_t ip = nt_dns(nt_dns_server, "captive.apple.com");

	if (ip) {
		nt_http(ip, "captive.apple.com", "/hotspot-detect.html");
	}
	ip = nt_dns(nt_dns_server, "example.com");
	if (ip) {
		nt_http(ip, "example.com", "/");
	}
	ip = nt_dns(nt_dns_server, "mirror.kakao.com");
	if (ip) {
		nt_http(ip, "mirror.kakao.com", "/ubuntu/ls-lR.gz");      /* about 4 MiB of it: the download speed */
	}
	nt_http(0x01010101u, "one.one.one.one", "/");
	native_wifi_logf(6, "nettest: done");
	__atomic_store_n(&wt.nettest_busy, 0, __ATOMIC_RELEASE);
	wt_idle_forever();
}

/* `nettest` or `nettest a.b.c.d` (the DNS server to ask) */
int
pong_wifi_tools_nettest(char *reply, size_t cap, const char *args)
{
	uint32_t ip = 0, part = 0;
	int dots = 0, digits = 0;

	while (args && *args == ' ') {
		args++;
	}
	if (args && *args) {
		for (const char *s = args; ; s++) {
			if (*s >= '0' && *s <= '9' && digits < 3) {
				part = part * 10 + (uint32_t)(*s - '0');
				digits++;
			} else if ((*s == '.' || *s == '\0') && digits && part < 256) {
				ip = ip << 8 | part;
				part = 0;
				digits = 0;
				if (*s == '\0') {
					break;
				}
				dots++;
			} else {
				dots = -1;
				break;
			}
		}
		if (dots != 3) {
			strlcpy(reply, "nettest: give the DNS server as a.b.c.d\n", cap);
			return -1;
		}
		nt_dns_server = ip;
	}
	return pong_wifi_tools_usb(reply, cap, 2);
}

/* what 0: `fwstat`, 1: `fwsave`, 2: `nettest` (results in `wifilog`) */
int
pong_wifi_tools_usb(char *reply, size_t reply_cap, int what)
{
	thread_t th = THREAD_NULL;

	if (!reply || reply_cap < 64) {
		return -1;
	}
	if (what == 1) {
		return fw_save(reply, reply_cap);
	}
	if (what == 2) {
		if (__atomic_exchange_n(&wt.nettest_busy, 1, __ATOMIC_ACQ_REL)) {
			strlcpy(reply, "nettest: already running\n", reply_cap);
			return 0;
		}
		if (kernel_thread_start(nt_thread, NULL, &th) != KERN_SUCCESS) {
			__atomic_store_n(&wt.nettest_busy, 0, __ATOMIC_RELEASE);
			strlcpy(reply, "nettest: no thread\n", reply_cap);
			return -1;
		}
		thread_deallocate(th);
		strlcpy(reply, "nettest: started (results in wifilog)\n", reply_cap);
		return 0;
	}
	(void)snprintf(reply, reply_cap, "fwstat: auto %d tries %d rc %d loaded %d (%u %u %u %u)\n", wt.auto_state, wt.auto_tries,
	    wt.last_rc, wt.loaded, wt.len[0], wt.len[1], wt.len[2], wt.len[3]);
	return 0;
}

/* ---- fileget: a file from the Photos folder (a screenshot taken on the tablet), in base64 pieces ---- */
#define FG_PREFIX "/private/var/mobile/Media/DCIM/"
#define FG_PREFIX2 "/private/var/mobile/Library/Logs/CrashReporter/"   /* crash and jetsam reports (.ips) */

static int
fg_allowed(const char *path, size_t pl)
{
	if (!((pl >= sizeof(FG_PREFIX) - 1 && strncmp(path, FG_PREFIX, sizeof(FG_PREFIX) - 1) == 0) ||
	    (pl >= sizeof(FG_PREFIX2) - 1 && strncmp(path, FG_PREFIX2, sizeof(FG_PREFIX2) - 1) == 0))) {
		return 0;
	}
	for (size_t i = 0; i + 1 < pl; i++) {
		if (path[i] == '.' && path[i + 1] == '.') {
			return 0;
		}
	}
	return 1;
}
#define FG_PIECE  1024u

/* `fileget <path> <offset>` -> "fileget: <size> <offset> <n> <base64 of n bytes>"; read-only, nothing outside FG_PREFIX */
int
pong_wifi_tools_fileget(char *reply, size_t cap, const char *args)
{
	static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	static uint8_t piece[FG_PIECE];
	char path[160];
	size_t pl = 0;
	uint64_t offset = 0;
	vfs_context_t ctx;
	vnode_t vp = NULLVP;
	struct vnode_attr va;
	int e, n = 0, resid = 0;
	size_t o;
	uint64_t size = 0;

	while (args && *args == ' ') {
		args++;
	}
	while (args && *args && *args != ' ' && pl + 1 < sizeof(path)) {
		path[pl++] = *args++;
	}
	path[pl] = '\0';
	while (args && *args == ' ') {
		args++;
	}
	while (args && *args >= '0' && *args <= '9' && offset < (1ull << 40)) {
		offset = offset * 10u + (uint64_t)(*args++ - '0');
	}
	if (cap < 4 * FG_PIECE / 3 + 96 || !fg_allowed(path, pl)) {
		strlcpy(reply, "fileget: only files under " FG_PREFIX " or " FG_PREFIX2 ", no ..\n", cap);
		return -1;
	}
	ctx = vfs_context_create(NULL);
	e = vnode_open(path, FREAD | O_NOFOLLOW, 0, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);
	if (e == 0) {
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_data_size);
		e = vnode_getattr(vp, &va, ctx);
		if (e == 0 && VATTR_IS_SUPPORTED(&va, va_data_size)) {
			size = va.va_data_size;
		}
		if (e == 0 && offset < size) {
			n = (int)(size - offset < FG_PIECE ? size - offset : FG_PIECE);
			e = vn_rdwr(UIO_READ, vp, (caddr_t)piece, n, (off_t)offset, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT,
			    vfs_context_ucred(ctx), &resid, current_proc());
			n -= resid;
		}
		(void)vnode_close(vp, FREAD, ctx);
	}
	vfs_context_rele(ctx);
	if (e != 0) {
		(void)snprintf(reply, cap, "fileget: error %d\n", e);
		return -1;
	}
	o = (size_t)snprintf(reply, cap, "fileget: %llu %llu %d ", (unsigned long long)size, (unsigned long long)offset, n);
	for (int i = 0; i < n && o + 5 < cap; i += 3) {
		uint32_t v = (uint32_t)piece[i] << 16 | (i + 1 < n ? (uint32_t)piece[i + 1] << 8 : 0) | (i + 2 < n ? piece[i + 2] : 0);

		reply[o++] = b64[v >> 18 & 63];
		reply[o++] = b64[v >> 12 & 63];
		reply[o++] = i + 1 < n ? b64[v >> 6 & 63] : '=';
		reply[o++] = i + 2 < n ? b64[v & 63] : '=';
	}
	if (o + 2 > cap) {
		o = cap - 2;
	}
	reply[o++] = '\n';
	reply[o] = '\0';
	return 0;
}

/*
 * `fileraw <path> <offset> [<len>]` (z152): the same files as fileget, as raw bytes. The reply is one line
 * "fileraw: <size> <offset> <n> <crc32>" and then exactly n bytes (at most FR_MAX; len 0 or missing = FR_MAX),
 * which pong_usb_ctl.c sends from *data. fileget's 1 KiB base64 round trips ran at ~13 KB/s.
 */
#define FR_MAX    (512u * 1024u)

int
pong_wifi_tools_fileraw(char *reply, size_t cap, const char *args, const uint8_t **data, uint32_t *len)
{
	static uint8_t *buf;            /* FR_MAX, allocated on first use and kept */
	char path[160];
	size_t pl = 0;
	uint64_t offset = 0, want = 0, size = 0;
	vfs_context_t ctx;
	vnode_t vp = NULLVP;
	struct vnode_attr va;
	int e, resid = 0;
	uint32_t n = 0;

	*data = NULL;
	*len = 0;
	while (args && *args == ' ') {
		args++;
	}
	while (args && *args && *args != ' ' && pl + 1 < sizeof(path)) {
		path[pl++] = *args++;
	}
	path[pl] = '\0';
	for (int k = 0; k < 2; k++) {
		uint64_t *v = k ? &want : &offset;

		while (args && *args == ' ') {
			args++;
		}
		while (args && *args >= '0' && *args <= '9' && *v < (1ull << 40)) {
			*v = *v * 10u + (uint64_t)(*args++ - '0');
		}
	}
	if (!fg_allowed(path, pl)) {
		strlcpy(reply, "fileraw: only files under " FG_PREFIX " or " FG_PREFIX2 ", no ..\n", cap);
		return -1;
	}
	if (!buf) {
		buf = kalloc_data(FR_MAX, Z_WAITOK);
		if (!buf) {
			strlcpy(reply, "fileraw: no memory\n", cap);
			return -1;
		}
	}
	if (want == 0 || want > FR_MAX) {
		want = FR_MAX;
	}
	ctx = vfs_context_create(NULL);
	e = vnode_open(path, FREAD | O_NOFOLLOW, 0, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);
	if (e == 0) {
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_data_size);
		e = vnode_getattr(vp, &va, ctx);
		if (e == 0 && VATTR_IS_SUPPORTED(&va, va_data_size)) {
			size = va.va_data_size;
		}
		if (e == 0 && offset < size) {
			n = (uint32_t)(size - offset < want ? size - offset : want);
			e = vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)n, (off_t)offset, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT,
			    vfs_context_ucred(ctx), &resid, current_proc());
			n -= (uint32_t)resid;
		}
		(void)vnode_close(vp, FREAD, ctx);
	}
	vfs_context_rele(ctx);
	if (e != 0) {
		(void)snprintf(reply, cap, "fileraw: error %d\n", e);
		return -1;
	}
	(void)snprintf(reply, cap, "fileraw: %llu %llu %u %08x\n", (unsigned long long)size, (unsigned long long)offset, n,
	    crc32(0, buf, n));
	*data = buf;
	*len = n;
	return 0;
}

/* ---- process diagnostics: why apps and their helper processes end (Safari's WebContent / GPU processes) ---- */
struct pong_exit_rec {
	uint32_t t_ms;
	int      pid;
	int      rv;
	uint32_t ns;
	uint64_t code;
	char     name[20];
	char     why[44];
};
#define PE_N 256u
static struct pong_exit_rec pe_ring[PE_N];
static volatile SInt32 pe_count;

/* kern_exit.c proc_prepareexit(): every exit, with its wait status and exit reason (namespace, code, description) */
void
pong_exit_note(int pid, const char *name, int rv, uint32_t ns, uint64_t code, const char *why)
{
	uint32_t i = (uint32_t)OSIncrementAtomic(&pe_count);
	struct pong_exit_rec *r = &pe_ring[i % PE_N];
	uint64_t now = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &now);
	r->t_ms = (uint32_t)(now / 1000000ull);
	r->pid = pid;
	r->rv = rv;
	r->ns = ns;
	r->code = code;
	strlcpy(r->name, name ? name : "?", sizeof(r->name));
	strlcpy(r->why, why ? why : "", sizeof(r->why));
}

static uint32_t
pd_number(const char **s)
{
	uint32_t v = 0;

	while (**s == ' ') {
		(*s)++;
	}
	while (**s >= '0' && **s <= '9' && v < 100000000u) {
		v = v * 10u + (uint32_t)(*(*s)++ - '0');
	}
	return v;
}

/* `exits [from]`: newest first, from = how many newest to skip -> "exits: <total> from <n>: t pid name status ns code why | ..." */
static int
pd_exits(char *reply, size_t cap, const char *a)
{
	uint32_t total = (uint32_t)pe_count, from = pd_number(&a), k;
	size_t o = (size_t)snprintf(reply, cap, "exits: %u from %u:", total, from);

	for (k = from; k < total && k < from + PE_N && k < PE_N; k++) {
		const struct pong_exit_rec *r = &pe_ring[(total - 1 - k) % PE_N];
		char one[160];
		int n = snprintf(one, sizeof(one), " | %u.%03u %d %s sig %d st %d ns %u code 0x%llx %s", r->t_ms / 1000, r->t_ms % 1000,
		    r->pid, r->name, r->rv & 0x7f, (r->rv >> 8) & 0xff, r->ns, (unsigned long long)r->code, r->why);

		if (n <= 0 || o + (size_t)n + 12 >= cap) {
			break;
		}
		memcpy(reply + o, one, (size_t)n);
		o += (size_t)n;
	}
	(void)snprintf(reply + o, cap - o, k < total && k < PE_N ? " | next %u\n" : " | end\n", k);
	return 0;
}

/* `ps [pid]`: the processes from that pid up -> "ps: pid name ... next <pid>|end" */
static int
pd_ps(char *reply, size_t cap, const char *a)
{
	uint32_t pid = pd_number(&a);
	size_t o = (size_t)snprintf(reply, cap, "ps:");

	for (; pid < 100000u; pid++) {
		proc_t p = proc_find((int)pid);
		char one[48];
		int n;

		if (p == NULL) {
			continue;
		}
		n = snprintf(one, sizeof(one), " %u %s", pid, proc_best_name(p));
		proc_rele(p);
		if (n <= 0 || o + (size_t)n + 16 >= cap) {
			break;
		}
		memcpy(reply + o, one, (size_t)n);
		o += (size_t)n;
	}
	(void)snprintf(reply + o, cap - o, pid < 100000u ? " | next %u\n" : " | end\n", pid);
	return 0;
}

/* `filels <dir> [from]`: the names in a directory under the fileget folders, a trailing / on directories */
static int
pd_filels(char *reply, size_t cap, const char *a)
{
	static uint8_t buf[4096];
	char dir[160];
	size_t pl = 0, o;
	uint32_t from, index = 0;
	vfs_context_t ctx;
	vnode_t vp = NULLVP;
	int e, eof = 0, more = 0;
	off_t cookie = 0;

	while (*a == ' ') {
		a++;
	}
	while (*a && *a != ' ' && pl + 1 < sizeof(dir)) {
		dir[pl++] = *a++;
	}
	dir[pl] = '\0';
	from = pd_number(&a);
	if (!fg_allowed(dir, pl)) {
		strlcpy(reply, "filels: only under " FG_PREFIX " or " FG_PREFIX2 ", no ..\n", cap);
		return -1;
	}
	ctx = vfs_context_create(NULL);
	e = vnode_lookup(dir, 0, &vp, ctx);
	if (e == 0 && !vnode_isdir(vp)) {
		e = ENOTDIR;
	}
	o = (size_t)snprintf(reply, cap, "filels: %s from %u:", dir, from);
	while (e == 0 && !eof && !more) {
		uio_t uio = uio_create(1, cookie, UIO_SYSSPACE, UIO_READ);
		int count = 0;
		size_t got, at;

		if (uio == NULL) {
			e = ENOMEM;
			break;
		}
		uio_addiov(uio, CAST_USER_ADDR_T(buf), sizeof(buf));
		e = VNOP_READDIR(vp, uio, VNODE_READDIR_EXTENDED, &eof, &count, ctx);
		got = sizeof(buf) - (size_t)uio_resid(uio);
		cookie = uio_offset(uio);
		uio_free(uio);
		if (e != 0 || got == 0) {
			break;
		}
		for (at = 0; at + __builtin_offsetof(struct direntry, d_name) <= got;) {
			const struct direntry *d = (const struct direntry *)(const void *)(buf + at);

			if (d->d_reclen == 0 || at + d->d_reclen > got) {
				break;
			}
			at += d->d_reclen;
			if (d->d_ino == 0 || (d->d_namlen == 1 && d->d_name[0] == '.') ||
			    (d->d_namlen == 2 && d->d_name[0] == '.' && d->d_name[1] == '.')) {
				continue;
			}
			if (index++ < from) {
				continue;
			}
			if (o + d->d_namlen + 24 >= cap) {
				more = 1;
				index--;
				break;
			}
			o += (size_t)snprintf(reply + o, cap - o, " %.*s%s", (int)d->d_namlen, d->d_name, d->d_type == DT_DIR ? "/" : "");
		}
	}
	if (vp != NULLVP) {
		vnode_put(vp);
	}
	vfs_context_rele(ctx);
	if (e != 0) {
		(void)snprintf(reply, cap, "filels: %s error %d\n", dir, e);
		return -1;
	}
	(void)snprintf(reply + o, cap - o, more ? " | next %u\n" : " | end\n", index);
	return 0;
}

int
pong_proc_diag_usb(char *reply, size_t cap, const char *cmd)
{
	if (strncmp(cmd, "exits", 5) == 0) {
		return pd_exits(reply, cap, cmd + 5);
	}
	if (strncmp(cmd, "ps", 2) == 0) {
		return pd_ps(reply, cap, cmd + 2);
	}
	if (strncmp(cmd, "filels ", 7) == 0) {
		return pd_filels(reply, cap, cmd + 7);
	}
	strlcpy(reply, "procdiag: unknown\n", cap);
	return -1;
}

/* ---- stackshot: what one process's threads are waiting on (and for whom) ---- */
/*
 * `stackshot <pid>` takes the kernel's own stackshot of that process into a buffer (kcdata, as the crash reporter's:
 * thread states, user and kernel frames, image list, wait info naming the port's owner and service), `stackget <offset>`
 * returns it in base64 pieces like fileget. On the PC, xnu's tools/lldbmacros/kcdata.py decodes it. WebKit's GPU process
 * draws nothing and is terminated after ~15 s: this says what it is blocked on.
 */
#define SS_MAX (1u << 20)
static uint8_t *ss_buf;
static unsigned ss_len;

int
pong_stackshot_usb(char *reply, size_t cap, const char *cmd)
{
	static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

	if (strncmp(cmd, "stackshot", 9) == 0) {
		const char *a = cmd + 9;
		int pid = (int)pd_number(&a);
		kern_return_t kr;

		if (ss_buf == NULL) {
			ss_buf = kalloc_data(SS_MAX, Z_WAITOK | Z_ZERO);
			if (ss_buf == NULL) {
				strlcpy(reply, "stackshot: no memory\n", cap);
				return -1;
			}
		}
		ss_len = 0;
		kr = stack_snapshot_from_kernel(pid ? pid : -1, ss_buf, SS_MAX,
		    STACKSHOT_KCDATA_FORMAT | STACKSHOT_THREAD_WAITINFO | STACKSHOT_SAVE_LOADINFO | STACKSHOT_GET_DQ |
		    STACKSHOT_NO_IO_STATS | STACKSHOT_TRYLOCK, 0, 0, &ss_len);
		(void)snprintf(reply, cap, "stackshot: pid %d rc %d bytes %u\n", pid, kr, ss_len);
		return kr == KERN_SUCCESS ? 0 : -1;
	}
	/* stackget <offset> -> "stackget: <size> <offset> <n> <base64>" */
	{
		const char *a = cmd + 8;
		uint32_t offset = pd_number(&a);
		unsigned n = 0;
		size_t o;

		if (ss_buf == NULL || ss_len == 0) {
			strlcpy(reply, "stackget: error 2\n", cap);
			return -1;
		}
		if (offset < ss_len) {
			n = ss_len - offset < FG_PIECE ? ss_len - offset : FG_PIECE;
		}
		o = (size_t)snprintf(reply, cap, "stackget: %u %u %u ", ss_len, offset, n);
		for (unsigned i = 0; i < n && o + 5 < cap; i += 3) {
			const uint8_t *d = ss_buf + offset;
			uint32_t v = (uint32_t)d[i] << 16 | (i + 1 < n ? (uint32_t)d[i + 1] << 8 : 0) | (i + 2 < n ? d[i + 2] : 0);

			reply[o++] = b64[v >> 18 & 63];
			reply[o++] = b64[v >> 12 & 63];
			reply[o++] = i + 1 < n ? b64[v >> 6 & 63] : '=';
			reply[o++] = i + 2 < n ? b64[v & 63] : '=';
		}
		if (o + 2 > cap) {
			o = cap - 2;
		}
		reply[o++] = '\n';
		reply[o] = '\0';
		return 0;
	}
}

/*
 * Files over USB (z89): userland pieces that are not in the root image (the Metal bundle) go to the device without the
 * TWRP/root-image round trip. Data arrives with `fwput NAME` (8 MiB a slot); then
 *   fsput NAME OFF PATH   writes slot NAME at byte OFF of PATH (OFF 0 creates/truncates; mode 0755, owner root)
 *   fsmkdir PATH          mkdir 0755
 *   fsstat PATH           size, mode, uid and whether its file system is read-only
 *   fssum PATH            size and CRC-32 (zlib's) of the whole file, to compare with the PC's copy
 */
extern int pong_kernel_mkdir(const char *path, int mode);   /* bsd/vfs/vfs_syscalls.c */

static uint32_t
fs_crc(uint32_t crc, const uint8_t *p, size_t n)
{
	crc = ~crc;
	while (n--) {
		crc ^= *p++;
		for (int k = 0; k < 8; k++) {
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
		}
	}
	return ~crc;
}

static const char *
fs_word(const char *s, char *out, size_t cap)
{
	size_t n = 0;

	while (*s == ' ') {
		s++;
	}
	while (*s && *s != ' ') {
		if (n + 1 < cap) {
			out[n++] = *s;
		}
		s++;
	}
	out[n] = '\0';
	return s;
}

static int
fs_put(const char *path, const uint8_t *data, uint32_t len, off_t off)
{
	vfs_context_t ctx = vfs_context_create(NULL);
	vnode_t vp = NULLVP;
	int e = vnode_open(path, O_CREAT | FWRITE | O_NOFOLLOW, 0755, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);

	if (e == 0) {
		int resid = 0, e2;

		/* z94: the open's O_TRUNC did not shorten an existing file (11-16), so offset 0 sets the size to 0 itself */
		if (off == 0) {
			struct vnode_attr va;

			VATTR_INIT(&va);
			VATTR_SET(&va, va_data_size, 0);
			e = vnode_setattr(vp, &va, ctx);
		}
		if (e == 0) {
			e = vn_rdwr(UIO_WRITE, vp, (caddr_t)(uintptr_t)data, (int)len, off, UIO_SYSSPACE, IO_NODELOCKED | IO_UNIT | IO_SYNC,
			    vfs_context_ucred(ctx), &resid, current_proc());
		}
		if (e == 0 && resid != 0) {
			e = EIO;
		}
		if (e == 0) {
			e = VNOP_FSYNC(vp, MNT_WAIT, ctx);
		}
		e2 = vnode_close(vp, FWRITE, ctx);
		if (e == 0) {
			e = e2;
		}
	}
	vfs_context_rele(ctx);
	return e;
}

static int
fs_sum(const char *path, uint64_t *size, uint32_t *crc)
{
	vfs_context_t ctx = vfs_context_create(NULL);
	vnode_t vp = NULLVP;
	const uint32_t chunk = 256u << 10;
	uint8_t *buf = NULL;
	int e = vnode_open(path, FREAD, 0, 0, &vp, ctx);

	*size = 0;
	*crc = 0;
	if (e == 0) {
		buf = kalloc_data(chunk, Z_WAITOK);
		if (!buf) {
			e = ENOMEM;
		}
		while (e == 0) {
			int resid = 0;

			e = vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)chunk, (off_t)*size, UIO_SYSSPACE, IO_NODELOCKED,
			    vfs_context_ucred(ctx), &resid, current_proc());
			if (e != 0 || resid == (int)chunk) {
				break;
			}
			*crc = fs_crc(*crc, buf, chunk - (uint32_t)resid);
			*size += chunk - (uint32_t)resid;
		}
		if (buf) {
			kfree_data(buf, chunk);
		}
		(void)vnode_close(vp, FREAD, ctx);
	}
	vfs_context_rele(ctx);
	return e;
}

int pong_fs_usb(char *reply, size_t cap, const char *cmd);

int
pong_fs_usb(char *reply, size_t cap, const char *cmd)
{
	char verb[16], a[40], b[24], path[200];
	const char *s = fs_word(cmd, verb, sizeof(verb));
	int e;

	if (strcmp(verb, "fsput") == 0) {
		const uint8_t *data = NULL;
		uint32_t len = 0;
		uint64_t off = 0;

		s = fs_word(s, a, sizeof(a));
		s = fs_word(s, b, sizeof(b));
		(void)fs_word(s, path, sizeof(path));
		for (const char *p = b; *p; p++) {
			if (*p < '0' || *p > '9') {
				(void)snprintf(reply, cap, "fsput: bad offset\n");
				return -1;
			}
			off = off * 10 + (uint64_t)(*p - '0');
		}
		if (!a[0] || !b[0] || path[0] != '/' || pong_fw_lookup(a, &data, &len) != 0 || !data || !len) {
			(void)snprintf(reply, cap, "fsput: usage fsput SLOT OFF /PATH (slot from fwput)\n");
			return -1;
		}
		e = fs_put(path, data, len, (off_t)off);
		(void)snprintf(reply, cap, "fsput: %s %u @%llu -> %s e=%d\n", a, len, (unsigned long long)off, path, e);
		return e;
	}
	(void)fs_word(s, path, sizeof(path));
	if (path[0] != '/') {
		(void)snprintf(reply, cap, "%s: absolute path needed\n", verb);
		return -1;
	}
	if (strcmp(verb, "fsmkdir") == 0) {
		e = pong_kernel_mkdir(path, 0755);
		(void)snprintf(reply, cap, "fsmkdir: %s e=%d\n", path, e);
		return e;
	}
	if (strcmp(verb, "fssum") == 0) {
		uint64_t size;
		uint32_t crc;

		e = fs_sum(path, &size, &crc);
		(void)snprintf(reply, cap, "fssum: %s size=%llu crc=%08x e=%d\n", path, (unsigned long long)size, crc, e);
		return e;
	}
	{
		vfs_context_t ctx = vfs_context_create(NULL);
		vnode_t vp = NULLVP;
		struct vnode_attr va;

		e = vnode_lookup(path, 0, &vp, ctx);
		if (e == 0) {
			VATTR_INIT(&va);
			VATTR_WANTED(&va, va_data_size);
			VATTR_WANTED(&va, va_mode);
			VATTR_WANTED(&va, va_uid);
			e = vnode_getattr(vp, &va, ctx);
			(void)snprintf(reply, cap, "fsstat: %s size=%llu mode=%o uid=%u ro=%d dir=%d e=%d\n", path,
			    (unsigned long long)va.va_data_size, (unsigned)va.va_mode, (unsigned)va.va_uid,
			    vfs_isrdonly(vnode_mount(vp)), vnode_isdir(vp), e);
			vnode_put(vp);
		} else {
			(void)snprintf(reply, cap, "fsstat: %s e=%d\n", path, e);
		}
		vfs_context_rele(ctx);
	}
	return e;
}

/*
 * Wi-Fi rejoin after a restart (z92). iOS's wifid does not join the remembered network by itself after a restart (it scans
 * and sends only requests 481/483). PongWifiNet.cpp keeps the last join the daemon asked for (name, and the passphrase or the
 * 64 hex digits of the PMK the daemon derived). Once that join is up it is saved here, root only, 0600; after the next boot,
 * 30 s after the stack started and then every minute for ten minutes, the same join is asked for when the network is in the
 * scan results and the daemon has neither joined nor left anything. Neither the name nor the key reaches a log.
 * Boot argument pong_wifi_rejoin=0 turns the asking off (saving stays). `wifijoin` shows the state.
 */
#define WJ_PATH  "/private/var/pong/wifi-join"
#define WJ_MAGIC 0x314a5750u   /* "PWJ1" */
extern unsigned pong_wifi_last_join(uint8_t *ssid, unsigned *ssid_len, char *pass, unsigned *pass_len, unsigned *daemon_ops,
    int *state, int *same);                                                   /* PongWifiNet.cpp (scripts/t970_wifi_rejoin_edits.py) */
extern int pong_wifi_rejoin(const uint8_t *ssid, unsigned ssid_len, const char *pass, unsigned pass_len);

struct wj_record {
	uint32_t magic;
	uint8_t  ssid_len, pass_len, pad[2];
	uint8_t  ssid[32];
	char     pass[68];
};
static struct {
	int loaded, saves, tries, last_rc, state, ops;
	unsigned seq;
} wj;

static int
wj_file(struct wj_record *r, int write)
{
	vfs_context_t ctx = vfs_context_create(NULL);
	vnode_t vp = NULLVP;
	int e = vnode_open(WJ_PATH, write ? (O_CREAT | O_TRUNC | FWRITE | O_NOFOLLOW) : (FREAD | O_NOFOLLOW), S_IRUSR | S_IWUSR,
	    VNODE_LOOKUP_NOFOLLOW, &vp, ctx);

	if (e == 0) {
		int resid = 0, e2;

		e = vn_rdwr(write ? UIO_WRITE : UIO_READ, vp, (caddr_t)r, (int)sizeof(*r), 0, UIO_SYSSPACE,
		    IO_NODELOCKED | (write ? IO_UNIT | IO_SYNC : 0), vfs_context_ucred(ctx), &resid, current_proc());
		if (e == 0 && resid != 0) {
			e = EIO;
		}
		e2 = vnode_close(vp, write ? FWRITE : FREAD, ctx);
		if (e == 0) {
			e = e2;
		}
	}
	vfs_context_rele(ctx);
	return e;
}

/*
 * Passcode keybag (z133, iokit/Kernel/MiniAppleKeyStore.cpp): read or write len bytes at off of a file with the kernel's
 * credentials (the caller may be SpringBoard), created root 0600, synced after a write. buf NULL: does path exist.
 */
int pong_kfile_rw(const char *path, void *buf, int len, long long off, int write);
int
pong_kfile_rw(const char *path, void *buf, int len, long long off, int write)
{
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	int e;

	if (buf == NULL) {
		e = vnode_lookup(path, 0, &vp, ctx);
		if (e == 0) {
			vnode_put(vp);
		}
		return e;
	}
	e = vnode_open(path, write ? (O_CREAT | FWRITE | O_NOFOLLOW) : (FREAD | O_NOFOLLOW), S_IRUSR | S_IWUSR,
	    VNODE_LOOKUP_NOFOLLOW, &vp, ctx);
	if (e == 0) {
		int resid = 0, e2;

		e = vn_rdwr(write ? UIO_WRITE : UIO_READ, vp, (caddr_t)buf, len, (off_t)off, UIO_SYSSPACE,
		    IO_NODELOCKED | (write ? IO_UNIT | IO_SYNC : 0), vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
		if (e == 0 && resid != 0) {
			e = EIO;
		}
		if (e == 0 && write) {
			e = VNOP_FSYNC(vp, MNT_WAIT, ctx);
		}
		e2 = vnode_close(vp, write ? FWRITE : FREAD, ctx);
		if (e == 0) {
			e = e2;
		}
	}
	return e;
}

static void
wifi_join_loop(void)
{
	struct wj_record saved, cur;
	uint32_t ask = 1;
	unsigned saved_seq = 0;

	(void)PE_parse_boot_argn("pong_wifi_rejoin", &ask, sizeof(ask));
	bzero(&saved, sizeof(saved));
	wj.loaded = wj_file(&saved, 0) == 0 && saved.magic == WJ_MAGIC && saved.ssid_len && saved.ssid_len <= 32 && saved.pass_len <= 64;
	if (!wj.loaded) {
		bzero(&saved, sizeof(saved));
	}
	native_wifi_logf(6, "wifi-join: saved network %s, asking %s", wj.loaded ? "present" : "absent", ask ? "on" : "off");
	for (unsigned tick = 1;; tick++) {
		unsigned ssid_len = 0, pass_len = 0, ops = 0, seq;
		int state = 0, same = 0;

		delay_for_interval(10000, 1000000u);
		bzero(&cur, sizeof(cur));
		seq = pong_wifi_last_join(cur.ssid, &ssid_len, cur.pass, &pass_len, &ops, &state, &same);
		wj.seq = seq;
		wj.state = state;
		wj.ops = (int)ops;
		if (seq && seq != saved_seq && same && ssid_len <= 32 && pass_len <= 64) {
			cur.magic = WJ_MAGIC;
			cur.ssid_len = (uint8_t)ssid_len;
			cur.pass_len = (uint8_t)pass_len;
			saved_seq = seq;
			if (memcmp(&cur, &saved, sizeof(cur)) != 0) {
				int e = wj_file(&cur, 1);

				wj.saves += e == 0;
				native_wifi_logf(6, "wifi-join: saved the network the daemon joined (%d)", e);
				if (e == 0) {
					saved = cur;
					wj.loaded = 1;
				}
			}
		}
		bzero(&cur, sizeof(cur));
		if (ask && wj.loaded && !ops && state < 3 && tick >= 3 && tick <= 63 && (tick - 3) % 6 == 0) {
			wj.last_rc = pong_wifi_rejoin(saved.ssid, saved.ssid_len, saved.pass, saved.pass_len);
			wj.tries++;
		}
	}
}

/*
 * The station address (z96). QCA6390 without a programmed address starts with a new 00:03:7f:xx:xx:xx every time, so
 * every boot was a new device to the networks. One locally administered address is made once, kept on the Data volume
 * and handed to the station before it starts (nw_wifi_t970_mac, build-pong-ath11k.py edit 12). Boot argument
 * pong_wifi_noba=1 (or USB `wifijoin noba 1`, for the next join) declines the access point's Block Ack.
 */
#define WMAC_PATH "/private/var/pong/wifi-mac"
extern uint8_t nw_wifi_t970_mac[6];
extern volatile int nw_wifi_t970_noba;
extern void read_random(void *buffer, unsigned int bytes);
static int fs_put(const char *path, const uint8_t *data, uint32_t len, off_t off);
static int wmac_rc = -1;

static void
wifi_mac_prepare(void)
{
	uint8_t m[6] = { 0 };
	uint32_t noba = 0;
	vfs_context_t ctx = vfs_context_create(NULL);
	vnode_t vp = NULLVP;
	int e = vnode_open(WMAC_PATH, FREAD | O_NOFOLLOW, 0, VNODE_LOOKUP_NOFOLLOW, &vp, ctx);

	if (e == 0) {
		int resid = 0;

		e = vn_rdwr(UIO_READ, vp, (caddr_t)m, 6, 0, UIO_SYSSPACE, IO_NODELOCKED, vfs_context_ucred(ctx), &resid, current_proc());
		if (e == 0 && resid != 0) {
			e = EIO;
		}
		(void)vnode_close(vp, FREAD, ctx);
	}
	vfs_context_rele(ctx);
	if (e != 0 || (m[0] & 1) || !(m[0] | m[1] | m[2] | m[3] | m[4] | m[5])) {
		read_random(m, sizeof(m));
		m[0] = (uint8_t)((m[0] & 0xfc) | 0x02);   /* unicast, locally administered */
		e = fs_put(WMAC_PATH, m, sizeof(m), 0);
	}
	memcpy(nw_wifi_t970_mac, m, sizeof(m));
	(void)PE_parse_boot_argn("pong_wifi_noba", &noba, sizeof(noba));
	nw_wifi_t970_noba = noba != 0;
	wmac_rc = e;
	native_wifi_logf(6, "wifi-mac: %02x:%02x:%02x:%02x:%02x:%02x (file %d), block ack %s", m[0], m[1], m[2], m[3], m[4], m[5], e,
	    noba ? "declined" : "accepted");
}

int pong_wifi_join_usb(char *reply, size_t cap, const char *cmd);

int
pong_wifi_join_usb(char *reply, size_t cap, const char *cmd)
{
	if (cmd && strncmp(cmd, "wifijoin noba ", 14) == 0) {
		nw_wifi_t970_noba = cmd[14] == '1';
	}
	return snprintf(reply, cap, "wifijoin: saved %d saves %d tries %d last %d seq %u daemon joins/leaves %d state %d | "
	           "mac %02x:%02x:%02x:%02x:%02x:%02x file %d | block ack %s (next join)\n",
	           wj.loaded, wj.saves, wj.tries, wj.last_rc, wj.seq, wj.ops, wj.state,
	           nw_wifi_t970_mac[0], nw_wifi_t970_mac[1], nw_wifi_t970_mac[2], nw_wifi_t970_mac[3], nw_wifi_t970_mac[4],
	           nw_wifi_t970_mac[5], wmac_rc, nw_wifi_t970_noba ? "declined" : "accepted");
}
