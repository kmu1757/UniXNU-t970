/*
 * Pong / UniXNU init for iPadOS 27.3.1 (24C101): static arm64, installed as /pong/init and /sbin/launchd.
 * The kernel has mounted SystemOS and Data before this runs. It fills the gaps of 27's /private/var template, puts the board's
 * audio plug-in directory in place, tells the kernel which programs get the adapter libraries, and execs Apple's launchd.
 *
 * That launchd must keep its arm64e mark: the kernel turns its 27 behaviour on when pid 1 becomes an arm64e program, and only
 * while no other process has started. So nothing may be forked here.
 *
 * Not carried over from userland/init.c: every setup-finished preference, the locale and SpringBoard preferences beside them,
 * lockdown directories, the device-identity cache reset, epoch= (the kernel reads the RTC), var.skel seeding, the USB library and
 * the tweak rule.
 */
#include "mini.h"

#define UI_LIBRARY    "/pong/libpong-ui27.dylib"
#define CODEC_LIBRARY "/pong/libpong-audio-codecs27.dylib"

/* Apple clang may lower zero-initialized aggregates to bzero even freestanding. */
void bzero(void *p, size_t n) { memset(p, 0, n); }

/* What 27.3.1's own /private/var template lacks and a daemon or our UI library needs. Parents come first. An entry that exists is
 * left as it is. Mode, owner and path are those of the 18.7 root; uid 33 = _installd and 272 = _logd in 27's passwd too. */
static const struct { const char *path; int mode, id; } directories[] = {
    {"/private/var/keybags", 0700, 0},                          /* usermanagerd; the UI library wants it root-only */
    {"/private/var/containers", 0755, 0},
    {"/private/var/containers/Bundle", 0755, 0},
    {"/private/var/containers/Data", 0755, 0},
    {"/private/var/containers/Data/System", 0755, 0},
    {"/private/var/containers/Shared", 0755, 0},
    {"/private/var/containers/Shared/SystemGroup", 0755, 0},
    {"/private/var/cores", 01775, 0},
    {"/private/var/db/diagnostics/timesync", 0755, 272},
    {"/private/var/db/uuidtext", 0755, 272},
    {"/private/var/installd/Library", 0700, 33},
    {"/private/var/installd/Library/Caches", 0700, 33},
    {"/private/var/installd/Library/MobileInstallation", 0700, 33},
    {"/private/var/mobile/Containers", 0755, 501},
    {"/private/var/mobile/Containers/Data", 0755, 501},
    {"/private/var/mobile/Containers/Shared", 0755, 501},
    {"/private/var/mobile/Library/CoreDuet", 0755, 501},
    {"/private/var/mobile/Library/CoreDuet/Knowledge", 0700, 501},
    {"/private/var/mobile/Library/IdentityServices", 0755, 501},
    {"/private/var/mobile/Library/IdentityServices/PDS", 0700, 501},
    {"/private/var/mobile/Library/Pong", 0700, 501},            /* the UI library makes what is below */
    {"/private/var/root/Library/Caches", 0700, 0},
    {"/private/var/root/Library/Logs", 0700, 0},
    {"/private/var/preferences/FeatureFlags", 0755, 0},
    {"/private/var/preferences/FeatureFlags/Domain", 0755, 0},
};

static const char airplay_flags[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
    "<plist version=\"1.0\"><dict><key>airplayd</key><dict><key>Enabled</key><false/></dict></dict></plist>\n";

static const struct { const char *path, *text; int id; } files[] = {
    /* logd takes a log directory as it is when owner, mode and this marker are right; otherwise it asks logd_helper first. */
    {"/private/var/db/diagnostics/.migrated", "", 272},
    {"/private/var/db/diagnostics/timesync/.migrated", "", 272},
    {"/private/var/db/uuidtext/.migrated", "", 272},
    /* No AirPlay hardware provider here: with airplayd selected, 18.7's audiomxd waited for it until it killed itself. */
    {"/private/var/preferences/FeatureFlags/Domain/AirPlay.plist", airplay_flags, 0},
};

static int
make_directory(const char *path, int mode, int id)
{
    /* chmod last: chown may clear mode bits, and mkdir applies the umask */
    return mkdir(path, mode) || chown(path, id, id) || chmod(path, mode) ? -1 : 0;
}

static int
make_file(const char *path, const char *text, int id)
{
    ssize_t length = (ssize_t)strlen(text);
    int fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (fd < 0) return -1;
    int bad = length && write(fd, text, (size_t)length) != length;
    bad |= close(fd) != 0;
    if (!bad && !chown(path, id, id) && !chmod(path, 0644)) return 0;
    int error = errno;
    (void)unlink(path);                                         /* half a file would be kept by the next boot */
    errno = error;
    return -1;
}

static void
prepare_data(void)
{
    static const char probe[] = "/private/var/.pong-write-check";
    static const char zone[] = "/private/var/db/timezone/zoneinfo";
    struct stat root, var, st;
    int made = 0, errors = 0;

    if (stat("/", &root) || stat("/private/var", &var) || root.st_dev == var.st_dev) {
        puts("Pong init27: no separate Data volume; Data left alone");
        return;
    }
    (void)unlink(probe);
    int fd = open(probe, O_CREAT | O_EXCL | O_WRONLY, 0600);
    if (fd < 0) {
        printf("Pong init27: Data not writable: errno=%d\n", errno);
        return;
    }
    close(fd);
    (void)unlink(probe);

#define ENSURE(name, make) do { \
        if (lstat((name), &st) == 0) break; \
        if ((make) == 0) { made++; break; } \
        errors++; \
        printf("Pong init27: cannot make %s errno=%d\n", (name), errno); \
    } while (0)
    for (unsigned i = 0; i < sizeof(directories) / sizeof(directories[0]); i++)
        ENSURE(directories[i].path, make_directory(directories[i].path, directories[i].mode, directories[i].id));
    for (unsigned i = 0; i < sizeof(files) / sizeof(files[0]); i++)
        ENSURE(files[i].path, make_file(files[i].path, files[i].text, files[i].id));
    /* /usr/share/zoneinfo points here, and the template's localtime goes through it. */
    ENSURE(zone, symlink("/usr/share/zoneinfo.default", zone));
#undef ENSURE
    printf("Pong init27: Data ready, created=%d errors=%d\n", made, errors);
}

/* The physical audio plug-ins of 27 have no hardware here; show the board's directory in their place. The name stays "hal18": the
 * kernel compares exactly this path for pong_audio_hal=1 (bindfs then takes the copy on the Data volume). */
static void
prepare_audio_plugins(void)
{
    static const char ours[] = "/pong/audio-hal18", theirs[] = "/System/Library/Audio/Plug-Ins/HAL";
    struct stat st;

    if (lstat(ours, &st) || (st.st_mode & S_IFMT) != S_IFDIR || st.st_uid != 0 || (st.st_mode & 022)) {
        puts("Pong init27: no usable /pong/audio-hal18; Apple's audio plug-ins stay visible");
        return;
    }
    int result = mount("bindfs", theirs, MNT_RDONLY, (void *)(uintptr_t)ours);
    printf("Pong init27: audio plug-in view result=%d errno=%d\n", result, result ? errno : 0);
}

/* kern.exec_inject: "LIBRARY PROGRAM... ; LIBRARY PROGRAM...", at most 1023 characters, matched on the last part of the path. */
static const struct { const char *library, *rule; } injections[] = {
    {UI_LIBRARY, UI_LIBRARY " SpringBoard backboardd InputUI containermanagerd containermanagerd_system Preferences contextstored"
        " SBRendererService PowerUIAgent wifid usermanagerd lsd installd pkd runningboardd PosterBoard"},
    /* The 18.7 rule said tonelibraryd, which is no program's file name; it is com.apple.tonelibraryd. */
    {CODEC_LIBRARY, CODEC_LIBRARY " audiomxd AudioConverterService AUHostingServiceXPC_arrow Preferences com.apple.tonelibraryd"
        " SpringBoard"},
};

static void
configure_libraries(void)
{
    char rules[1024];
    size_t used = 0;
    struct stat st;

    for (unsigned i = 0; i < sizeof(injections) / sizeof(injections[0]); i++) {
        const char *rule = injections[i].rule;
        size_t length = strlen(rule);
        if (stat(injections[i].library, &st) || (st.st_mode & S_IFMT) != S_IFREG || st.st_uid != 0 || (st.st_mode & 022)) {
            printf("Pong init27: %s absent or not root's; not used\n", injections[i].library);
            continue;
        }
        if (used + length + 3 > sizeof(rules)) {
            printf("Pong init27: no room for the rule of %s\n", injections[i].library);
            continue;
        }
        if (used) { rules[used++] = ';'; rules[used++] = ' '; }
        memcpy(rules + used, rule, length);
        used += length;
    }
    if (!used) return;
    rules[used] = 0;
    int result = sysctlbyname("kern.exec_inject", NULL, NULL, rules, used + 1);
    printf("Pong init27: adapter libraries result=%d errno=%d\n", result, result ? errno : 0);
}

int
main(int argc, char **argv, char **envp)
{
    (void)argc; (void)argv; (void)envp;
    int fd = open("/dev/console", O_RDWR, 0);
    if (fd >= 0) {
        dup2(fd, 0); dup2(fd, 1); dup2(fd, 2);
        if (fd > 2) close(fd);
    }
    puts("Pong init27: iPadOS 27.3.1 24C101, static arm64");
    (void)chmod("/dev/console", 0666);                          /* programs that are not root write there too */
    (void)chdir("/");
    prepare_data();
    prepare_audio_plugins();
    configure_libraries();

    char *next[] = {"/sbin/launchd", NULL};
    char *env[] = {
        "PATH=/usr/bin:/bin:/usr/sbin:/sbin",
        "HOME=/var/root", "TMPDIR=/var/tmp/",
        "DYLD_SHARED_CACHE_DIR=/private/preboot/System/Library/Caches/com.apple.dyld/",
        "DYLD_FALLBACK_LIBRARY_PATH=/private/preboot/usr/lib",
        NULL
    };
    puts("Pong init27: exec /sbin/launchd.ios; stdin/stdout -> /dev/null, stderr -> /dev/console");
    /* launchd wants a non-interactive stdout before its pid 1 setup; its messages go to fd 2. */
    int null = open("/dev/null", O_RDWR, 0);
    if (null < 0 || dup2(null, 0) < 0 || dup2(null, 1) < 0) {
        dprintf(2, "Pong init27: /dev/null unavailable: errno=%d\n", errno);
        return 127;
    }
    if (null > 2) close(null);
    execve("/sbin/launchd.ios", next, env);
    dprintf(2, "Pong init27: launchd exec failed: errno=%d (%s)\n", errno, strerror(errno));
    return 127;                                                 /* the kernel panics on pid 1's exit, with this line above it */
}
