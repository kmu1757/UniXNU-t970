#!/usr/bin/env python3
"""Run the Apple80211 half of drivers/PongWifi/PongWifiNet.cpp on a PC: request and event sizes of 18.7.10 and 27.3.1.

  test_wifi_abi.py [--drivers <checkout with drivers/PongWifi/PongWifiNet.cpp>] [--cxx c++]

The driver is edited as the build does it, with and without build.py's wifi_27(). The requests, the events and
pong_wifi_net_failed() are then cut out and compiled against a few stand-ins; the interface, the user client and the
packets are not. The same 18.7 session must give the same transcript with and without the 27 edits, and the 27 session
must fail without them.
"""
import argparse
import errno
import importlib.util
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path[:0] = [str(HERE), str(HERE / 'scripts'), str(REPO / 'scripts')]
import build   # noqa: E402

KIT = r"""
#include <cerrno>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
typedef uint64_t user_addr_t; typedef void *ifnet_t; typedef void *thread_call_param_t;
struct lck_mtx_t {}; struct lck_grp_t {}; typedef void (*thread_call_t)(void *, void *);
static int locked;
static void lck_mtx_lock(lck_mtx_t *) { if (locked++) abort(); }
static void lck_mtx_unlock(lck_mtx_t *) { if (--locked) abort(); }
static thread_call_t thread_call_allocate(thread_call_t f, void *) { return f; }
static void thread_call_enter(thread_call_t) {}
static void thread_call_enter_delayed(thread_call_t, uint64_t) {}
static void thread_call_cancel(thread_call_t) {}
enum { kMillisecondScale = 1000000 };
static void clock_interval_to_deadline(uint32_t, uint32_t, uint64_t *at) { *at = 0; }
static void IOSleep(unsigned) {}
static void *IOMallocData(size_t n) { return malloc(n); }
static void IOFreeData(void *p, size_t) { free(p); }
static int copyin(user_addr_t, void *, size_t) { abort(); }
static int copyout(const void *, user_addr_t, size_t) { abort(); }
enum { KEV_VENDOR_APPLE = 1, KEV_NETWORK_CLASS = 1, KEV_DL_SUBCLASS = 2, KEV_DL_LINK_OFF = 12, KEV_DL_LINK_ON = 13,
       IFF_RUNNING = 0x40, IFNET_FAMILY_ETHERNET = 2 };
struct net_event_data { uint32_t if_family, if_unit; char if_name[16]; };
static void ifnet_set_flags(ifnet_t, int, int) {}
struct kev_d_vectors { uint32_t data_length; void *data_ptr; };
struct kev_msg { uint32_t vendor_code, kev_class, kev_subclass, event_code; kev_d_vectors dv[5]; };
struct nw_bss_info { uint8_t bssid[6], ssid[32], ssid_len, ie[1024]; uint32_t ie_len, freq_mhz, age_ms; int signal_dbm; uint16_t beacon_int, caps; };
struct nw_wifi_status { unsigned state; uint8_t ssid[32], ssid_len, bssid[6]; uint32_t freq_mhz; int signal_dbm; };
enum { NW_STA_IDLE, NW_STA_SCANNING, NW_STA_AUTH, NW_STA_ASSOC, NW_STA_KEYS, NW_STA_UP };
enum { NW_RES_OK, NW_RES_FAILED, NW_RES_BAD_KEY, NW_RES_TIMEOUT };
static void nw_wifi_status_get(nw_wifi_status *s) { memset(s, 0, sizeof *s); s->signal_dbm = -50; }
static int nw_wifi_bss_count() { return 1; }
static int nw_wifi_bss_get(int, nw_bss_info *b) {
  memset(b, 0, sizeof *b); memcpy(b->ssid, "net", 3); b->ssid_len = 3; b->freq_mhz = 5180; b->signal_dbm = -50; b->ie_len = 1024; memset(b->ie, 0x5a, 1024); return 0; }
static int nw_wifi_scan(const uint8_t *, unsigned) { return 0; }
static void nw_wifi_disconnect() {}
static int nw_wifi_connect(const uint8_t *ssid, unsigned n, const uint8_t *bssid, const char *key, unsigned keyLength) {
  printf("connect %.*s bssid %02x..%02x key '%.*s'\n", (int)n, ssid, bssid ? bssid[0] : 0, bssid ? bssid[5] : 0, (int)keyLength, key ? key : ""); return 0; }
extern "C" void native_wifi_logf(int, const char *, ...) {}
extern "C" void pong_wifi_wake(void) {}
extern "C" unsigned nw_wifi_channel_list(unsigned *f, unsigned) { f[0] = 2412; f[1] = 5180; return 2; }
static bool is27;
extern "C" bool pong_user_is_27(void) { return is27; }
// the vectors joined and bounded as kev_post_msg() does it
static uint8_t event[2048]; static size_t eventLength;
extern "C" int pong_kev_post(struct kev_msg *m) {
  eventLength = 0;
  for (int i = 0; i < 5 && m->dv[i].data_length; i++) {
    if (eventLength + m->dv[i].data_length > sizeof event) abort();
    memcpy(event + eventLength, m->dv[i].data_ptr, m->dv[i].data_length); eventLength += m->dv[i].data_length; }
  unsigned set = 0; for (size_t i = 16; i < eventLength; i++) set += event[i] != 0;
  printf("event class %u code %u: %zu bytes, %s, %u set\n", m->kev_class, m->event_code, eventLength, m->kev_class == 6 ? (char *)event : "", set); return 0; }
#undef strlcpy
#define strlcpy(d, s, n) snprintf(d, n, "%s", s)
"""

RUN = r"""
static int ask(bool set, int type, void *data, uint32_t length, const char *what) {
  apple80211req rq = {}; strcpy(rq.req_if_name, "en0"); rq.req_type = type; rq.req_len = length; rq.req_data = (user_addr_t)data;
  lck_mtx_lock(gLock); const int e = apple80211(set, rq, true); lck_mtx_unlock(gLock);
  printf("%s %u -> %d len %u\n", what, length, e, rq.req_len); return e; }
template <class T> static void put(uint8_t *p, unsigned at, T v) { memcpy(p + at, &v, sizeof v); }
// Exactly as long as the request says, on the heap: AddressSanitizer catches a read past its end.
static void join(uint32_t length, uint32_t upper, uint32_t keyLength, uint32_t cipher) {
  uint8_t *a = (uint8_t *)malloc(length); memset(a, 0xee, length);   // what the driver takes from a field it should not shows
  const bool old = length == 0x250; const unsigned back = old ? 4 : 0;
  put(a, 0, 1u); put(a, 4, (uint16_t)2);
  if (old) { put(a, 6, (uint16_t)1); put(a, 8, (uint16_t)upper); } else { put(a, 8, 1u); put(a, 0xc, upper); }
  put(a, 0x10 - back, 3u); memcpy(a + 0x14 - back, "net", 3); memcpy(a + 0x34 - back, "\1\2\3\4\5\6", 6);
  put(a, 0x3c - back, 1u); put(a, 0x40 - back, keyLength); put(a, 0x44 - back, cipher); memcpy(a + 0x4c - back, "passphrase0123456789abcdefghijkl", 32);
  char what[64]; snprintf(what, sizeof what, "join auth %x", upper); ask(true, kAssociate, a, length, what); free(a); }
static void caps(uint32_t length) {
  uint8_t *c = (uint8_t *)malloc(length); memset(c, 0xee, length); ask(false, kCardCaps, c, length, "caps");
  for (uint32_t i = 0; i < length; i++) printf("%02x", c[i]); puts(""); free(c); }
int main(int argc, char **argv) {
  is27 = argc > 1 && !strcmp(argv[1], "27"); gIf = &gIf; gLock = new lck_mtx_t; gNotifications = deliver_notifications;
  if (is27) {
    join(0x290, 8, 10, 0xa); join(0x290, 8, 32, 6); join(0x290, 0x400, 10, 0xa); join(0x290, 0, 0, 0);
    join(0x290, 1, 10, 0xa); join(0x290, 8, 65, 0xa); join(0x28c, 8, 10, 0xa); join(0x294, 8, 10, 0xa); caps(23); caps(24);
  } else {
    for (uint32_t n : { 0x250u, 0x384u }) { join(n, 8, 10, 0xa); join(n, 8, 32, 6); join(n, 0x400, 10, 0xa); join(n, 0, 0, 0); join(n, 1, 10, 0xa); join(n, 8, 65, 0xa); }
    join(0x380, 8, 10, 0xa); for (uint32_t n = 1; n <= 19; n++) caps(n);
  }
  uint8_t *r = (uint8_t *)calloc(1, 0x8e8); ask(false, kScanResult, r, is27 ? 0x8e8 : 0x8d8, "scan result");
  unsigned tail = 0; for (unsigned i = 1164; i < 0x8e8; i++) tail += r[i]; printf("scan result tail %u\n", tail); free(r);
  on_scan_done(); on_connect_done(NW_RES_OK); on_connect_done(NW_RES_BAD_KEY); ask(false, kAssociateResult, nullptr, 0, "result");
  on_link_lost(3); gPendingNotifications = NotifyPower; deliver_notifications(nullptr, nullptr); pong_wifi_net_failed();
  return 0; }
"""

WANT_27 = """\
connect net bssid 01..06 key 'passphrase'
join auth 8 656 -> 0 len 656
connect net bssid 01..06 key '70617373706872617365303132333435363738396162636465666768696a6b6c'
join auth 8 656 -> 0 len 656
connect net bssid 01..06 key 'passphrase'
join auth 400 656 -> 0 len 656
connect net bssid 01..06 key ''
join auth 0 656 -> 0 len 656
join auth 1 656 -> EOPNOTSUPP len 656
join auth 8 656 -> 22 len 656
join auth 8 652 -> 22 len 652
join auth 8 660 -> 22 len 660
caps 23 -> 0 len 23
4c460a0000001000001800000000000000000000000000
caps 24 -> 0 len 23
4c460a0000001000001800000000000000000000000000ee
scan result 2280 -> 0 len 2280
scan result tail 0
event class 6 code 10: 16 bytes, en0, 0 set
event class 1 code 13: 24 bytes, , 0 set
event class 6 code 9: 556 bytes, en0, 0 set
event class 6 code 2: 16 bytes, en0, 0 set
event class 6 code 3: 16 bytes, en0, 0 set
event class 6 code 4: 48 bytes, en0, 7 set
event class 6 code 9: 556 bytes, en0, 0 set
result 0 -> 0 len 0
event class 1 code 12: 24 bytes, , 0 set
event class 6 code 4: 48 bytes, en0, 3 set
event class 6 code 1: 16 bytes, en0, 0 set
event class 1 code 12: 24 bytes, , 0 set
event class 6 code 9: 556 bytes, en0, 0 set
event class 6 code 1: 16 bytes, en0, 0 set
"""


def between(text, start, end):
    if text.count(start) != 1 or end not in text:
        raise SystemExit(f'PongWifiNet.cpp: {start!r} is not where this test expects it')
    at = text.index(start)
    return text[at:text.index(end, at)]


def edited(drivers, scripts, with_27):
    """PongWifiNet.cpp as build-t970-ath11k-link.py writes it, that script edited by build.py or not."""
    scripts.mkdir()
    script = scripts / 'build-t970-ath11k-link.py'
    shutil.copyfile(REPO / 'scripts' / script.name, script)
    if with_27:
        build.wifi_27(script)
    spec = importlib.util.spec_from_file_location('link_' + scripts.name, script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.ROOT = drivers
    return module.network_source(scripts).read_text(encoding='utf-8')


def program(text):
    return '\n'.join((KIT, 'namespace {', between(text, 'struct apple80211req {', '// What the address configuration exchanges'),
                      between(text, '// ---- Apple80211 ----\n', 'errno_t if_ioctl('), '}',
                      between(text, 'extern "C" void pong_wifi_net_failed(void) {', '\n// Called once the module has'), RUN))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--drivers', type=Path, default=REPO)
    parser.add_argument('--cxx', default='c++')
    args = parser.parse_args()
    if not (args.drivers / 'drivers/PongWifi/PongWifiNet.cpp').is_file():
        raise SystemExit(f'{args.drivers} has no drivers/PongWifi/PongWifiNet.cpp (git submodule); use --drivers')
    said = {}
    with tempfile.TemporaryDirectory() as directory:
        for name in ('shared', 'xnu27'):
            source = Path(directory, name + '.cpp')
            source.write_text(program(edited(args.drivers, Path(directory, name), name == 'xnu27')), encoding='utf-8')
            binary = Path(directory, name + '.run')
            subprocess.run([args.cxx, '-std=gnu++17', '-O1', '-g', '-Wall', '-Wno-unused-function', '-Wno-unused-const-variable',
                            '-Wno-unused-variable', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                            '-o', str(binary), str(source)], check=True)
            for user in ('18', '27'):
                said[name, user] = subprocess.run([str(binary), user], check=True, capture_output=True, text=True).stdout
    if said['shared', '18'] != said['xnu27', '18'] or '-> 0 len 900' not in said['xnu27', '18']:
        raise SystemExit('FAIL: the 18.7 session changed:\n' + said['xnu27', '18'])
    print(f"18.7: {len(said['xnu27', '18'].splitlines())} lines, the same with and without the 27 edits")
    # EOPNOTSUPP has another number on Linux than on Darwin.
    want = WANT_27.replace('EOPNOTSUPP', str(errno.EOPNOTSUPP))
    if said['xnu27', '27'] != want:
        raise SystemExit('FAIL: 27, got:\n' + said['xnu27', '27'])
    print(f'27: {len(want.splitlines())} lines as expected')
    if said['shared', '27'] == want or 'join auth 8 656 -> 22' not in said['shared', '27']:
        raise SystemExit('FAIL: the driver without the 27 edits passes as well, so this test shows nothing')
    print('control: without the edits the 27 session fails')


if __name__ == '__main__':
    main()
