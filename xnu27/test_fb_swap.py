#!/usr/bin/env python3
"""Feed synthetic display requests of 22H374 (iPadOS 18.7) and 24C101 (27.3.1) to MiniIOMobileFramebuffer on a PC.

  test_fb_swap.py [--source <MiniIOMobileFramebuffer.cpp>] [--cxx c++]

The code under test is cut out of the driver, not copied here: the block of request offsets and the cases SwapEnd,
SetDigitalOutMode, Notifications and GetBlock of externalMethod(). Offsets of the two request formats are written down
again in FORMATS, from measurement and not from the driver. Every request sits in an allocation of exactly its size
under AddressSanitizer, filled with a pattern, so a wrong offset or a read past the end shows.
"""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent

HARNESS = r"""
#include <atomic>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <memory>
#include <thread>
#include <vector>
typedef int IOReturn;
typedef uint32_t mach_port_t;
typedef uint32_t UInt32;
enum { kIOReturnSuccess = 0, kIOReturnBadArgument = 1, kIOReturnUnsupported = 2 };
static std::atomic<int> logged;
static int armed, failures;
static void IOLog(const char *, ...) { logged++; }
static void IOLockLock(void *) {}
static void IOLockUnlock(void *) {}
static void bzero_(void *p, size_t n) { memset(p, 0, n); }
#define bzero bzero_
[[maybe_unused]] static bool OSCompareAndSwap(UInt32 from, UInt32 to, volatile UInt32 *at) { return __sync_bool_compare_and_swap(at, from, to); }
#define kFBTimingID 1
#define kFBColorID 1
enum { kFBMethodSwapEnd = 5, kFBMethodSetDigitalOutMode = 23, kFBMethodNotifications = 72, kFBMethodGetBlock = 79 };
@OFFSETS@
static uint32_t swapWord(const uint8_t *swap, unsigned offset) { uint32_t v; memcpy(&v, swap + offset, 4); return v; }

struct Seen { uint32_t id, surface[4], source[4][4], enabled[4], dest[4][4], set, cleared; };
struct Owner {
  int presented = 0; Seen seen;
  /* reads a request the way present(), presenter() and show() do: a copy of SWAP_SIZE bytes, then the offsets */
  IOReturn present(const uint8_t *from) {
    std::unique_ptr<uint8_t[]> swap(new uint8_t[SWAP_SIZE]);
    memcpy(swap.get(), from, SWAP_SIZE);
    seen.id = swapWord(swap.get(), SWAP_ID);
    for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
      seen.surface[layer] = swapWord(swap.get(), SWAP_SURFACE(layer));
      seen.enabled[layer] = swapWord(swap.get(), SWAP_ENABLED(layer));
      memcpy(seen.source[layer], swap.get() + SWAP_SOURCE(layer), 16);
      memcpy(seen.dest[layer], swap.get() + SWAP_DEST(layer), 16);
    }
    seen.set = swapWord(swap.get(), SWAP_LAYERS_SET);
    seen.cleared = swapWord(swap.get(), SWAP_LAYERS_CLEARED);
    presented++;
    return kIOReturnSuccess;
  }
};
struct Args {
  const uint64_t *scalarInput; uint32_t scalarInputCount; const void *structureInput; uint32_t structureInputSize;
  void *structureOutput; uint32_t structureOutputSize;
};
struct Client {
  Owner own, *fOwner = &own; void *fLock = nullptr; bool f27 = false, fVSyncRunning = false, fClosed = false;
  mach_port_t fPorts[kFBNotifyTypes] = {}; uint64_t fCallbacks[kFBNotifyTypes] = {}, fRefcons[kFBNotifyTypes] = {};
  static constexpr mach_port_t NULLPORT = 0;
  void armVSync() { armed++; }
  IOReturn call(uint32_t selector, Args *args) {
    const uint64_t *in = args->scalarInput;
    switch (selector) {
@CASES@
    default: break;
    }
    return kIOReturnUnsupported;
  }
  IOReturn swap(const void *p, uint32_t size) { Args a = {nullptr, 0, p, size, nullptr, 0}; return call(kFBMethodSwapEnd, &a); }
  IOReturn mode(uint64_t color, uint64_t timing, uint32_t count = 2) {
    uint64_t in[2] = {color, timing}; Args a = {in, count, nullptr, 0, nullptr, 0}; return call(kFBMethodSetDigitalOutMode, &a);
  }
  IOReturn notify(uint64_t callback, uint64_t type) {
    uint64_t in[4] = {callback, 0x77, type, 0}; Args a = {in, 4, nullptr, 0, nullptr, 0}; return call(kFBMethodNotifications, &a);
  }
  IOReturn block(uint64_t which, uint8_t *out, uint32_t size) {
    Args a = {&which, 1, nullptr, 0, out, size}; return call(kFBMethodGetBlock, &a);
  }
};
#define CHECK(x) do { if (!(x)) { failures++; printf("FAIL %s:%d %s\n", what, __LINE__, #x); } } while (0)

/* measured, not taken from the driver */
struct Format { const char *name; uint32_t size, id, surface, source, enabled, dest, set, cleared; };
static const Format FORMATS[] = {
  { "18.7",   0x514, 0x98, 0x9c, 0xac, 0xec, 0x10c, 0x14c, 0x150 },
  { "27.3.1", 0x830, 0xd8, 0xdc, 0xec, 0x12c, 0x14c, 0x18c, 0x190 },
};
struct Layers { const char *name; unsigned count; uint32_t set, cleared; int32_t x; };
static const Layers LAYERS[] = {
  { "none", 0, 0, 0, 0 }, { "one", 1, 1, 0xe, 0 }, { "two", 2, 3, 0xc, 10 }, { "three", 3, 7, 8, -5 }, { "four", 4, 0xf, 0, 1 },
  /* a layer count the format has no room for: the bits come through, only four layers are ever read */
  { "mask beyond four", 4, 0xffffffff, 0xfffffff0, INT32_MIN }, { "coordinates at the limit", 4, 0xf, 0, INT32_MAX },
};

int main() {
  const char *what = "";
  auto put = [](uint8_t *p, uint32_t at, uint32_t v) { memcpy(p + at, &v, 4); };
  unsigned swaps = 0, sizes = 0;
  setvbuf(stdout, nullptr, _IONBF, 0);             /* a sanitizer stops the program without flushing */

  for (const Format &f : FORMATS) for (const Layers &l : LAYERS) {
    what = f.name;
    for (int fill : { 0, 0xa5 }) {
      std::unique_ptr<uint8_t[]> raw(new uint8_t[f.size]);
      uint8_t *p = raw.get();
      Seen want = {};
      memset(p, fill, f.size);
      put(p, f.id, want.id = 0x12345678 + l.count);
      for (unsigned i = 0; i < 4; i++) {
        put(p, f.surface + 4 * i, want.surface[i] = i < l.count ? 100 + i : 0);
        put(p, f.enabled + 4 * i, want.enabled[i] = i < l.count);
        for (unsigned j = 0; j < 4; j++) {
          put(p, f.source + 16 * i + 4 * j, want.source[i][j] = (uint32_t)l.x + 1000 * i + j);
          put(p, f.dest + 16 * i + 4 * j, want.dest[i][j] = (uint32_t)l.x + 50000 + 1000 * i + j);
        }
      }
      put(p, f.set, want.set = l.set);
      put(p, f.cleared, want.cleared = l.cleared);
      Client c;
      IOReturn r = c.swap(p, f.size);
      swaps++;
      if (r || c.own.presented != 1 || memcmp(&want, &c.own.seen, sizeof(want))) {
        failures++;
        printf("FAIL %s, layers: %s: result %d, id %#x for %#x, set %#x for %#x\n", f.name, l.name, r, c.own.seen.id, want.id,
            c.own.seen.set, want.set);
      }
    }
  }

  /* First, while nothing has been reported yet. Four clients at once, two of each system, each sending its own swaps
   * and bad sizes in turn: every swap arrives, the systems do not mix, four bad sizes make four reports. */
  what = "clients at once";
  {
    Client c[4]; std::atomic<int> wrong{0}; std::vector<std::thread> threads; const int before = logged;
    for (unsigned n = 0; n < 4; n++) threads.emplace_back([&, n] {
      const Format &f = FORMATS[n % 2];
      std::unique_ptr<uint8_t[]> raw(new uint8_t[f.size]()), bad(new uint8_t[0x831]());
      uint8_t block[0x2c];
      for (uint32_t i = 0; i < 20000; i++) {
        uint32_t id = n << 24 | i;
        memcpy(raw.get() + f.id, &id, 4);
        wrong += c[n].swap(raw.get(), f.size) != 0 || c[n].own.seen.id != id;
        wrong += c[n].swap(bad.get(), 0x513) != kIOReturnBadArgument || c[n].swap(bad.get(), 0x831) != kIOReturnBadArgument;
        wrong += c[n].swap(bad.get(), 0x7f0) != kIOReturnBadArgument;
        wrong += c[n].block(0x41, block, 0x2b) != kIOReturnUnsupported;
        wrong += c[n].f27 != (n % 2 == 1);
      }
    });
    for (auto &t : threads) t.join();
    CHECK(wrong == 0);
    for (auto &x : c) CHECK(x.own.presented == 20000);
    if (logged - before != 4) { failures++; printf("FAIL %s: %d reports of four bad sizes\n", what, logged - before); }
  }

  /* every other size up to the largest inline request is refused, and the log is not filled with them */
  what = "sizes";
  for (uint32_t size = 0; size <= 4096; size++) {
    if (size == 0x514 || size == 0x830) continue;
    std::unique_ptr<uint8_t[]> raw(new uint8_t[size ? size : 1]());
    Client c;
    IOReturn first = c.swap(raw.get(), size), second = c.swap(raw.get(), size);
    if (first != kIOReturnBadArgument || second != first || c.own.presented || c.f27) {
      if (!failures++) printf("FAIL size %#x: %d %d, presented %d\n", size, first, second, c.own.presented);
    }
    sizes++;
  }
  if (logged > 8) { failures++; printf("FAIL %s: %d reports\n", what, logged.load()); }
  { Client c; CHECK(c.swap(nullptr, 0x514) == kIOReturnBadArgument); CHECK(c.swap(nullptr, 0x830) == kIOReturnBadArgument); }

  what = "mode block";
  struct { uint64_t block; uint32_t size; IOReturn result; } const blocks[] = {
    { 0x40, 0x2c, 0 }, { 0x40, 12, 0 }, { 0x40, 11, kIOReturnBadArgument }, { 0x40, 0x100, 0 },
    { 0x41, 0x2c, 0 }, { 0x41, 0x2b, kIOReturnUnsupported }, { 0x41, 0x30, kIOReturnUnsupported }, { 0x41, 0, kIOReturnUnsupported },
    { 0x3f, 0x2c, kIOReturnUnsupported }, { 0x42, 0x2c, kIOReturnUnsupported }, { 0x48, 0xc5c, kIOReturnUnsupported },
    { 0x4a, 0x808, kIOReturnUnsupported }, { 0x4a, 0xc5c, kIOReturnUnsupported }, { 0x4c, 0x808, kIOReturnUnsupported },
    { 0x4b, 0x20, kIOReturnUnsupported }, { 0x12, 0x20, kIOReturnUnsupported },   /* 24C101: asked by CoreBrightness (0x12: and libEDR) */
    { 0x4d, 0x2c, kIOReturnUnsupported }, { 0x100000041ull, 0x2c, kIOReturnUnsupported },
  };
  for (auto &b : blocks) {
    std::unique_ptr<uint8_t[]> raw(new uint8_t[b.size ? b.size : 1]);
    uint8_t *p = raw.get();
    memset(p, 0xa5, b.size);
    Client c;
    IOReturn r = c.block(b.block, p, b.size);
    if (r != b.result) { failures++; printf("FAIL block %#llx size %#x: %d for %d\n", (unsigned long long)b.block, b.size, r, b.result); }
    if (r == 0) {
      CHECK(swapWord(p, 0) == 0 && swapWord(p, 4) == kFBColorID && swapWord(p, 8) == kFBTimingID);
      for (uint32_t i = 12; i < b.size; i++) CHECK(p[i] == 0);
    }
    CHECK(c.f27 == (b.block == 0x41 && r == 0));
  }

  what = "notification types";
  for (uint64_t type = 0; type < 40; type++) {
    Client c;
    CHECK(c.notify(0x1000, type) == (type < 12 ? kIOReturnSuccess : kIOReturnBadArgument));
    if (type < 12) CHECK(c.fCallbacks[type] == 0x1000 && c.fRefcons[type] == 0x77);
    Client d; int before = armed;
    for (auto &port : d.fPorts) port = 9;
    d.notify(0x1000, type);
    CHECK(armed - before == (type == 5));         /* only the refresh starts the timer */
  }
  { Client c; CHECK(c.notify(1, ~0ull) == kIOReturnBadArgument); CHECK(c.notify(1, 0x100000005ull) == kIOReturnBadArgument); }

  what = "setting the mode";
  { Client c; CHECK(c.mode(1, 1) == kIOReturnUnsupported);          /* 18.7: as before */
    std::unique_ptr<uint8_t[]> a(new uint8_t[0x514]()), b(new uint8_t[0x830]()); uint8_t block[0x2c];
    c.swap(a.get(), 0x514); c.block(0x40, block, sizeof(block)); CHECK(c.mode(1, 1) == kIOReturnUnsupported);
    Client d; d.swap(b.get(), 0x830); CHECK(d.mode(1, 1) == 0);
    Client e; e.block(0x41, block, sizeof(block)); CHECK(e.mode(1, 1) == 0);
    CHECK(e.mode(1, 2) == kIOReturnUnsupported); CHECK(e.mode(2, 1) == kIOReturnUnsupported);
    CHECK(e.mode(0x100000001ull, 1) == kIOReturnUnsupported); CHECK(e.mode(1, 1, 1) == kIOReturnBadArgument);
    CHECK(e.mode(1, 1, 0) == kIOReturnBadArgument);
  }
  printf("%u swaps, 4 clients at once, %u refused sizes, %d reports, %zu blocks, 40 notification types: %d failures\n", swaps,
      sizes, logged.load(), sizeof(blocks) / sizeof(blocks[0]), failures);
  return failures != 0;
}
"""


def cut(text, start, end):
    first = text.index(start)
    return text[first:text.index(end, first + len(start))]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--source', type=Path, default=HERE / 'files/iokit/Kernel/MiniIOMobileFramebuffer.cpp')
    parser.add_argument('--cxx', default=shutil.which('clang++') or shutil.which('g++') or 'c++')
    args = parser.parse_args()
    text = args.source.read_text(encoding='utf-8')
    method = text[text.index('IOMobileFramebufferUserClient::externalMethod('):]
    cases = [cut(method, f'\tcase kFBMethod{name}:', '\n\tcase kFBMethod') + '\n' for name in
             ('SwapEnd', 'SetDigitalOutMode', 'Notifications', 'GetBlock') if f'\tcase kFBMethod{name}:' in method]
    # a port is a pointer in the kernel, a number here
    body = ''.join(cases).replace('fPorts[in[2]] != NULL', 'fPorts[in[2]] != NULLPORT')
    program = HARNESS.replace('@OFFSETS@', cut(text, '#define SWAP_SIZE ', '#define kFBRefreshHz')).replace('@CASES@', body)
    with tempfile.TemporaryDirectory() as scratch:
        source, binary = Path(scratch) / 'fb_swap.cpp', Path(scratch) / 'fb_swap'
        source.write_text(program, encoding='utf-8', newline='\n')
        subprocess.run([args.cxx, '-std=c++17', '-O1', '-g', '-pthread', '-Wall', '-Wextra', '-Werror', '-Wno-implicit-fallthrough',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all', source, '-o', binary], check=True)
        return subprocess.run([binary]).returncode


if __name__ == '__main__':
    sys.exit(main())
