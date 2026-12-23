#!/usr/bin/env python3
"""Run the patched NativeUfs root parser on a PC against good, truncated and corrupted SHNGEXT1 tables.

  test_ufs_extents.py [--native-ufs <drivers/NativeUfs checkout>] [--cxx c++]

Compiles RootLayout.h twice with a fake disk: with scripts/patch_native_ufs_t970.py alone (the 18.7 behaviour, as the
control: the same tables must be accepted there, or the cases prove nothing) and with scripts/ufs_extents_27.py on top.
The disk is synthetic, with the size, start and extent count of the image in use; the real table is not in this repo.
"""
import argparse
import io
from contextlib import redirect_stdout
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent

HARNESS = r"""
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <strings.h>
#include <algorithm>
#include <array>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <vector>
typedef int IOReturn;
enum { kIOReturnSuccess = 0, kIOReturnIOError = 5, kDataMax = 131072 };
static struct { const char *stage; uint64_t first, last; uint32_t magic0, magic1, manifest, windows; } gRootDiagnostic;
static std::map<uint64_t, std::array<uint8_t, 4096>> disk;
static uint64_t badLba, argPinned, argExtents;
static IOReturn hostRead4k (int, uint64_t lba, uint32_t blocks, uint8_t *to) {
  if (blocks > kDataMax / 4096) return kIOReturnIOError;
  for (uint32_t i = 0; i < blocks; ++i) {
    if (badLba && lba + i == badLba) return kIOReturnIOError;
    auto at = disk.find (lba + i);
    if (at == disk.end ()) memset (to + 4096 * i, 0, 4096); else memcpy (to + 4096 * i, at->second.data (), 4096);
  }
  return kIOReturnSuccess;
}
static bool PE_parse_boot_argn (const char *name, void *to, size_t size) {
  uint64_t value = !strcmp (name, "pong_shngroot_4k") ? argPinned : !strcmp (name, "pong_extents_4k") ? argExtents : 0;
  if (value) memcpy (to, &value, size);
  return value != 0;
}
#define IOLog(...) ((void) 0)
// Not SHA-256: the manifest is written with the same function, and its hash is not what is tested.
struct SHA256_CTX { uint64_t sum; };
static void SHA256_Init (SHA256_CTX *c) { c->sum = 14695981039346656037ULL; }
static void SHA256_Update (SHA256_CTX *c, const void *data, size_t n) {
  for (size_t i = 0; i < n; ++i) c->sum = (c->sum ^ static_cast<const uint8_t *> (data)[i]) * 1099511628211ULL;
}
static void SHA256_Final (uint8_t *out, SHA256_CTX *c) { for (int i = 0; i < 32; ++i) out[i] = uint8_t (c->sum >> (i % 8 * 8)); }
#include "RootLayout.h"

static const uint64_t kFirst = 3136000, kLast = 62300000, kPinned = 3494400, kImage = 0x4d9300000ULL;
static const uint32_t kCount = 2760;
struct Table { ShngExtentHeader h; std::vector<ShngExtentEntry> e; uint32_t lostBlocks; bool sealed; };

static void put (uint64_t lba, const void *data, size_t size) {
  for (size_t at = 0; at < size; at += 4096) {
    auto &block = disk[lba + at / 4096];
    block.fill (0);
    memcpy (block.data (), static_cast<const uint8_t *> (data) + at, std::min<size_t> (4096, size - at));
  }
}
static void put32 (uint8_t *at, uint32_t v) { memcpy (at, &v, 4); }
static void put64 (uint8_t *at, uint64_t v) { memcpy (at, &v, 8); }

static Table goodTable () {
  Table t = {{0x31545845474e4853ULL, 1, kCount, kImage, 0, 0}, {}, 0, false};
  std::mt19937_64 random (27);
  uint64_t logical = 0, physical = kPinned, total = kImage / 4096;
  std::vector<uint64_t> place;
  for (uint32_t i = 1; i < kCount; ++i) place.push_back (3600000 + 20000ULL * i);
  std::shuffle (place.begin (), place.end (), random);
  for (uint32_t i = 0; i < kCount; ++i) {
    uint64_t left = total - logical, n = i + 1 == kCount ? left : 512 * (1 + random () % 6);
    t.e.push_back ({logical, i ? place[i - 1] : physical, uint32_t (n), 0});
    logical += n;
  }
  // The rest landed in the last extent: give it room of its own.
  t.e.back ().physicalLba = 59000000 - t.e.back ().blockCount;
  return t;
}

static void buildDisk (const Table &table, uint64_t tableLba) {
  disk.clear ();
  uint8_t entries[128 * 32] = {}, header[4096] = {}, manifest[4096] = {};
  for (int i = 0; i < 16; ++i) entries[i] = entries[128 + i] = uint8_t (i + 1);
  put64 (entries + 32, 104723); put64 (entries + 40, 122130); entries[56] = 'b';
  put64 (entries + 128 + 32, kFirst); put64 (entries + 128 + 40, kLast);
  for (int i = 0; i < 8; ++i) entries[128 + 56 + 2 * i] = uint8_t ("userdata"[i]);
  put32 (header, 0x20494645); put32 (header + 4, 0x54524150); put32 (header + 8, 0x10000); put32 (header + 12, 92);
  put64 (header + 24, 1); put64 (header + 32, 62400000); put64 (header + 40, 6); put64 (header + 48, 62390000);
  put64 (header + 72, 2); put32 (header + 80, 32); put32 (header + 84, 128);
  put32 (header + 88, rootCrc32 (entries, sizeof entries));
  put32 (header + 16, rootCrc32 (header, 92, true));
  put (1, header, 4096); put (2, entries, 4096);
  memcpy (manifest, "SHNGROOT", 8); put32 (manifest + 8, 1); put32 (manifest + 12, 3); put64 (manifest + 16, kImage);
  const struct { const char *name; uint64_t offset, size; } windows[] = {
    {"OS", 0x100000, 0x198000000}, {"SystemOS", 0x198100000, 0x141000000}, {"Data", 0x2d9100000, 0x200200000}};
  for (int i = 0; i < 3; ++i) {
    uint8_t *w = manifest + 24 + 128 * i;
    strcpy (reinterpret_cast<char *> (w), windows[i].name);
    put64 (w + 32, windows[i].offset); put64 (w + 40, windows[i].size); put32 (w + 48, 512); put32 (w + 52, 1);
  }
  SHA256_CTX c; SHA256_Init (&c); SHA256_Update (&c, manifest, 4064); SHA256_Final (manifest + 4064, &c);
  put (kPinned, manifest, 4096);
  if (tableLba) {
    std::vector<uint8_t> raw (sizeof table.h + table.e.size () * sizeof (ShngExtentEntry));
    ShngExtentHeader h = table.h;
    if (!table.sealed)
      h.crc32 = rootCrc32 (reinterpret_cast<const uint8_t *> (table.e.data ()), table.e.size () * sizeof (ShngExtentEntry));
    memcpy (raw.data (), &h, sizeof h);
    memcpy (raw.data () + sizeof h, table.e.data (), raw.size () - sizeof h);
    put (tableLba, raw.data (), raw.size ());
    for (uint32_t i = 0; i < table.lostBlocks; ++i) disk.erase (tableLba + (raw.size () + 4095) / 4096 - 1 - i);
  }
}

static void seal (Table &t) {   // keep the CRC of the table as it is now, so that later changes break it
  t.h.crc32 = rootCrc32 (reinterpret_cast<const uint8_t *> (t.e.data ()), t.e.size () * sizeof (ShngExtentEntry));
  t.sealed = true;
}

int main () {
  struct Case { const char *name; const char *why; std::function<void (Table &)> spoil; uint64_t pinned, extents, bad; };
  const uint64_t P = kPinned, T = kPinned + 1, S = 61000000;
  auto same = [] (Table &) {};
  const Case cases[] = {
    {"good, pinned", nullptr, same, P, 0, 0},
    {"good, separate table", nullptr, same, 0, S, 0},
    {"good, both args", nullptr, same, P, T, 0},
    {"no table on disk", "extent table magic", [] (Table &t) { t.h.magic = 0; }, P, 0, 0},
    {"truncated: last block lost", "extent table CRC", [] (Table &t) { t.lostBlocks = 1; }, P, 0, 0},
    {"truncated: only the first block", "extent table CRC", [] (Table &t) { t.lostBlocks = 16; }, P, 0, 0},
    {"truncated: fewer entries, valid CRC", "extent table shorter than the image",
      [] (Table &t) { t.e.resize (1500); t.h.extentCount = 1500; }, P, 0, 0},
    {"corrupted: one bit of an entry", "extent table CRC", [] (Table &t) { seal (t); t.e[1700].physicalLba ^= 1; }, P, 0, 0},
    {"corrupted: CRC field", "extent table CRC", [] (Table &t) { seal (t); t.h.crc32 ^= 1; }, P, 0, 0},
    {"version 2", "extent table version/count", [] (Table &t) { t.h.version = 2; }, P, 0, 0},
    {"count 0", "extent table version/count", [] (Table &t) { t.h.extentCount = 0; }, P, 0, 0},
    {"count 4097", "extent table version/count", [] (Table &t) { t.h.extentCount = 4097; }, P, 0, 0},
    {"empty extent", "extent table entry", [] (Table &t) { t.e[9].blockCount = 0; }, P, 0, 0},
    {"gap", "extent table gap or overlap", [] (Table &t) { t.e[9].blockCount -= 1; }, P, 0, 0},
    {"logical overlap", "extent table gap or overlap", [] (Table &t) { t.e[9].blockCount += 1; }, P, 0, 0},
    {"swapped entries", "extent table gap or overlap", [] (Table &t) { std::swap (t.e[9], t.e[10]); }, P, 0, 0},
    {"extent below userdata", "extent outside userdata", [] (Table &t) { t.e[9].physicalLba = 104723; }, P, 0, 0},
    {"extent past userdata", "extent outside userdata", [] (Table &t) { t.e[9].physicalLba = kLast; }, P, 0, 0},
    {"extent address overflow", "extent outside userdata", [] (Table &t) { t.e[9].physicalLba = ~0ULL; }, P, 0, 0},
    {"two extents on one block", "extents share a block",
      [] (Table &t) { t.e[9].physicalLba = t.e[4].physicalLba + t.e[4].blockCount - 1; }, P, 0, 0},
    {"table of another image", "extent table is not of the pinned image", [] (Table &t) { t.e[0].physicalLba -= 4096; }, P, 0, 0},
    {"first block unreadable", "extent table read", same, P, 0, T},
    {"later block unreadable", "extent table read", same, P, 0, T + 9},
    {"table address in another partition", "extent table outside userdata", same, 0, 104800, 0},
  };
  int failed = 0;
  for (const Case &c : cases) {
    Table t = goodTable ();
    c.spoil (t);
    argPinned = c.pinned; argExtents = c.extents; badLba = c.bad;
    buildDisk (t, c.extents ? c.extents : T);
    gExtentCount = 0; gContiguousBase4k = gContiguousTotal4k = 0;
    RootLayout layout;
    const char *why = nullptr;
    bool found = findRootLayout (&layout, &why) && layout.manifestStatus == 0;
    bool right;
#if CONTROL
    // 18.7: every bad table is accepted, with the wrong place for a block of the second extent or no table at all.
    right = c.why ? found || c.extents == 104800 : found && gExtentCount == kCount;
#else
    if (c.why) {
      right = !found && why && !strcmp (why, c.why) && gExtentCount == 0;
    } else {
      right = found && layout.windows == 3 && gExtentCount == kCount && layout.userdataFirst == kPinned &&
              layout.userdataLast - layout.userdataFirst + 1 == kImage / 4096;
      for (const auto &e : t.e) {
        uint64_t at = 0; uint32_t left = 0;
        right = right && translateFileBlock4k (e.logicalBlock, &at, &left) && at == e.physicalLba && left == e.blockCount;
        right = right && translateFileBlock4k (e.logicalBlock + e.blockCount - 1, &at, &left) &&
                at == e.physicalLba + e.blockCount - 1 && left == 1;
      }
      uint64_t at = 0; uint32_t left = 0;
      right = right && !translateFileBlock4k (kImage / 4096, &at, &left);
    }
#endif
    printf ("%s %-36s %s%s%s extents=%u\n", right ? "PASS" : "FAIL", c.name, found ? "accepted" : "refused",
            !found && why ? ": " : "", !found && why ? why : "", gExtentCount);
    failed += !right;
  }
#if !CONTROL
  // Neither boot-arg: no table is asked for, and the partition itself is the image, as before.
  buildDisk (goodTable (), 0);
  std::array<uint8_t, 4096> manifest = disk[kPinned];
  disk[kFirst] = manifest;
  argPinned = argExtents = badLba = 0; gExtentCount = 0;
  RootLayout layout; const char *why = nullptr; uint64_t at = 0; uint32_t left = 0;
  bool right = findRootLayout (&layout, &why) && !layout.manifestStatus && layout.userdataFirst == kFirst &&
               layout.userdataLast == kLast && translateFileBlock4k (5, &at, &left) && at == kFirst + 5;
  printf ("%s no table asked for\n", right ? "PASS" : "FAIL");
  failed += !right;
#endif
  printf ("%d failed\n", failed);
  return failed != 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--native-ufs', type=Path, default=HERE.parent / 'drivers/NativeUfs')
    parser.add_argument('--cxx', default='c++')
    args = parser.parse_args()
    sys.path[:0] = [str(HERE / 'scripts'), str(HERE.parent / 'scripts')]
    import patch_native_ufs_t970
    import ufs_extents_27
    failed = 0
    with tempfile.TemporaryDirectory() as scratch:
        for control in (1, 0):
            source = Path(scratch) / ('18.7' if control else '27')
            source.mkdir()
            shutil.copy(args.native_ufs / 'RootLayout.h', source)
            with redirect_stdout(io.StringIO()):
                patch_native_ufs_t970.patch_native_ufs(source)
                if not control:
                    ufs_extents_27.refuse_bad_extent_tables(source)
                    once = (source / 'RootLayout.h').read_bytes()
                    ufs_extents_27.refuse_bad_extent_tables(source)
                    assert once == (source / 'RootLayout.h').read_bytes(), 'the second run changed the file'
            (source / 'test.cpp').write_text(HARNESS, encoding='utf-8')
            subprocess.run([args.cxx, '-std=c++17', '-O1', '-Wall', '-Wno-format', f'-DCONTROL={control}', '-I', str(source),
                            str(source / 'test.cpp'), '-o', str(source / 'test')], check=True)
            print(f'--- {source.name}' + (': control, bad tables are accepted' if control else ': bad tables are refused'),
                  flush=True)
            failed |= subprocess.run([str(source / 'test')]).returncode
    raise SystemExit(failed)


if __name__ == '__main__':
    main()
