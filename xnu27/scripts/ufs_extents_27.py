"""NativeUfs for xnu-12377: refuse a bad SHNGEXT1 extent table instead of reading the image as one contiguous run.

scripts/patch_native_ufs_t970.py, shared with the 18.7 build, logs a table error and goes on with "logical block N is
at first + N". The pinned image has thousands of extents, so past the first one that reads, and on a writable boot
writes, blocks of other files. This runs after that patch. A table is asked for by either boot-arg (pong_shngroot_4k,
pong_extents_4k); any error in it makes findRootLayout() fail, and the caller then publishes no disk and boots on.
Checked on a PC by xnu27/test_ufs_extents.py.
"""

LOADER = r"""// nullptr when the table is loaded; else why not, and no extent is kept.
// first/last: the userdata partition in the GPT. pinned: where the image starts, 0 when not given.
static const char *loadShngExtentTable(uint64_t tableLba4k, uint64_t pinned, uint64_t first, uint64_t last,
                                       uint64_t *coveredBlocks) {
  if (tableLba4k < first || tableLba4k > last) return "extent table outside userdata";
  if (hostRead4k(0, tableLba4k, 1, gScratch) != kIOReturnSuccess) return "extent table read";
  const ShngExtentHeader *hdr = reinterpret_cast<const ShngExtentHeader *>(gScratch);
  if (hdr->magic != 0x31545845474e4853ULL) return "extent table magic";
  const uint32_t count = hdr->extentCount;
  if (hdr->version != 1 || hdr->reserved || !count || count > kMaxExtents) return "extent table version/count";
  const uint32_t blocks = (sizeof(ShngExtentHeader) + count * sizeof(ShngExtentEntry) + 4095) / 4096;
  if (blocks > kDataMax / 4096 || blocks - 1 > last - tableLba4k) return "extent table size";
  if (blocks > 1 && hostRead4k(0, tableLba4k, blocks, gScratch) != kIOReturnSuccess) return "extent table read";
  const uint8_t *entries = gScratch + sizeof(ShngExtentHeader);
  if (hdr->extentCount != count || rootCrc32(entries, count * sizeof(ShngExtentEntry)) != hdr->crc32)
    return "extent table CRC";
  const ShngExtentEntry *entry = reinterpret_cast<const ShngExtentEntry *>(entries);
  uint64_t covered = 0;
  for (uint32_t i = 0; i < count; i++) {
    if (!entry[i].blockCount || entry[i].reserved) return "extent table entry";
    if (entry[i].logicalBlock != covered) return "extent table gap or overlap";
    if (entry[i].physicalLba < first || entry[i].physicalLba > last ||
        entry[i].blockCount - 1 > last - entry[i].physicalLba)
      return "extent outside userdata";
    for (uint32_t j = 0; j < i; j++) {
      if (entry[i].physicalLba < entry[j].physicalLba + entry[j].blockCount &&
          entry[j].physicalLba < entry[i].physicalLba + entry[i].blockCount)
        return "extents share a block";
    }
    covered += entry[i].blockCount;
  }
  if (!hdr->totalBytes || (hdr->totalBytes - 1) / 4096 >= covered) return "extent table shorter than the image";
  if (pinned && entry[0].physicalLba != pinned) return "extent table is not of the pinned image";
  for (uint32_t i = 0; i < count; i++) gExtents[i] = entry[i];
  gExtentCount = count;
  *coveredBlocks = covered;
  return nullptr;
}
"""

ASKED = """  if (PE_parse_boot_argn ("pong_shngroot_4k", &pinnedLba, sizeof (pinnedLba)) && pinnedLba != 0) {
    layout->userdataFirst = pinnedLba;
    layout->userdataLast = pinnedLba + (20ULL * 1024 * 1024 * 1024 / 4096) - 1;
  } else if (extentsLba != 0) {
    if (loadShngExtentTable(extentsLba, 0)) {
      layout->userdataFirst = gExtents[0].physicalLba;
      layout->userdataLast = layout->userdataFirst + (20ULL * 1024 * 1024 * 1024 / 4096) - 1;
    }
  }
"""
ASKED_27 = """  PE_parse_boot_argn ("pong_shngroot_4k", &pinnedLba, sizeof (pinnedLba));
  if (extentsLba != 0 || pinnedLba != 0) {
    gRootDiagnostic.stage = "extent table";
    uint64_t coveredBlocks = 0;
    *why = loadShngExtentTable (extentsLba ? extentsLba : pinnedLba + 1, pinnedLba,
                                layout->userdataFirst, layout->userdataLast, &coveredBlocks);
    if (*why) {
      IOLog ("PONG_UFS: SHNGEXT1 refused: %s; table=%llx pinned=%llx; no disk is published\\n", *why,
             (unsigned long long) extentsLba, (unsigned long long) pinnedLba);
      return false;
    }
    // As if the image were a partition of its own: the manifest may not reach past the blocks the table covers.
    layout->userdataFirst = gExtents[0].physicalLba;
    layout->userdataLast = layout->userdataFirst + coveredBlocks - 1;
  }
"""
AFTER_MANIFEST = """          if (extentsLba != 0) {
            if (gExtentCount == 0) loadShngExtentTable(extentsLba, imageBytes);
          } else if (pinnedLba != 0) {
            loadShngExtentTable(pinnedLba + 1, imageBytes);
          }
"""


def refuse_bad_extent_tables(ufs_source):
    path = ufs_source / 'RootLayout.h'
    text = path.read_text(encoding='utf-8')
    if LOADER in text:
        return
    start = text.index('static bool loadShngExtentTable(')
    end = text.index('\n}\n', start) + 3
    text = text[:start] + LOADER + text[end:]
    for old, new in ((ASKED, ASKED_27), (AFTER_MANIFEST, '')):
        if text.count(old) != 1:
            raise SystemExit(f'{path}: expected once, found {text.count(old)} times:\n{old}')
        text = text.replace(old, new)
    path.write_text(text, encoding='utf-8', newline='\n')
    print(f'xnu27: a bad extent table is refused in {path}', flush=True)
