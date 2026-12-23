#!/usr/bin/env python3
"""Run iokit/Kernel/MiniIOSurface.cpp on a PC: attachment requests, traps and request sizes of 18.7.10 and 27.3.1.

  test_surface_abi.py [--source <iokit/Kernel>] [--cxx c++] [--control <directory with an older MiniIOSurface.cpp/.h>]

The whole driver is compiled against a small imitation of IOKit (below) and driven through externalMethod() and the
trap table, once as an 18.7 and once as a 27 user space, by one client and then by several at a time in threads. The
serializer is a toy: OSUnserializeXML itself is not tested.
With --control, a random run of 18.7 requests must also give the same replies and the same shared page as that older
source, request by request.
"""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent

KIT = r"""
#pragma once
#include <atomic>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <strings.h>
#include <thread>
#include <vector>
#undef PAGE_SIZE
#undef PAGE_MASK
#define PAGE_SIZE 4096ul
#define PAGE_MASK 4095ul
#define NSEC_PER_USEC 1000ull
#define APPLE_KEXT_OVERRIDE override
#define TUNABLE(type, name, arg, value) type name = value
typedef int IOReturn; typedef uint32_t UInt32; typedef int32_t SInt32; typedef int64_t SInt64;
typedef uint32_t IOOptionBits; typedef uint64_t IOByteCount; typedef uint64_t AbsoluteTime; typedef uint32_t IODirection;
typedef uint64_t user_addr_t; typedef uint64_t mach_vm_address_t; typedef uint64_t IOVirtualAddress;
typedef unsigned long vm_size_t; typedef unsigned mach_port_name_t; typedef struct FakeTask *task_t;
typedef void *thread_call_param_t; typedef void (*thread_call_func)(void *, void *); typedef thread_call_func thread_call_t;
#define __unused __attribute__((unused))
static task_t kernel_task = (task_t) 1, clientTask1 = (task_t) 2;
#define TASK_NULL ((task_t) 0)
static inline task_t current_task () { return clientTask1; }
static std::atomic<long> taskRefs {0};           // held by the driver
static inline void task_reference (task_t) { ++taskRefs; }
static inline void task_deallocate (task_t) { --taskRefs; }
enum : int { kIOReturnSuccess = 0, kIOReturnNoMemory = (int) 0xe00002bd, kIOReturnNoResources = (int) 0xe00002be,
  kIOReturnNotPermitted = (int) 0xe00002e2, kIOReturnBadArgument = (int) 0xe00002c2, kIOReturnUnsupported = (int) 0xe00002c7,
  kIOReturnVMError = (int) 0xe00002c8, kIOReturnBusy = (int) 0xe00002d5, kIOReturnNotReady = (int) 0xe00002d8,
  kIOReturnNoSpace = (int) 0xe00002db, kIOReturnNotFound = (int) 0xe00002f0 };
enum { kIODirectionNone, kIODirectionIn, kIODirectionOut, kIODirectionInOut, kIOMapAnywhere = 1, kIOMapReadOnly = 0x1000,
  kIOMemoryKernelUserShared = 0x100, kIOMemoryPageable = 0x200, kMillisecondScale = 1000000, THREAD_ABORTSAFE = 2, THREAD_AWAKENED = 0 };
#define kIOUserClientClassKey "IOUserClientClass"
static std::atomic<unsigned> logged {0};
static bool verbose;
static void IOLog (const char *f, ...) { ++logged; if (verbose) { va_list l; va_start (l, f); vprintf (f, l); va_end (l); } }

static std::atomic<long> outstanding {0};                        // buffers of IOMallocData not freed
static void *IOMallocData (vm_size_t n) { ++outstanding; return malloc (n); }
static void IOFreeData (void *p, vm_size_t) { --outstanding; free (p); }
#define IONew(t, n) ((t *) calloc (n, sizeof (t)))
#define IODelete(p, t, n) ::free (p)

struct OSObject {
  std::atomic<int> refs {1};
  virtual ~OSObject () {}
  virtual bool init () { return true; }
  virtual void free () { delete this; }
  virtual bool serialize (struct OSSerialize *) const { return false; }
  void retain () { ++refs; }
  void release () { if (--refs == 0) free (); }
  int getRetainCount () const { return refs; }
};
#define OSDeclareDefaultStructors(c)
#define OSDefineMetaClassAndStructors(c, b) struct c##Meta {}
#define OSTypeAlloc(t) (new t ())
#define OSDynamicCast(t, x) (dynamic_cast<t *> (x))
#define OSSafeReleaseNULL(x) do { if (x) (x)->release (); (x) = NULL; } while (0)
struct OSSerialize : OSObject {
  std::string s;
  static OSSerialize *binaryWithCapacity (unsigned) { return new OSSerialize; }
  uint32_t getLength () const { return (uint32_t) s.size () + 1; }
  char *text () { return (char *) s.c_str (); }
};
struct OSString : OSObject {
  std::string s;
  const char *getCStringNoCopy () const { return s.c_str (); }
  bool serialize (OSSerialize *o) const override { o->s += "S " + s + " "; return true; }
};
struct OSSymbol : OSString {};
struct OSNumber : OSObject {
  uint64_t v = 0;
  static OSNumber *withNumber (uint64_t v, unsigned) { auto *n = new OSNumber; n->v = v; return n; }
  uint32_t unsigned32BitValue () const { return (uint32_t) v; }
  uint64_t unsigned64BitValue () const { return v; }
  bool serialize (OSSerialize *o) const override { o->s += "N " + std::to_string (v) + " "; return true; }
};
static OSObject *kOSBooleanTrue = new OSObject, *kOSBooleanFalse = new OSObject;
struct OSCollection : OSObject {};
struct OSArray : OSCollection {
  std::vector<OSObject *> a;
  void free () override { for (auto *o : a) o->release (); OSObject::free (); }
  unsigned getCount () const { return (unsigned) a.size (); }
  OSObject *getObject (unsigned i) const { return i < a.size () ? a[i] : NULL; }
};
struct OSDictionary : OSCollection {
  std::map<std::string, OSObject *> d;
  static OSDictionary *withCapacity (unsigned) { return new OSDictionary; }
  static OSDictionary *withDictionary (OSDictionary *from) { auto *n = new OSDictionary; n->merge (from); return n; }
  void free () override { flushCollection (); OSObject::free (); }
  void flushCollection () { for (auto &e : d) e.second->release (); d.clear (); }
  unsigned getCount () const { return (unsigned) d.size (); }
  OSObject *getObject (const char *k) const { auto i = d.find (k); return i == d.end () ? NULL : i->second; }
  OSObject *getObject (const OSString *k) const { return getObject (k->s.c_str ()); }
  bool setObject (const char *k, OSObject *o) { o->retain (); removeObject (k); d[k] = o; return true; }
  bool setObject (const OSString *k, OSObject *o) { return setObject (k->s.c_str (), o); }
  void removeObject (const char *k) { auto i = d.find (k); if (i != d.end ()) { i->second->release (); d.erase (i); } }
  void removeObject (const OSString *k) { removeObject (k->s.c_str ()); }
  bool merge (const OSDictionary *o) { for (auto &e : o->d) setObject (e.first.c_str (), e.second); return true; }
  bool serialize (OSSerialize *o) const override {
    o->s += "D " + std::to_string (d.size ()) + " ";
    for (auto &e : d) { o->s += e.first + " "; if (!e.second->serialize (o)) return false; }
    return true;
  }
};
struct OSCollectionIterator : OSObject {
  static OSCollectionIterator *withCollection (OSCollection *) { return NULL; }
  OSObject *getNextObject () { return NULL; }
};
// "D 2 key value key value", "A 1 value", "N 7", "S word": NUL-terminated like the XML the kernel takes.
static std::string word (const char *&p) { while (*p == ' ') ++p; std::string w; while (*p && *p != ' ') w += *p++; return w; }
static OSObject *parse (const char *&p) {
  std::string t = word (p);
  if (t == "N") return OSNumber::withNumber (strtoull (word (p).c_str (), NULL, 0), 64);
  if (t == "S") { auto *s = new OSString; s->s = word (p); return s; }
  if (t != "A" && t != "D") return NULL;
  unsigned n = (unsigned) atoi (word (p).c_str ());
  if (t == "A") { auto *a = new OSArray; while (n--) { auto *o = parse (p); if (!o) { a->release (); return NULL; } a->a.push_back (o); } return a; }
  auto *d = new OSDictionary;
  while (n--) { std::string k = word (p); auto *o = parse (p); if (!o) { d->release (); return NULL; } d->setObject (k.c_str (), o); o->release (); }
  return d;
}
static OSObject *OSUnserializeXML (const char *b, size_t n, OSString **) {
  if (!b || n < 4 || ((uintptr_t) b & 3) || b[n - 1]) return NULL;
  return parse (b);
}

struct IOMemoryMap : OSObject {
  uint8_t *at = NULL; uint64_t n = 0;
  uint64_t getAddress () const { return (uint64_t) (uintptr_t) at; }
  uint64_t getVirtualAddress () const { return getAddress (); }
  uint64_t getLength () const { return n; }
};
struct IOMemoryDescriptor : OSObject {
  uint8_t *at = NULL; uint64_t n = 0; IODirection dir = kIODirectionInOut;
  int wired = 0, reads = 0; bool refuse = false, cut = false;
  static IOMemoryDescriptor *withAddressRange (uint64_t a, uint64_t n, IOOptionBits d, task_t) {
    auto *m = new IOMemoryDescriptor; m->at = (uint8_t *) (uintptr_t) a; m->n = n; m->dir = d; return m;
  }
  uint64_t getLength () const { return n; }
  IODirection getDirection () const { return dir; }
  IOReturn prepare () { if (refuse) return kIOReturnVMError; ++wired; return kIOReturnSuccess; }
  IOReturn complete () { --wired; return kIOReturnSuccess; }
  IOByteCount readBytes (IOByteCount o, void *to, IOByteCount len) {
    if (!wired || o + len > n) return 0;
    ++reads; if (cut) len /= 2; memcpy (to, at + o, len); return len;
  }
  IOByteCount writeBytes (IOByteCount o, const void *from, IOByteCount len) { if (!wired || o + len > n) return 0; memcpy (at + o, from, len); return len; }
  IOMemoryMap *createMappingInTask (task_t, uint64_t, IOOptionBits) { auto *m = new IOMemoryMap; m->at = at; m->n = n; return m; }
  IOMemoryMap *map (IOOptionBits = 0) { return createMappingInTask (kernel_task, 0, 0); }
};
struct IOBufferMemoryDescriptor : IOMemoryDescriptor {
  static IOBufferMemoryDescriptor *inTaskWithOptions (task_t, IOOptionBits, vm_size_t n, vm_size_t) {
    auto *m = new IOBufferMemoryDescriptor; m->at = (uint8_t *) aligned_alloc (4096, (n + 4095) & ~4095ul); m->n = n; return m;
  }
  void free () override { ::free (at); OSObject::free (); }
  void *getBytesNoCopy () { return at; }
  vm_size_t getCapacity () const { return n; }
};
struct IOService : OSObject {
  virtual bool start (IOService *) { return true; }
  void stop (IOService *) {}
  bool attach (IOService *) { return true; }
  void detach (IOService *) {}
  bool setProperty (const char *, const char *) { return true; }
  void setName (const char *) {}
  void registerService () {}
  bool terminate () { return true; }
  bool isInactive () const { return false; }
  static IOService *getPlatform () { return NULL; }
};
typedef IOReturn (IOService::*IOTrap)(void *, void *, void *, void *, void *, void *);
struct IOExternalTrap { IOService *object; IOTrap func; };
struct IOExternalMethodDispatch;
struct IOExternalMethodArguments {
  const uint64_t *scalarInput; uint32_t scalarInputCount; const void *structureInput; uint32_t structureInputSize;
  IOMemoryDescriptor *structureInputDescriptor; uint64_t *scalarOutput; uint32_t scalarOutputCount;
  void *structureOutput; uint32_t structureOutputSize; IOMemoryDescriptor *structureOutputDescriptor; uint32_t structureOutputDescriptorSize;
};
struct IOUserClient : IOService {
  virtual bool initWithTask (task_t, void *, UInt32, OSDictionary *) { return true; }
  virtual IOReturn clientClose () { return kIOReturnSuccess; }
  virtual IOReturn externalMethod (uint32_t, IOExternalMethodArguments *, IOExternalMethodDispatch *, OSObject *, void *) { return kIOReturnUnsupported; }
  virtual IOExternalTrap *getTargetAndTrapForIndex (IOService **, UInt32) { return NULL; }
  static IOReturn copyObjectForPortNameInTask (task_t, mach_port_name_t, OSObject **) { return kIOReturnBadArgument; }
  static IOReturn copyPortNameForObjectInTask (task_t, OSObject *, mach_port_name_t *) { return kIOReturnUnsupported; }
};

struct IOLock { std::mutex m; std::atomic<std::thread::id> owner {std::thread::id ()}; };
static IOLock *IOLockAlloc () { return new IOLock (); }
static void IOLockFree (IOLock *l) { delete l; }
static void IOLockLock (IOLock *l) {
  if (l->owner == std::this_thread::get_id ()) { puts ("lock taken twice"); fflush (stdout); _Exit (1); }
  l->m.lock (); l->owner = std::this_thread::get_id ();
}
static void IOLockUnlock (IOLock *l) {
  if (l->owner != std::this_thread::get_id ()) { puts ("lock not held"); fflush (stdout); _Exit (1); }
  l->owner = std::thread::id (); l->m.unlock ();
}
static void IOLockWakeup (IOLock *, void *, bool) {}
static int IOLockSleepDeadline (IOLock *, void *, AbsoluteTime, int) { return 1; }
static thread_call_t thread_call_allocate (thread_call_func f, void *) { return f; }
static void thread_call_free (thread_call_t) {}
static void thread_call_enter_delayed (thread_call_t, AbsoluteTime) {}
static uint64_t mach_absolute_time () { return 0; }
static void absolutetime_to_nanoseconds (uint64_t t, uint64_t *n) { *n = t; }
static void clock_interval_to_deadline (uint32_t, uint32_t, AbsoluteTime *d) { *d = 0; }
static bool PE_parse_boot_arg_str (const char *, char *, size_t) { return false; }
static bool PE_parse_boot_argn (const char *, void *, size_t) { return false; }
static void proc_selfname (char *b, size_t n) { snprintf (b, n, "test"); }
static int proc_selfpid () { return 1; }
static const user_addr_t noMemory = 0xbad0;     // an address nothing can be written to
static int copyout (const void *from, user_addr_t to, size_t n) { if (to == noMemory) return 14; memcpy ((void *) (uintptr_t) to, from, n); return 0; }
#define OSIncrementAtomic(p) __atomic_fetch_add (p, 1, __ATOMIC_RELAXED)
#define OSAddAtomic64(v, p) __atomic_fetch_add (p, v, __ATOMIC_RELAXED)
#define OSBitAndAtomic(v, p) __atomic_fetch_and (p, v, __ATOMIC_RELAXED)
"""

HARNESS = r"""
#include "MiniIOSurface.cpp"
#include <random>
static bool is27;
extern "C" bool pong_user_is_27 (void) { return is27; }
void MiniIOMobileFramebufferStart (IOService *) {}
void MiniAppleKeyStoreStart (void) {}

static unsigned checks, failures;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; printf ("line %d (%s): %s\n", __LINE__, is27 ? "27" : "18.7", #x); } } while (0)

struct Request {                        // one IOConnectCallMethod
  std::vector<uint64_t> scalars; std::string in; IOMemoryDescriptor *ool = NULL; size_t shift = 0;
  uint64_t out[4] = {}; uint8_t reply[0xc68] = {}; uint32_t replySize = sizeof (reply), outs = 1;
  IOReturn call (IOUserClient *c, uint32_t selector) {
    // the client's bytes at any alignment, with nothing readable after them (ASan)
    uint8_t *copy = (uint8_t *) malloc (in.size () + shift + 1);
    uint8_t *at = copy + shift;
    if (in.size ()) memcpy (at, in.data (), in.size ());
    copy = (uint8_t *) realloc (copy, in.size () + shift + !(in.size () + shift)); at = copy + shift;
    IOExternalMethodArguments a = {};
    a.scalarInput = scalars.data (); a.scalarInputCount = (uint32_t) scalars.size ();
    if (ool) a.structureInputDescriptor = ool; else { a.structureInput = at; a.structureInputSize = (uint32_t) in.size (); }
    a.scalarOutput = out; a.scalarOutputCount = outs; a.structureOutput = reply; a.structureOutputSize = replySize;
    IOReturn r = c->externalMethod (selector, &a, NULL, NULL, NULL);
    replySize = a.structureOutputSize; free (copy);
    return r;
  }
};
static IOReturn trap (IOUserClient *c, unsigned index, uint64_t a, uint64_t b, uint64_t d = 0) {
  IOService *target = NULL; IOExternalTrap *t = c->getTargetAndTrapForIndex (&target, index);
  if (!t) return kIOReturnSuccess;      // as iokit_user_client_trap() does
  return (target->*t->func) ((void *) (uintptr_t) a, (void *) (uintptr_t) b, (void *) (uintptr_t) d, NULL, NULL, NULL);
}
static std::string bulk (size_t total, uint64_t size, uint64_t mask, uint32_t sid, uint8_t fill = 0) {
  std::string s (total, '\0');
  for (size_t i = 0; i < total; ++i) s[i] = fill ? (char) fill : (char) (i % 251 + 1);
  if (total >= 0x18) { memcpy (&s[total - 0x18], &size, 8); memcpy (&s[total - 0x10], &mask, 8); memcpy (&s[total - 8], &sid, 4); }
  return s;
}
static std::string value (uint32_t sid, std::string text, bool nul = true) {
  std::string s (12, '\0'); memcpy (&s[0], &sid, 4); s += text; if (nul) s += '\0'; return s;
}
static IOUserClient *client () {
  auto *c = new IOSurfaceRootUserClient (); IOService none;
  CHECK (c->initWithTask (clientTask1, NULL, 0, NULL) && c->start (&none));
  return c;
}
static uint8_t *surface (IOUserClient *c, uint32_t *sid) {
  Request q; q.scalars = {0}; q.in = "D 3 IOSurfaceWidth N 64 IOSurfaceHeight N 32 IOSurfacePixelFormat N 1111970369"; q.in += '\0';
  CHECK (q.call (c, 0) == kIOReturnSuccess); CHECK (q.replySize == 0x88 + 0x98);
  uint64_t shared, aux, width; memcpy (&shared, q.reply + 8, 8); memcpy (&aux, q.reply + 16, 8);
  memcpy (sid, q.reply + 0x18, 4); memcpy (&width, q.reply + 0x28, 8);
  CHECK (aux == shared + 0x400); CHECK (width == 64); CHECK (*sid != 0);
  return (uint8_t *) (uintptr_t) shared;
}

// What the framework compares, per mask bit: [from, to) in the structure. Written down from the two frameworks' own
// comparison functions, not taken from the driver. The 27 list is the 18.7 one and four more.
static const uint8_t fields[22][2] = {
  {0x00,0x20},{0x20,0x30},{0x30,0x38},{0x38,0x39},{0x39,0x3a},{0x3a,0x3b},{0x3b,0x3c},{0x3c,0x3d},{0x3d,0x3e},{0x3e,0x3f},{0x3f,0x40},
  {0x40,0x58},{0x58,0x5c},{0x5c,0x64},{0x64,0x65},{0x68,0x70},{0x70,0x74},{0x65,0x66},{0x66,0x67},{0x74,0x80},{0x80,0x82},{0x82,0x84}};

static void fixed (bool on27) {
  is27 = on27;
  const size_t request = on27 ? 0xa0 : 0x90, at = on27 ? 0x34 : 0x30, bytes = on27 ? 0x84 : 0x74; const unsigned count = on27 ? 22 : 18;
  IOUserClient *c = client (); uint32_t sid; uint8_t *page = surface (c, &sid); std::vector<uint8_t> clean (page, page + 4096), want;
  CHECK (page[0x30] == 0);
  auto set = [&] (std::string s, size_t shift = 0) { Request q; q.in = s; q.shift = shift; return q.call (c, 27); };
  auto same = [&] () { return !memcmp (page, want.data (), 4096); };
  auto reset = [&] () { memcpy (page, clean.data (), 4096); want = clean; };

  for (unsigned i = 0; i < count; ++i) for (size_t shift : {0, 1, 4, 7}) {
    reset ();
    std::string s = bulk (request, bytes, 1ull << i, sid);
    for (unsigned b = fields[i][0]; b < fields[i][1]; ++b) want[at + b] = (uint8_t) s[b];
    CHECK (set (s, shift) == kIOReturnSuccess); CHECK (same ());
    // the same bit takes only that field away again
    s = bulk (request, bytes, (1ull << count) - 1, sid, 0xee); CHECK (set (s) == kIOReturnSuccess);
    want.assign (page, page + 4096); for (unsigned b = fields[i][0]; b < fields[i][1]; ++b) want[at + b] = 0;
    CHECK (trap (c, 9, sid, 1ull << i) == kIOReturnSuccess); CHECK (same ());
    // a structure that ends inside the field is refused
    reset (); CHECK (set (bulk (request, fields[i][1] - 1, 1ull << i, sid)) == kIOReturnBadArgument); CHECK (same ());
  }
  // everything at once stays inside the structure
  reset (); CHECK (set (bulk (request, bytes, (1ull << count) - 1, sid, 0xee)) == kIOReturnSuccess);
  for (size_t b = 0; b < 4096; ++b) if (b < at || b >= at + bytes) CHECK (page[b] == clean[b]);
  // the selector for the YCbCr matrix writes the same byte
  reset (); { Request q; q.scalars = {sid, 9}; want[at + 0x3a] = 9; CHECK (q.call (c, 5) == kIOReturnSuccess); CHECK (same ()); }
  // refused: every other length, the other version's request among them; more structure or more bits than there are; no such surface
  reset (); unsigned said = logged;
  for (size_t n = 0; n < 0x120; ++n) if (n != request) CHECK (set (bulk (n, bytes, 1, sid)) == kIOReturnBadArgument);
  CHECK (logged == said + !on27);       // said once for the whole run, by the 18.7 pass that comes first
  CHECK (set (bulk (request, bytes + 1, 1, sid)) == kIOReturnBadArgument);
  CHECK (set (bulk (request, ~0ull, 1, sid)) == kIOReturnBadArgument);
  CHECK (set (bulk (request, (1ull << 32) + bytes, 1, sid)) == kIOReturnBadArgument);
  CHECK (set (bulk (request, 0, 0, sid)) == kIOReturnSuccess);          // nothing asked for, nothing changed
  CHECK (set (bulk (request, 0, 1, sid)) == kIOReturnBadArgument);
  CHECK (set (bulk (request, bytes, 0xffffffffull << 32 | 1, sid)) == kIOReturnBadArgument);
  CHECK (trap (c, 9, sid, ~0ull) == kIOReturnBadArgument);
  for (unsigned i = count; i < 64; ++i) { CHECK (set (bulk (request, bytes, 1ull << i, sid)) == kIOReturnBadArgument);
    CHECK (trap (c, 9, sid, 1ull << i) == kIOReturnBadArgument); }
  CHECK (set (bulk (request, bytes, 1, sid + 1)) == kIOReturnNotFound); CHECK (trap (c, 9, sid + 1, 1) == kIOReturnNotFound); CHECK (same ());

  // traps: 0 to 9 but the two of shared events (6, 7) for both, 10 to 12 only for 27 and always an error
  for (unsigned i = 0; i < 20; ++i) { bool found; IOService *t; found = c->getTargetAndTrapForIndex (&t, i) != NULL;
    CHECK (found == ((i < 10 && i != 6 && i != 7) || (on27 && i >= 10 && i < 13))); }
  if (on27) for (unsigned i = 10; i < 13; ++i) CHECK (trap (c, i, sid, 0) == kIOReturnUnsupported);
  // the transaction list, which nothing can be put on: empty for a surface the client has; unknown to 18.7. The buffer is not touched.
  auto list = [&] (uint32_t s, std::vector<uint64_t> more, uint32_t outs, bool empty, IOReturn want) {
    Request q; q.scalars = {s}; q.scalars.insert (q.scalars.end (), more.begin (), more.end ()); q.outs = outs;
    for (auto &o : q.out) o = ~0ull;
    CHECK (q.call (c, 58) == want); for (unsigned i = 0; i < 4; ++i) CHECK (q.out[i] == (empty && i < 3 ? 0 : ~0ull)); };
  const IOReturn bad = on27 ? kIOReturnBadArgument : kIOReturnUnsupported;
  for (uint64_t filter : {0, 1, 2, 3}) for (uint64_t prune : {0, 1}) list (sid, {1, 30, filter, prune}, 3, on27, on27 ? kIOReturnSuccess : bad);
  list (sid + 1, {1, 30, 0, 1}, 3, false, bad); list (0, {1, 30, 0, 1}, 3, false, bad);
  list (sid, {1, 30, 0}, 3, false, bad); list (sid, {1, 30, 0, 1, 0}, 3, false, bad); list (sid, {1, 30, 0, 1}, 2, false, bad); list (sid, {1, 30, 0, 1}, 4, false, bad);
  { Request q; q.scalars = {sid}; CHECK (q.call (c, 59) == kIOReturnUnsupported); }
  { Request q; q.scalars = {sid, 1, 1, 0}; CHECK (q.call (c, 57) == kIOReturnUnsupported); }    // 27: append, as trap 11

  // trap 8 takes away the structure and the values, nothing beside them
  CHECK (set (bulk (request, bytes, (1ull << count) - 1, sid, 0xee)) == kIOReturnSuccess);
  page[at - 1] = page[at + bytes] = 7;
  uint32_t seed = 0; CHECK (trap (c, 8, sid, (uint64_t) (uintptr_t) &seed) == kIOReturnSuccess); CHECK (seed != 0);
  want = clean; want[at - 1] = want[at + bytes] = 7; memcpy (&want[0x20], &seed, 4); memcpy (&want[0x28], page + 0x28, 4); CHECK (same ());
  page[at - 1] = page[at + bytes] = 0;

  // a seed that cannot be handed back is an error, for locking as well
  for (unsigned i : {2u, 3u}) CHECK (trap (c, i, sid, 0, noMemory) == kIOReturnVMError);
  CHECK (trap (c, 8, sid, noMemory) == kIOReturnVMError);

  // requests out of line: read once from wired memory at any alignment, given back whatever happens
  for (size_t shift : {0, 1, 3}) {
    std::string s = value (sid, "A 2 S blue S colour"), k = value (sid, "colour"); std::string held = std::string (shift, 'x') + s;
    auto *m = IOMemoryDescriptor::withAddressRange ((uint64_t) (uintptr_t) held.data () + shift, s.size (), kIODirectionOut, clientTask1);
    Request q; q.ool = m; CHECK (q.call (c, 9) == kIOReturnSuccess); CHECK (m->reads == 1 && m->wired == 0); CHECK (outstanding == 0);
    Request g; g.in = k; CHECK (g.call (c, 10) == kIOReturnSuccess); CHECK (!strcmp ((char *) g.reply + 12, "S blue "));
    m->refuse = true; Request r; r.ool = m; CHECK (r.call (c, 9) == kIOReturnVMError); m->refuse = false;
    m->cut = true; Request r2; r2.ool = m; CHECK (r2.call (c, 9) == kIOReturnVMError); m->cut = false; CHECK (m->wired == 0);
    m->n = 0; Request r3; r3.ool = m; CHECK (r3.call (c, 9) == kIOReturnBadArgument);
    for (uint64_t n : {(32ull << 20) + 1, (1ull << 32) + s.size (), ~0ull}) {
      m->n = n; Request r4; r4.ool = m; CHECK (r4.call (c, 9) == kIOReturnBadArgument); CHECK (m->wired == 0);
    }
    Request r5; r5.scalars = {0}; m->n = s.size (); r5.ool = m; CHECK (r5.call (c, 0) == kIOReturnBadArgument); m->release ();
    CHECK (outstanding == 0);
  }
  // a key without its NUL, and requests shorter than their header
  for (uint32_t selector : {9u, 10u, 11u, 54u, 27u, 6u}) for (size_t n = 0; n < 13; ++n) { Request q; q.in = std::string (n, 'a'); CHECK (q.call (c, selector) == kIOReturnBadArgument); }
  { Request q; q.in = value (sid, "colour", false); CHECK (q.call (c, 11) == kIOReturnBadArgument); Request p; p.in = q.in; CHECK (p.call (c, 10) == kIOReturnBadArgument); }
  // a reply that has no room
  for (uint32_t room : {0u, 0x87u, 0x11fu}) { Request q; q.scalars = {sid}; q.replySize = room; CHECK (q.call (c, 4) == kIOReturnBadArgument); }
  { // an attachment request out of line is not one the framework sends; it is held to the same size
    std::string s = bulk (request, bytes, 0x20, sid, 0x5a); auto *m = IOMemoryDescriptor::withAddressRange ((uint64_t) (uintptr_t) s.data (), s.size (), kIODirectionOut, clientTask1);
    Request q; q.ool = m; CHECK (q.call (c, 27) == kIOReturnSuccess); CHECK (page[at + 0x3a] == 0x5a);
    m->n = request - 1; Request p; p.ool = m; CHECK (p.call (c, 27) == kIOReturnBadArgument); m->release (); CHECK (outstanding == 0); }
  // the connection keeps its maker's task until it goes, closed or not: another process may still call on it
  CHECK (taskRefs == 1);
  CHECK (c->clientClose () == kIOReturnSuccess); CHECK (taskRefs == 1);
  CHECK (set (bulk (request, bytes, 1, sid)) == kIOReturnNotFound); CHECK (trap (c, 9, sid, 1) == kIOReturnNotFound);
  surface (c, &sid); c->release ();     // made after the close, given back by free()
  CHECK (gSurfaceCount == 0); CHECK (taskRefs == 0);
}

// Several processes with the same surface: whatever they do at once, a look under the driver's lock finds one
// process's whole structure (or none of it), and nothing but the structure and the counters of the page has changed.
static void together (bool on27) {
  is27 = on27;
  const size_t request = on27 ? 0xa0 : 0x90, at = on27 ? 0x34 : 0x30, bytes = on27 ? 0x84 : 0x74; const unsigned count = on27 ? 22 : 18;
  IOUserClient *c = client (); uint32_t sid; uint8_t *page = surface (c, &sid); std::vector<uint8_t> clean (page, page + 4096);
  std::atomic<unsigned> torn {0}, wrong {0}, looks {0}; std::atomic<bool> done {false};
  std::vector<std::thread> threads;
  for (unsigned n = 1; n <= 4; ++n) threads.emplace_back ([&, n] () {
    std::mt19937 r (n); IOUserClient *mine = new IOSurfaceRootUserClient (); IOService none;
    if (!mine->initWithTask (clientTask1, NULL, 0, NULL) || !mine->start (&none)) { ++wrong; return; }
    bool have = false;
    for (unsigned i = 0; i < 20000; ++i) {
      if (!have) { Request q; q.scalars = {sid}; if (q.call (mine, 4) != kIOReturnSuccess) ++wrong; have = true; }
      Request q; uint32_t seed = 0; IOReturn ret = 0, expect = 0;
      switch (r () % 7) {
      case 0: case 1: case 2: q.in = bulk (request, bytes, (1ull << count) - 1, sid, (uint8_t) (n * 16 + r () % 16)); ret = q.call (mine, 27); break;
      case 3: ret = trap (mine, 9, sid, (1ull << count) - 1); break;
      case 4: ret = trap (mine, 8, sid, (uint64_t) (uintptr_t) &seed); break;
      case 5: q.in = bulk (on27 ? 0x90 : 0xa0, bytes, 1, sid, 0xff); ret = q.call (mine, 27); expect = kIOReturnBadArgument; break;
      case 6: if (r () % 2) ret = trap (mine, 4, sid, 0); if (trap (mine, 5, sid, 0) != kIOReturnSuccess) ++wrong; have = false; break;
      }
      if (ret != expect) ++wrong;
    }
    mine->clientClose (); mine->release ();
  });
  std::thread look ([&] () {
    while (!done) {
      IOLockLock (gSurfaceLock);
      for (unsigned i = 0; i < count; ++i) for (unsigned b = fields[i][0]; b < fields[i][1]; ++b) if (page[at + b] != page[at]) { ++torn; break; }
      IOLockUnlock (gSurfaceLock); ++looks; std::this_thread::yield ();
    }
  });
  for (auto &t : threads) t.join ();
  done = true; look.join ();
  CHECK (looks > 0); CHECK (torn == 0); CHECK (wrong == 0); CHECK (taskRefs == 1); CHECK (outstanding == 0);
  // 0x20 to 0x2b: the seed and size of the values, which trap 8 counts up
  for (size_t b = 0; b < 4096; ++b) if ((b < at || b >= at + bytes) && (b < 0x20 || b >= 0x2c)) CHECK (page[b] == clean[b]);
  c->clientClose (); c->release (); CHECK (gSurfaceCount == 0); CHECK (taskRefs == 0);
}

// 18.7 requests, most of them good ones with one thing wrong now and then: the line per request is what is compared.
static void transcript () {
  std::mt19937 r (187); IOUserClient *c = client (); uint32_t sid[2]; uint8_t *page[2];
  for (int i = 0; i < 2; ++i) page[i] = surface (c, &sid[i]);
  static const size_t lengths[] = {0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x88, 0x8f, 0x91, 0xa0, 0x18};
  for (unsigned n = 0; n < 40000; ++n) {
    unsigned op = r () % 8; uint32_t s = r () % 9 ? sid[r () % 2] : r () % 5; Request q; IOReturn ret = 0; bool found = true; IOMemoryDescriptor *m = NULL;
    uint64_t mask = r () % 6 ? r () & 0x3ffff : (uint64_t) r () << (r () % 33); q.shift = r () % 2 * 4;
    if (op < 3) { q.in = bulk (lengths[r () % 11], r () % 4 ? 0x74 : r () % 0x90, mask, s, (uint8_t) r ()); ret = q.call (c, 27); }
    else if (op == 3) { uint32_t seed = 0; bool all = r () % 4 == 0; ret = trap (c, all ? 8 : 9, s, all ? (uint64_t) (uintptr_t) &seed : mask); q.reply[0] = (uint8_t) seed; }
    else if (op == 4) { q.scalars = {s, r () % 300}; ret = q.call (c, 5); }
    else if (op == 5) { IOService *t; unsigned i = r () % 20; found = c->getTargetAndTrapForIndex (&t, i) != NULL; ret = (IOReturn) i;
      if (i >= 17) { q.scalars = {s, 0, 30, 0, 1}; q.outs = 3; ret = q.call (c, 40 + i); } }     // 57 to 59
    else {
      std::string k = "k" + std::to_string (r () % 5);
      q.in = op == 6 ? value (s, r () % 3 ? "A 2 N " + std::to_string (r ()) + " S " + k : "A 1 D 1 " + k + " N 5", r () % 9) : value (s, r () % 9 ? k : "", r () % 9);
      if (r () % 2) { m = IOMemoryDescriptor::withAddressRange ((uint64_t) (uintptr_t) q.in.data (), q.in.size (), kIODirectionOut, clientTask1); q.ool = m; }
      ret = q.call (c, op == 6 ? 9 : r () % 2 ? 10 : 11);
    }
    uint64_t h = 14695981039346656037ull;
    for (int i = 0; i < 2; ++i) for (size_t b = 0; b < 4096; ++b) h = (h ^ page[i][b]) * 1099511628211ull;
    for (uint32_t b = 0; b < q.replySize; ++b) h = (h ^ q.reply[b]) * 1099511628211ull;
    printf ("%u %u %#x %d %016llx\n", n, op, (unsigned) ret, found, (unsigned long long) h);
    if (m) m->release ();
  }
  c->clientClose (); c->release ();
}

int main (int argc, char **argv) {
  if (gSurfaceLock == NULL) { IOService none; CHECK (MiniIOSurfaceStart (&none)); }
  if (argc > 1) { transcript (); return failures != 0; }
  fixed (false); fixed (true); together (false); together (true);
  printf ("%u checks, %u failed\n", checks, failures);
  return failures != 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--source', type=Path, default=HERE / 'files/iokit/Kernel')
    parser.add_argument('--control', type=Path)
    parser.add_argument('--cxx', default=shutil.which('clang++') or shutil.which('c++') or 'c++')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as scratch:
        scratch = Path(scratch)

        def build(name, source):
            place = scratch / name
            place.mkdir()
            text = {n: (source / n).read_text() for n in ('MiniIOSurface.cpp', 'MiniIOSurface.h')}
            text['kit.h'], text['test.cpp'] = KIT, HARNESS
            text['MiniDrivers.h'] = '#pragma once\nvoid MiniIOMobileFramebufferStart(IOService *);\nvoid MiniAppleKeyStoreStart(void);\n'
            for file, content in text.items():
                (place / file).write_text(content, newline='\n')
            # Every kernel header the driver names becomes the imitation.
            for line in (text['MiniIOSurface.cpp'] + text['MiniIOSurface.h']).splitlines():
                if line.startswith('#include <'):
                    header = place / 'inc' / line.split('<')[1].split('>')[0]
                    header.parent.mkdir(parents=True, exist_ok=True)
                    header.write_text('#include "kit.h"\n')
            command = [args.cxx, '-std=c++17', '-O1', '-g', '-w', '-pthread', '-DPONG=1', '-DDEVELOPMENT=1', '-DDEBUG=0', '-DSECURE_KERNEL=0',
                       '-fsanitize=address,undefined', '-fno-sanitize=alignment,vptr,function', '-fno-sanitize-recover=undefined',
                       '-I', str(place / 'inc'), '-I', str(place), str(place / 'test.cpp'), '-o', str(place / 'test')]
            subprocess.run(command, check=True)
            return place / 'test'

        new = build('new', args.source)
        result = subprocess.run([new], capture_output=True, text=True)
        print(result.stdout + result.stderr, end='')
        if result.returncode:
            sys.exit('test_surface_abi: failed')
        if args.control:
            old = build('old', args.control)
            runs = [subprocess.run([x, 'transcript'], capture_output=True, text=True) for x in (old, new)]
            for run in runs:
                if run.returncode:
                    sys.exit(run.stdout[-2000:] + run.stderr)
            lines = [run.stdout.splitlines() for run in runs]
            different = [pair for pair in zip(*lines) if pair[0] != pair[1]]
            print(f'18.7 requests against the control: {len(lines[0])}, different {len(different)}')
            if different or len(lines[0]) != len(lines[1]):
                sys.exit('\n'.join(map(str, different[:5])))


if __name__ == '__main__':
    main()
