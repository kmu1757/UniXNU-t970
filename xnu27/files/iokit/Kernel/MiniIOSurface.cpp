/*
 * MiniIOSurface: a stand-in for Apple's closed IOSurface.kext (see MiniIOSurface.h).
 *
 * A surface is a piece of wired kernel memory: one page of state that clients read directly,
 * followed by the pixels. Every client that knows a surface has the whole of it mapped once.
 * Surfaces travel between processes as Mach send rights (IOSurfaceSendRight) or by number.
 *
 * What is not here: child aliasing, backing-page purgeability, compression,
 * asynchronous notifications. Linear wrapped client memory is pinned and shared.
 * Calls that are not implemented are logged once and refused.
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG) && (DEVELOPMENT || DEBUG) && !SECURE_KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSSerialize.h>
#include <libkern/c++/OSUnserialize.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/thread_call.h>
#include <kern/task.h>
#include <sys/systm.h>
#include <sys/proc.h>

#include "MiniIOSurface.h"

static_assert(sizeof(struct minisurf_plane) == 0x80, "plane layout");
static_assert(sizeof(struct minisurf_result) == 0x68, "result layout");
static_assert(sizeof(struct minisurf_shared) == 0x30, "shared layout");
static_assert(offsetof(struct minisurf_shared, wiringAssertionCount) == 0x24, "22H374 wiring count");
static_assert(offsetof(struct minisurf_aux, detachModeCode) == 0x28, "22H374 detach state");

/* 22H374 IOSurfaceClient copies its reply at client+0x70. Geometry and
 * allocation fields are now uint64_t; the plane stride is 0x98, not 0x80.
 * Keep internal 512 MiB/dimension limits and translate only at the ABI edge.
 */
struct minisurf_result18 {
	uint64_t base, shared, aux;
	uint32_t sid, reserved1c;
	uint64_t allocSize, width, height, bytesPerRow, offset;
	uint32_t pixelFormat, reserved4c;
	uint64_t reserved50;
	uint32_t planeCount, reserved5c;
	uint16_t bytesPerElement;
	uint8_t elementWidth, elementHeight;
	uint32_t cacheMode, lockSeed;
	uint8_t subsampling, prohibitUseCount;
	uint16_t reserved6e;
	uint32_t parentID, sliceCount;
	uint64_t traceID, protectionOptions;
};
struct minisurf_plane18 {
	uint64_t width, height, reserved10, offset, bytesPerRow, size;
	uint16_t bytesPerElement;
	uint8_t elementWidth, elementHeight, componentCount, addressFormat, reserved36[2];
	uint8_t componentBitDepth[4], componentBitOffset[4], componentName[4], componentType[4], componentRange[4];
	uint8_t reserved4c[0x20], compression, reserved6d[0x1b];
	uint32_t extendedPixels[4];
};
static_assert(sizeof(minisurf_result18) == 0x88, "22H374 surface reply");
static_assert(offsetof(minisurf_result18, allocSize) == 0x20, "22H374 allocation size");
static_assert(offsetof(minisurf_result18, planeCount) == 0x58, "22H374 plane count");
static_assert(offsetof(minisurf_result18, protectionOptions) == 0x80, "22H374 protection options");
static_assert(sizeof(minisurf_plane18) == 0x98, "22H374 plane stride");
static_assert(offsetof(minisurf_plane18, offset) == 0x18, "22H374 plane offset");
static_assert(offsetof(minisurf_plane18, compression) == 0x6c, "22H374 compression flag");
static_assert(sizeof(minisurf_result18) + MINISURF_MAX_PLANES * sizeof(minisurf_plane18) == MINISURF_RESULT_MAX, "22H374 max reply");

/* IOConnectCallMethod selectors used by 22H374 IOSurfaceRootUserClient. */
enum {
	kSurfaceMethodCreate            = 0,
	kSurfaceMethodLookup            = 4,
	kSurfaceMethodSetYCbCrMatrix    = 5,
	kSurfaceMethodWrapClientImage   = 6,
	kSurfaceMethodWrapClientMemory  = 7,
	kSurfaceMethodSetValue          = 9,
	kSurfaceMethodCopyValue         = 10,
	kSurfaceMethodRemoveValue       = 11,
	kSurfaceMethodBindAccel         = 12,
	kSurfaceMethodInit              = 13,
	kSurfaceMethodLog               = 19,
	kSurfaceMethodSetPurgeable      = 20,
	kSurfaceMethodSetOwnership      = 21,
	kSurfaceMethodSetTiled          = 22,
	kSurfaceMethodSetTimestamp      = 24,
	kSurfaceMethodSetBulkAttachments = 27,
	kSurfaceMethodCommPageAddress   = 32,
	kSurfaceMethodSetIndexedTimestamp = 33,
	kSurfaceMethodLookupFromPort    = 34,
	kSurfaceMethodCreatePort        = 35,
	kSurfaceMethodDetachModeCode    = 43,
	kSurfaceMethodSetOwnershipIdentity = 44,
	kSurfaceMethodSetCoreVideoBridgedKeys = 54,
	kSurfaceMethodQueryTransactionList = 58,        /* 24C101 only; 22H374 has another request here, never sent */
};

/* IOConnectTrap indices */
enum {
	kSurfaceTrapIncrementUseCount   = 0,
	kSurfaceTrapDecrementUseCount   = 1,
	kSurfaceTrapLock                = 2,
	kSurfaceTrapUnlock              = 3,
	kSurfaceTrapDetach              = 4,    /* the client is about to release: forget it has the surface */
	kSurfaceTrapRelease             = 5,
	kSurfaceTrapRemoveCoreVideoBridgedValues = 8,
	kSurfaceTrapRemoveBulkAttachments = 9,
	/* 24C101 only: signal an event (selector 42 in 22H374), append to and prune a surface's transaction list */
	kSurfaceTrapSignalEvent         = 10,
	kSurfaceTrapAppendTransaction   = 11,
	kSurfaceTrapPruneTransactionList = 12,
	kSurfaceTrapCount                = 13,
	kSurfaceTrapCount18              = 10
};

/* Bulk-attachment dirty-mask bits, shared by set and remove: 22H374 has the first 18, 24C101 all 22. */
static const struct {
	uint8_t from, to;
} kSurfaceAttachmentFields[] = {
	{ 0x00, 0x20 }, { 0x20, 0x30 }, { 0x30, 0x38 }, { 0x38, 0x39 }, { 0x39, 0x3a }, { 0x3a, 0x3b },
	{ 0x3b, 0x3c }, { 0x3c, 0x3d }, { 0x3d, 0x3e }, { 0x3e, 0x3f }, { 0x3f, 0x40 }, { 0x40, 0x58 },
	{ 0x58, 0x5c }, { 0x5c, 0x64 }, { 0x64, 0x65 }, { 0x68, 0x70 }, { 0x70, 0x74 }, { 0x65, 0x66 },
	{ 0x66, 0x67 }, { 0x74, 0x80 }, { 0x80, 0x82 }, { 0x82, 0x84 },
};
#define MINISURF_ATTACHMENT_YCBCR 0x3a          /* the YCbCr matrix, which has a selector of its own as well */
#define MINISURF_VALUE_HEADER 12u
#define MINISURF_REQUEST_MAX    (32u << 20)     /* out-of-line request; one serialized object is below 16 MB */

static const struct minisurf_attachment_abi kSurfaceAttachments18 = { 0x90, 0x30, 0x74, 18 };
static const struct minisurf_attachment_abi kSurfaceAttachments27 = { 0xa0, 0x34, 0x84, 22 };
static_assert(sizeof(kSurfaceAttachmentFields) / sizeof(kSurfaceAttachmentFields[0]) == 22, "24C101 attachment fields");
static_assert(0x34 + 0x84 <= MINISURF_AUX_OFFSET, "the attachments end before the aux structure");

/* Whether this boot runs the 27 user space (launchd is arm64e) and not 18.7: bsd/kern/kern_exec.c. */
extern "C" bool pong_user_is_27(void);

const struct minisurf_attachment_abi *
minisurfAttachmentAbi(void)
{
	return pong_user_is_27() ? &kSurfaceAttachments27 : &kSurfaceAttachments18;
}

#define kSurfaceLockReadOnly    1u

#define MINISURF_TABLE_SIZE     16384
#define MINISURF_MAX_DIMENSION  16384
#define MINISURF_MAX_ALLOC      (512u << 20)
#define MINISURF_ROW_ALIGN      64

#define FOURCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))

static IOLock *         gSurfaceLock;
static MiniIOSurface *  gSurfaceTable[MINISURF_TABLE_SIZE];     /* index = surface number; [0] unused */
static uint32_t         gSurfaceNext = 1;
static uint32_t         gSurfaceCount;
static uint64_t         gSurfaceBytes;
static uint32_t         gSurfaceUnheld;         /* surfaces around client memory that could not be made (said a few times) */
/* what making surfaces and taking them away has cost since it was last asked (MiniIOSurfaceCost()) */
static uint64_t         gSurfaceMaking, gSurfaceFreeing;
static uint32_t         gSurfacesMade, gSurfacesFreed;
static uint64_t         gSurfaceLogged[2];                      /* selectors already complained about */
/* Boot-arg surftrace=N: log the first N surfaces created (default 24). */
static TUNABLE(uint32_t, gSurfaceTrace, "surftrace", 0);
static uint32_t         gSurfaceTraced;                         /* (a tunable is read-only after boot) */
/*
 * Boot-arg surftrace_of=NAME: only the surfaces made by programs whose name begins with NAME count for
 * surftrace (then up to N of theirs), and what becomes of them is said as well: the ports made for them
 * and who looks them up from a port (another program, which shows it: the window server for a layer).
 */
static char             gSurfaceTraceOf[32];
/* SM-T970: the trace and every failed call also go into a ring for USB `surflog` (the console is not readable there);
 * USB `surftrace NAME N` traces N more surfaces of NAME without a reboot. */
#define PONG_SURF_LINES 96u
static char             gPongSurfLog[PONG_SURF_LINES][168];
static volatile SInt32  gPongSurfLogN;
static uint32_t         gPongTraceExtra;
static uint32_t         gPongSurfCalls[64], gPongSurfFails[64];

static void
pongSurfKeep(const char * line)
{
	uint32_t i = (uint32_t) OSIncrementAtomic(&gPongSurfLogN) % PONG_SURF_LINES;
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	snprintf(gPongSurfLog[i], sizeof(gPongSurfLog[i]), "%llu.%03llu %s", ns / 1000000000ull, ns / 1000000ull % 1000ull,
	    strncmp(line, "MiniIOSurface: ", 15) == 0 ? line + 15 : line);
}

/* Pong's ordinary console already mirrors output to ramoops. */
static void
traceLine(const char * format, ...)
{
	char line[256];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	IOLog("%s", line);
	pongSurfKeep(line);
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

OSDefineMetaClassAndStructors(MiniIOSurface, OSObject);

/*
 * The memory of the big surfaces is kept when they go, a few pieces of it, and given to the
 * next surface of the same size. CoreAnimation makes a surface of the whole display for every
 * frame and frees one: 14 MB got, cleared, entered into the kernel's map and taken out of it
 * again, sixty times a second -- 2.8 ms to make and 2 ms to free each, a quarter of the time
 * there is for a frame, on the thread that draws it. A piece that is kept is cleared again
 * before it is given out: a new surface is all zeroes, whoever makes it. The clearing is done
 * by the display's driver between two frames (MiniIOSurfaceClearKept(): while it copies a
 * frame to the panel the memory is busy enough, and the copy took half as long again when
 * this ran beside it), or a moment later by a thread of this file's if no frames are going
 * out, or by whoever asks for the memory if that comes first.
 */
#define SURFACE_KEEP_FROM       (4u << 20)      /* bytes: smaller ones are not worth it */
#define SURFACE_KEEP_MAX        (32u << 20)     /* four entries retain at most 128 MiB */
#define SURFACE_KEPT            4
#define SURFACE_CLEAR_MS        40              /* kept memory is cleared this long after, if the display's driver has not done it */

static struct {
	IOBufferMemoryDescriptor *      memory;
	bool                            clear;          /* cleared since it was last a surface's */
	bool                            busy;           /* being cleared right now */
	uint64_t                        since;          /* when it was kept */
} gSurfaceKept[SURFACE_KEPT];
static IOLock *         gSurfaceKeptLock;
static thread_call_t    gSurfaceClearing;
static uint32_t         gSurfacesGivenAgain;    /* for MiniIOSurfaceCost() */

void
MiniIOSurfaceClearKept(void)
{
	if (gSurfaceKeptLock == NULL) {
		return;
	}
	IOLockLock(gSurfaceKeptLock);
	for (unsigned i = 0; i < SURFACE_KEPT; i++) {
		IOBufferMemoryDescriptor * memory = gSurfaceKept[i].memory;

		if (memory == NULL || gSurfaceKept[i].clear || gSurfaceKept[i].busy) {
			continue;
		}
		gSurfaceKept[i].busy = true;
		IOLockUnlock(gSurfaceKeptLock);
		bzero(memory->getBytesNoCopy(), memory->getCapacity());
		IOLockLock(gSurfaceKeptLock);
		gSurfaceKept[i].busy = false;
		gSurfaceKept[i].clear = true;
	}
	IOLockUnlock(gSurfaceKeptLock);
}

static void
surfaceMemoryClear(thread_call_param_t unused0 __unused, thread_call_param_t unused1 __unused)
{
	MiniIOSurfaceClearKept();
}

/* Memory for a surface: the state page and `bytes` after it, all zeroes. */
static IOBufferMemoryDescriptor *
surfaceMemory(vm_size_t bytes)
{
	IOBufferMemoryDescriptor * memory = NULL;
	bool clear = false;

	if (bytes >= SURFACE_KEEP_FROM && bytes <= SURFACE_KEEP_MAX && gSurfaceKeptLock != NULL) {
		IOLockLock(gSurfaceKeptLock);
		for (int pass = 0; pass < 2 && memory == NULL; pass++) {
			/* one that is clear already, if there is one */
			for (unsigned i = 0; i < SURFACE_KEPT && memory == NULL; i++) {
				if (gSurfaceKept[i].memory != NULL && !gSurfaceKept[i].busy && (pass == 1 || gSurfaceKept[i].clear) &&
				    gSurfaceKept[i].memory->getCapacity() == bytes) {
					memory = gSurfaceKept[i].memory;
					clear = gSurfaceKept[i].clear;
					gSurfaceKept[i].memory = NULL;
				}
			}
		}
		if (memory != NULL) OSIncrementAtomic(&gSurfacesGivenAgain);
		IOLockUnlock(gSurfaceKeptLock);
		if (memory != NULL && !clear) {
			bzero(memory->getBytesNoCopy(), bytes);
		}
	}
	if (memory == NULL) {
		memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared, bytes,
		    PAGE_SIZE);
		if (memory == NULL) {
			/* A shared kalloc extent can fail while the VM still has ample
			 * pages (full-resolution poster drawables hit this on Pong).
			 * Use a VM-backed descriptor and wire it before exposing its
			 * state/pixels. This is real backing memory, not a larger quota
			 * or an unprepared pageable surface handed to the GPU. */
			memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
			    kIODirectionInOut | kIOMemoryKernelUserShared | kIOMemoryPageable,
			    bytes, PAGE_SIZE);
			if (memory != NULL && memory->prepare() != kIOReturnSuccess) {
				memory->release();
				memory = NULL;
			}
		}
		if (memory != NULL) {
			bzero(memory->getBytesNoCopy(), bytes);
		}
	}
	return memory;
}

/*
 * A surface is gone: its memory is kept for the next, if it is big and nobody else has it. When
 * all the places are taken, it takes the place of the piece kept longest: pieces of a size nobody
 * asks for again (a big picture made once) once stayed there for good, and then no frame's memory
 * was kept any more -- each made afresh and freed (2 to 4 ms, and 1 to 2) instead of 0.3 and 0.05.
 */
static void
surfaceMemoryBack(IOBufferMemoryDescriptor * memory)
{
	IOBufferMemoryDescriptor * evicted = NULL;

	if (memory->getCapacity() >= SURFACE_KEEP_FROM && memory->getCapacity() <= SURFACE_KEEP_MAX &&
	    memory->getRetainCount() == 1 && gSurfaceKeptLock != NULL) {
		int oldest = -1;

		IOLockLock(gSurfaceKeptLock);
		for (unsigned i = 0; i < SURFACE_KEPT && memory != NULL; i++) {
			if (gSurfaceKept[i].memory == NULL) {
				gSurfaceKept[i].memory = memory;
				gSurfaceKept[i].clear = gSurfaceKept[i].busy = false;
				gSurfaceKept[i].since = mach_absolute_time();
				memory = NULL;
			} else if (!gSurfaceKept[i].busy && (oldest < 0 || gSurfaceKept[i].since < gSurfaceKept[oldest].since)) {
				oldest = (int) i;
			}
		}
		if (memory != NULL && oldest >= 0) {
			evicted = gSurfaceKept[oldest].memory;
			gSurfaceKept[oldest].memory = memory;
			gSurfaceKept[oldest].clear = gSurfaceKept[oldest].busy = false;
			gSurfaceKept[oldest].since = mach_absolute_time();
			memory = NULL;
		}
		IOLockUnlock(gSurfaceKeptLock);
		if (evicted != NULL) {
			evicted->release();
		}
		if (memory == NULL) {
			{
				AbsoluteTime deadline;

				clock_interval_to_deadline(SURFACE_CLEAR_MS, kMillisecondScale, &deadline);
				thread_call_enter_delayed(gSurfaceClearing, deadline);
			}
			return;
		}
	}
	memory->release();
}

void
MiniIOSurface::free(void)
{
	uint64_t began = mach_absolute_time();

	if (traced && kpixels != NULL) {
		uint32_t nonzero = 0, middle = 0;

		for (uint32_t at = 0; at + 4 <= info.allocSize; at += 64) {
			nonzero += kpixels[at] != 0 || kpixels[at + 1] != 0 || kpixels[at + 2] != 0 || kpixels[at + 3] != 0;
		}
		if (info.allocSize >= 4) {
			memcpy(&middle, kpixels + (info.allocSize / 2 & ~3u), 4);
		}
		traceLine("MiniIOSurface: surface %u (%ux%u) goes: of every 64 bytes %u of %u begin with a pixel that is not 0, one in "
		    "the middle %#010x\n", sid, info.width, info.height, nonzero, info.allocSize / 64, middle);
	}

	OSSafeReleaseNULL(values);
	OSSafeReleaseNULL(clientMap);
	if (client != NULL) {
		client->complete();
		client->release();
		client = NULL;
	}
	if (clientTask != TASK_NULL) {
		task_deallocate(clientTask);
		clientTask = TASK_NULL;
	}
	if (memory != NULL) {
		surfaceMemoryBack(memory);
		memory = NULL;
	}
	OSObject::free();
	OSAddAtomic64((SInt64) (mach_absolute_time() - began), (SInt64 *) &gSurfaceFreeing);
	OSIncrementAtomic(&gSurfacesFreed);
}

/* How many surfaces were made and freed since this was last asked, and the microseconds each took on average. */
void
MiniIOSurfaceCost(uint32_t * made, uint64_t * making, uint32_t * freed, uint64_t * freeing, uint32_t * again)
{
	uint64_t nanos;
	uint64_t makingTicks = __atomic_exchange_n(&gSurfaceMaking, 0, __ATOMIC_ACQ_REL);
	uint64_t freeingTicks = __atomic_exchange_n(&gSurfaceFreeing, 0, __ATOMIC_ACQ_REL);

	*again = OSBitAndAtomic(0, &gSurfacesGivenAgain);

	*made = OSBitAndAtomic(0, &gSurfacesMade);
	*freed = OSBitAndAtomic(0, &gSurfacesFreed);
	absolutetime_to_nanoseconds(makingTicks, &nanos);
	*making = *made ? nanos / NSEC_PER_USEC / *made : 0;
	absolutetime_to_nanoseconds(freeingTicks, &nanos);
	*freeing = *freed ? nanos / NSEC_PER_USEC / *freed : 0;
}

/* Called with gSurfaceLock held. Serialize the staged dictionary before
 * publishing either its contents or the seed/size observed by clients. */
IOReturn
MiniIOSurface::replaceValues(OSDictionary * replacement)
{
	struct minisurf_shared * sh = shared();
	uint32_t size = 0;

	if (replacement == NULL) return kIOReturnBadArgument;
	if (replacement->getCount() != 0) {
		OSSerialize * s = OSSerialize::binaryWithCapacity(4096);
		if (s == NULL) return kIOReturnNoMemory;
		if (!replacement->serialize(s)) {
			s->release();
			return kIOReturnNoMemory;
		}
		if (s->getLength() > UINT32_MAX - MINISURF_VALUE_HEADER) {
			s->release();
			return kIOReturnNoSpace;
		}
		size = s->getLength() + MINISURF_VALUE_HEADER;
		s->release();
	}
	replacement->retain();
	OSDictionary * previous = values;
	values = replacement;
	sh->valuesSize = size;
	sh->valuesSeed = (sh->valuesSeed | 1) + 2;
	OSSafeReleaseNULL(previous);
	return kIOReturnSuccess;
}

static uint32_t
dictNumber(OSDictionary * dict, const char * key, uint32_t missing)
{
	OSObject * obj = dict ? dict->getObject(key) : NULL;
	OSNumber * num = OSDynamicCast(OSNumber, obj);

	if (num != NULL) {
		return num->unsigned32BitValue();
	}
	if (obj == kOSBooleanTrue) {
		return 1;
	}
	if (obj == kOSBooleanFalse) {
		return 0;
	}
	return missing;
}

static uint32_t
alignUp(uint64_t value, uint32_t to)
{
	return (uint32_t) ((value + to - 1) / to * to);
}

/* 22H374 serializes geometry as 64-bit numbers. This implementation bounds
 * its internal storage to 512 MiB; reject values before narrowing them. */
static bool
surfaceGeometryValid(OSDictionary *props)
{
	static const char * const keys[] = {
		"IOSurfaceWidth", "IOSurfaceHeight", "IOSurfaceElementWidth", "IOSurfaceElementHeight",
		"IOSurfaceBytesPerElement", "IOSurfaceBytesPerRow", "IOSurfaceAllocSize", "IOSurfaceOffset",
	};
	static const char * const planeKeys[] = {
		"IOSurfacePlaneWidth", "IOSurfacePlaneHeight", "IOSurfacePlaneElementWidth", "IOSurfacePlaneElementHeight",
		"IOSurfacePlaneBytesPerElement", "IOSurfacePlaneBytesPerRow", "IOSurfacePlaneSize", "IOSurfacePlaneOffset",
		"IOSurfacePlaneBase", "IOSurfacePlaneExtendedPixelsOnLeft", "IOSurfacePlaneExtendedPixelsOnRight",
		"IOSurfacePlaneExtendedPixelsOnTop", "IOSurfacePlaneExtendedPixelsOnBottom",
	};
	for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
		OSObject *object = props->getObject(keys[i]);
		OSNumber *number = OSDynamicCast(OSNumber, object);
		if (object != NULL && (number == NULL || number->unsigned64BitValue() > UINT32_MAX)) return false;
	}
	OSObject *address = props->getObject("IOSurfaceAddress");
	if (address != NULL && OSDynamicCast(OSNumber, address) == NULL) return false;
	OSObject *object = props->getObject("IOSurfacePlaneInfo");
	OSArray *planes = OSDynamicCast(OSArray, object);
	if (object != NULL && planes == NULL) return false;
	if (planes != NULL) {
		if (planes->getCount() > MINISURF_MAX_PLANES) return false;
		for (unsigned p = 0; p < planes->getCount(); p++) {
			OSDictionary *plane = OSDynamicCast(OSDictionary, planes->getObject(p));
			if (plane == NULL) return false;
			for (unsigned i = 0; i < sizeof(planeKeys) / sizeof(planeKeys[0]); i++) {
				OSObject *value = plane->getObject(planeKeys[i]);
				OSNumber *number = OSDynamicCast(OSNumber, value);
				if (value != NULL && (number == NULL || number->unsigned64BitValue() > UINT32_MAX)) return false;
			}
		}
	}
	return true;
}

/* Bytes per element when the client did not say. */
static uint32_t
defaultBytesPerElement(uint32_t format)
{
	switch (format) {
	case FOURCC('L', '0', '0', '8'):
	case FOURCC('A', '0', '0', '8'):
	case 0x00000008:
		return 1;
	case FOURCC('L', '5', '6', '5'):
	case FOURCC('B', '5', '6', '5'):
	case FOURCC('L', '5', '5', '5'):
	case FOURCC('2', 'v', 'u', 'y'):
	case FOURCC('y', 'u', 'v', 's'):
	case FOURCC('y', 'u', 'v', 'f'):
	case FOURCC('L', '0', '1', '6'):
	case FOURCC('L', '0', '0', 'h'):
		return 2;
	case FOURCC('R', 'G', 'h', 'A'):
		return 8;
	case FOURCC('R', 'G', 'f', 'A'):
		return 16;
	default:
		return 4;
	}
}

/*
 * Two-plane YCbCr formats: luma, then interleaved chroma.
 * Returns false for anything else. *wide: 10-bit samples in 16 bits.
 */
static bool
biplanarLayout(uint32_t format, uint32_t * hsub, uint32_t * vsub, bool * wide)
{
	switch (format) {
	case FOURCC('4', '2', '0', 'v'): case FOURCC('4', '2', '0', 'f'):
		*hsub = 2; *vsub = 2; *wide = false; return true;
	case FOURCC('4', '2', '2', 'v'): case FOURCC('4', '2', '2', 'f'):
		*hsub = 2; *vsub = 1; *wide = false; return true;
	case FOURCC('4', '4', '4', 'v'): case FOURCC('4', '4', '4', 'f'):
		*hsub = 1; *vsub = 1; *wide = false; return true;
	case FOURCC('x', '4', '2', '0'): case FOURCC('x', 'f', '2', '0'):
		*hsub = 2; *vsub = 2; *wide = true; return true;
	case FOURCC('x', '4', '2', '2'): case FOURCC('x', 'f', '2', '2'):
		*hsub = 2; *vsub = 1; *wide = true; return true;
	case FOURCC('x', '4', '4', '4'): case FOURCC('x', 'f', '4', '4'):
		*hsub = 1; *vsub = 1; *wide = true; return true;
	default:
		return false;
	}
}

static void
describeComponents(struct minisurf_plane * plane, uint32_t format)
{
	/* in memory order; names: 1 alpha, 2 red, 3 green, 4 blue */
	static const uint8_t bgra[4] = { 4, 3, 2, 1 };
	static const uint8_t rgba[4] = { 2, 3, 4, 1 };
	const uint8_t * names;

	if (format == FOURCC('B', 'G', 'R', 'A')) {
		names = bgra;
	} else if (format == FOURCC('R', 'G', 'B', 'A')) {
		names = rgba;
	} else {
		return;
	}
	plane->componentCount = 4;
	for (unsigned i = 0; i < 4; i++) {
		plane->componentBitDepth[i] = 8;
		plane->componentBitOffset[i] = (uint8_t) (8 * i);
		plane->componentName[i] = names[i];
		plane->componentType[i] = 1;            /* unsigned integer */
		plane->componentRange[i] = 1;           /* full range */
	}
}

/*
 * Make a surface from the properties a client gave to IOSurfaceCreate().
 * Returned with one holder, and entered in the table.
 */
static MiniIOSurface *
surfaceCreate(OSDictionary * props, IOReturn * error)
{
	MiniIOSurface * s;
	struct minisurf_result * info;
	uint32_t width, height, format, bpe, ew, eh, bpr, alloc, offset, planeCount = 0;
	uint32_t hsub, vsub;
	bool wide;
	OSArray * planeInfo;
	OSNumber * wrapped;
	uint64_t needed;

	*error = kIOReturnBadArgument;
	if (!surfaceGeometryValid(props)) {
		return NULL;
	}
	width = dictNumber(props, "IOSurfaceWidth", 0);
	height = dictNumber(props, "IOSurfaceHeight", 0);
	format = dictNumber(props, "IOSurfacePixelFormat", 0);
	/* Preserve the requested storage format and planes. Relabelling packed
	 * 10-bit or separate-alpha data as BGRA does not convert its bytes. The
	 * UUID-bound 22H374 compositor adapter selects BGRA for CPU scanout. */
	ew = dictNumber(props, "IOSurfaceElementWidth", 1);
	eh = dictNumber(props, "IOSurfaceElementHeight", 1);
	bpe = dictNumber(props, "IOSurfaceBytesPerElement", 0);
	offset = dictNumber(props, "IOSurfaceOffset", 0);
	if (width > MINISURF_MAX_DIMENSION || height > MINISURF_MAX_DIMENSION || ew == 0 || eh == 0 || ew > 255 || eh > 255) {
		return NULL;
	}
	if (props->getObject("IOSurfaceAddressRanges") != NULL) {
		IOLog("MiniIOSurface: wrapping client memory in pieces is not supported\n");
		*error = kIOReturnUnsupported;
		return NULL;
	}
	/*
	 * A surface around memory the client has already: CoreAnimation's OpenGL ES renderer makes
	 * them around pictures it has in memory (an application's icon, a layer's contents as the
	 * application has drawn them), to hand them to the GPU as they are. The surface's pixels
	 * are that memory itself, not a copy: the picture goes on being drawn into after the
	 * surface is made, and whoever looks at the surface is to see what is there now.
	 */
	wrapped = OSDynamicCast(OSNumber, props->getObject("IOSurfaceAddress"));

	s = OSTypeAlloc(MiniIOSurface);
	if (s == NULL || !s->init()) {
		OSSafeReleaseNULL(s);
		*error = kIOReturnNoMemory;
		return NULL;
	}
	info = &s->info;

	planeInfo = OSDynamicCast(OSArray, props->getObject("IOSurfacePlaneInfo"));
	needed = 0;
	if (planeInfo != NULL && planeInfo->getCount() != 0) {
		planeCount = planeInfo->getCount();
		if (planeCount > MINISURF_MAX_PLANES) {
			IOLog("MiniIOSurface: %u planes asked for, %u supported\n", planeCount, MINISURF_MAX_PLANES);
			s->release();
			return NULL;
		}
		for (uint32_t i = 0; i < planeCount; i++) {
			OSDictionary * pd = OSDynamicCast(OSDictionary, planeInfo->getObject(i));
			struct minisurf_plane * p = &s->planes[i];
			uint32_t pew = dictNumber(pd, "IOSurfacePlaneElementWidth", 1);
			uint32_t peh = dictNumber(pd, "IOSurfacePlaneElementHeight", 1);

			if (pew == 0 || peh == 0 || pew > 255 || peh > 255) {
				s->release();
				return NULL;
			}
			p->width = dictNumber(pd, "IOSurfacePlaneWidth", width);
			p->height = dictNumber(pd, "IOSurfacePlaneHeight", height);
			uint32_t pbpe = dictNumber(pd, "IOSurfacePlaneBytesPerElement", bpe ? bpe : 1);
			if (p->width > MINISURF_MAX_DIMENSION || p->height > MINISURF_MAX_DIMENSION ||
			    pbpe == 0 || pbpe > 65535) {
				s->release();
				return NULL;
			}
			p->bytesPerElement = (uint16_t) dictNumber(pd, "IOSurfacePlaneBytesPerElement", bpe ? bpe : 1);
			p->elementWidth = (uint8_t) pew;
			p->elementHeight = (uint8_t) peh;
			p->bytesPerRow = dictNumber(pd, "IOSurfacePlaneBytesPerRow", 0);
			if (p->bytesPerRow == 0) {
				p->bytesPerRow = alignUp((uint64_t) ((p->width + pew - 1) / pew) * p->bytesPerElement, MINISURF_ROW_ALIGN);
			}
			p->size = dictNumber(pd, "IOSurfacePlaneSize", 0);
			if (p->size == 0) {
				uint64_t planeSize = (uint64_t)p->bytesPerRow * ((p->height + peh - 1) / peh);
				if (planeSize > MINISURF_MAX_ALLOC) {
					s->release();
					return NULL;
				}
				p->size = (uint32_t)planeSize;
			}
			if (p->bytesPerRow < (uint64_t)((p->width + pew - 1) / pew) * pbpe ||
			    p->size < (uint64_t)p->bytesPerRow * ((p->height + peh - 1) / peh)) {
				s->release();
				return NULL;
			}
			p->offset = dictNumber(pd, "IOSurfacePlaneOffset", dictNumber(pd, "IOSurfacePlaneBase", (uint32_t) needed));
			p->extendedPixels[0] = dictNumber(pd, "IOSurfacePlaneExtendedPixelsOnLeft", 0);
			p->extendedPixels[1] = dictNumber(pd, "IOSurfacePlaneExtendedPixelsOnRight", 0);
			p->extendedPixels[2] = dictNumber(pd, "IOSurfacePlaneExtendedPixelsOnTop", 0);
			p->extendedPixels[3] = dictNumber(pd, "IOSurfacePlaneExtendedPixelsOnBottom", 0);
			if ((uint64_t) p->offset + p->size > needed) {
				needed = (uint64_t) p->offset + p->size;
			}
		}
	} else if (biplanarLayout(format, &hsub, &vsub, &wide) && width != 0 && height != 0) {
		struct minisurf_plane * y = &s->planes[0], * c = &s->planes[1];

		planeCount = 2;
		y->width = width;
		y->height = height;
		y->bytesPerElement = wide ? 2 : 1;
		y->elementWidth = y->elementHeight = 1;
		y->bytesPerRow = alignUp((uint64_t) width * y->bytesPerElement, MINISURF_ROW_ALIGN);
		y->size = y->bytesPerRow * height;
		y->offset = 0;
		c->width = (width + hsub - 1) / hsub;
		c->height = (height + vsub - 1) / vsub;
		c->bytesPerElement = wide ? 4 : 2;
		c->elementWidth = c->elementHeight = 1;
		c->bytesPerRow = alignUp((uint64_t) c->width * c->bytesPerElement, MINISURF_ROW_ALIGN);
		c->size = c->bytesPerRow * c->height;
		c->offset = y->size;
		needed = (uint64_t) c->offset + c->size;
	}

	if (bpe == 0) {
		bpe = planeCount ? s->planes[0].bytesPerElement : defaultBytesPerElement(format);
	}
	if (bpe == 0 || bpe > 65535) {
		s->release();
		return NULL;
	}
	bpr = dictNumber(props, "IOSurfaceBytesPerRow", 0);
	if (bpr == 0) {
		bpr = planeCount ? s->planes[0].bytesPerRow
		    : alignUp((uint64_t) ((width + ew - 1) / ew) * bpe, MINISURF_ROW_ALIGN);
	}
	if (planeCount == 0) {
		if (bpr < (uint64_t)((width + ew - 1) / ew) * bpe) {
			s->release();
			return NULL;
		}
		needed = (uint64_t) bpr * ((height + eh - 1) / eh);
		/* the one implicit plane, for the per-plane getters */
		s->planes[0].width = width;
		s->planes[0].height = height;
		s->planes[0].bytesPerRow = bpr;
		s->planes[0].bytesPerElement = (uint16_t) bpe;
		s->planes[0].elementWidth = (uint8_t) ew;
		s->planes[0].elementHeight = (uint8_t) eh;
		s->planes[0].size = (uint32_t) needed;
		describeComponents(&s->planes[0], format);
	}
	needed += offset;
	alloc = dictNumber(props, "IOSurfaceAllocSize", 0);
	if (alloc < needed) {
		if (alloc != 0) {
			IOLog("MiniIOSurface: alloc size %u too small for %ux%u '%.4s', using %llu\n", alloc, width, height,
			    (const char *) &format, needed);
		}
		if (needed > MINISURF_MAX_ALLOC) {
			s->release();
			return NULL;
		}
		alloc = (uint32_t) needed;
	}
	if (alloc == 0 || alloc > MINISURF_MAX_ALLOC) {
		s->release();
		return NULL;
	}
	if (wrapped == NULL) {
		alloc = alignUp(alloc, (uint32_t) PAGE_SIZE);
	} else {
		/* (the memory is as big as its owner says, and not a byte of ours is added to it) */
		alloc = dictNumber(props, "IOSurfaceAllocSize", (uint32_t) needed);
		if (alloc < needed || wrapped->unsigned64BitValue() > ~0ULL - alloc) {
			s->release();
			return NULL;
		}
	}

	s->memory = surfaceMemory((vm_size_t) PAGE_SIZE + (wrapped ? 0 : alloc));
	if (s->memory == NULL) {
		IOLog("MiniIOSurface: no memory for %u bytes (%u surfaces, %llu MB in use)\n", alloc, gSurfaceCount,
		    gSurfaceBytes >> 20);
		s->release();
		*error = kIOReturnNoMemory;
		return NULL;
	}
	s->kbase = (uint8_t *) s->memory->getBytesNoCopy();
	s->values = OSDictionary::withCapacity(4);
	if (s->values == NULL) {
		s->release();
		*error = kIOReturnNoMemory;
		return NULL;
	}
	s->kpixels = s->kbase + PAGE_SIZE;
	if (wrapped != NULL) {
		s->clientTask = current_task();
		task_reference(s->clientTask);
		s->clientAddress = wrapped->unsigned64BitValue();
		IOReturn held = kIOReturnNoMemory;

		/* (held for writing if it can be written, which a picture that is only shown need not be) */
		for (unsigned attempt = 0; attempt < 2 && held != kIOReturnSuccess; attempt++) {
			OSSafeReleaseNULL(s->client);
			s->client = IOMemoryDescriptor::withAddressRange(s->clientAddress, alloc,
			    attempt == 0 ? kIODirectionInOut : kIODirectionOut, s->clientTask);
			held = s->client != NULL ? s->client->prepare() : kIOReturnNoMemory;
		}
		if (held == kIOReturnSuccess) {
			s->clientMap = s->client->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapReadOnly);
		} else {
			OSSafeReleaseNULL(s->client);
		}
		if (s->clientMap == NULL) {
			if (gSurfaceUnheld++ < 8) {
				IOLog("MiniIOSurface: the memory to make a surface around (%u bytes at %#llx) cannot be %s (%#x)\n", alloc,
				    s->clientAddress, held == kIOReturnSuccess ? "seen from here" : "held", held);
			}
			s->release();
			*error = kIOReturnVMError;
			return NULL;
		}
		s->kpixels = (uint8_t *) s->clientMap->getVirtualAddress();
	}

	info->allocSize = alloc;
	info->width = width;
	info->height = height;
	info->bytesPerRow = bpr;
	info->offset = offset;
	info->pixelFormat = format;
	info->planeCount = planeCount;
	info->bytesPerElement = (uint16_t) bpe;
	info->elementWidth = (uint8_t) ew;
	info->elementHeight = (uint8_t) eh;
	info->cacheMode = dictNumber(props, "IOSurfaceCacheMode", 0);
	info->subsampling = (uint8_t) dictNumber(props, "IOSurfaceSubsampling", 0);
	info->prohibitUseCount = (uint8_t) dictNumber(props, "IOSurfaceProhibitUseCount", 0);
	info->sliceCount = dictNumber(props, "IOSurfaceSliceCount", 0);
	OSNumber * protection = OSDynamicCast(OSNumber, props->getObject("IOSurfaceProtectionOptions"));
	info->protectionOptions = protection ? protection->unsigned64BitValue() : 0;

	IOLockLock(gSurfaceLock);
	uint32_t sid = 0;
	for (uint32_t tries = 0; tries < MINISURF_TABLE_SIZE - 1; tries++) {
		uint32_t candidate = gSurfaceNext;

		gSurfaceNext = (gSurfaceNext + 1 < MINISURF_TABLE_SIZE) ? gSurfaceNext + 1 : 1;
		if (gSurfaceTable[candidate] == NULL) {
			sid = candidate;
			break;
		}
	}
	if (sid == 0) {
		IOLockUnlock(gSurfaceLock);
		IOLog("MiniIOSurface: the surface table is full\n");
		s->release();
		*error = kIOReturnNoResources;
		return NULL;
	}
	s->sid = sid;
	s->holders = 1;
	info->sid = sid;
	info->traceID = sid;
	gSurfaceTable[sid] = s;                 /* the table owns the object until the last holder goes */
	gSurfaceCount++;
	gSurfaceBytes += alloc;

	struct minisurf_shared * sh = s->shared();
	sh->registryID = 0x100000000ULL + sid;
	sh->seed = 1;
	sh->valuesSeed = 1;
	sh->pixelSizeCasting = (uint8_t) dictNumber(props, "IOSurfacePixelSizeCastingAllowed", 1);
	sh->displayable = 1;
	sh->sysMemOnly = (uint8_t) dictNumber(props, "IOSurfaceSysMemOnly", 0);
	IOLockUnlock(gSurfaceLock);

	*error = kIOReturnSuccess;
	return s;
}

/* With the lock held. */
static void
surfaceHold(MiniIOSurface * s)
{
	s->holders++;
}

/* With the lock held. The caller must not touch the surface afterwards. */
static void
surfaceUnhold(MiniIOSurface * s)
{
	if (--s->holders != 0) {
		return;
	}
	gSurfaceTable[s->sid] = NULL;
	gSurfaceCount--;
	gSurfaceBytes -= s->info.allocSize;
	s->release();
}

MiniIOSurface *
MiniIOSurfaceCopy(uint32_t sid)
{
	MiniIOSurface * s = NULL;

	if (gSurfaceLock == NULL || sid == 0 || sid >= MINISURF_TABLE_SIZE) {
		return NULL;
	}
	IOLockLock(gSurfaceLock);
	s = gSurfaceTable[sid];
	if (s != NULL) {
		surfaceHold(s);
	}
	IOLockUnlock(gSurfaceLock);
	return s;
}

/* How many surfaces there are and how much (wired) memory they hold: for the kernel's memory report. */
extern "C" void
MiniIOSurfaceUsage(uint32_t * count, uint64_t * bytes)
{
	*count = gSurfaceCount;
	*bytes = gSurfaceBytes;
}

void
MiniIOSurfaceDrop(MiniIOSurface * s)
{
	if (s == NULL) {
		return;
	}
	IOLockLock(gSurfaceLock);
	surfaceUnhold(s);
	IOLockUnlock(gSurfaceLock);
}

MiniIOSurface *
MiniIOSurfaceCreateSimple(uint32_t width, uint32_t height, uint32_t pixelFormat)
{
	OSDictionary * props = OSDictionary::withCapacity(4);
	MiniIOSurface * s = NULL;
	IOReturn error;

	if (props == NULL || gSurfaceLock == NULL) {
		OSSafeReleaseNULL(props);
		return NULL;
	}
	const char *keys[] = { "IOSurfaceWidth", "IOSurfaceHeight", "IOSurfacePixelFormat" };
	const uint32_t numbers[] = { width, height, pixelFormat };
	for (unsigned i = 0; i < 3; i++) {
		OSNumber *n = OSNumber::withNumber(numbers[i], 32);
		bool added = n != NULL && props->setObject(keys[i], n);
		OSSafeReleaseNULL(n);
		if (!added) {
			props->release();
			return NULL;
		}
	}
	s = surfaceCreate(props, &error);
	props->release();
	return s;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

/* What a Mach send right for a surface points at. Holds the surface while any right exists. */
class IOSurfaceSendRight : public OSObject
{
	OSDeclareDefaultStructors(IOSurfaceSendRight);

public:
	MiniIOSurface * surface;

	virtual bool
	init(void) APPLE_KEXT_OVERRIDE
	{
		return OSObject::init();
	}
	virtual void free(void) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IOSurfaceSendRight, OSObject);

void
IOSurfaceSendRight::free(void)
{
	MiniIOSurfaceDrop(surface);
	surface = NULL;
	OSObject::free();
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

class IOCoreSurfaceRoot : public IOService
{
	OSDeclareDefaultStructors(IOCoreSurfaceRoot);

public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IOCoreSurfaceRoot, IOService);

bool
IOCoreSurfaceRoot::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	if (!setProperty(kIOUserClientClassKey, "IOSurfaceRootUserClient")) {
		IOLog("MiniIOSurface: no memory for the user-client property; root not published\n");
		IOService::stop(provider);
		return false;
	}
	setName("IOCoreSurfaceRoot");
	registerService();
	return true;
}

bool
MiniIOSurfaceStart(IOService * provider)
{
	IOCoreSurfaceRoot * root = NULL;

	gSurfaceLock = IOLockAlloc();
	gSurfaceKeptLock = IOLockAlloc();
	if (gSurfaceLock == NULL || gSurfaceKeptLock == NULL) {
		IOLog("MiniIOSurface: no memory for surface locks\n");
		goto failed;
	}
	if (!PE_parse_boot_arg_str("surftrace_of", gSurfaceTraceOf, sizeof(gSurfaceTraceOf))) {
		gSurfaceTraceOf[0] = 0;
	}
	gSurfaceClearing = thread_call_allocate(surfaceMemoryClear, NULL);
	if (gSurfaceClearing == NULL) {
		IOLog("MiniIOSurface: cannot allocate the surface cleanup call\n");
		goto failed;
	}
	root = OSTypeAlloc(IOCoreSurfaceRoot);
	if (root == NULL || !root->init() || !root->attach(provider)) {
		IOLog("MiniIOSurface: cannot create the root service\n");
		goto failed;
	}
	if (!root->start(provider)) {
		root->detach(provider);
		IOLog("MiniIOSurface: the root service did not start\n");
		goto failed;
	}
	root->release();
	return true;
failed:
	OSSafeReleaseNULL(root);
	if (gSurfaceClearing != NULL) {
		thread_call_free(gSurfaceClearing);
		gSurfaceClearing = NULL;
	}
	if (gSurfaceKeptLock != NULL) {
		IOLockFree(gSurfaceKeptLock);
		gSurfaceKeptLock = NULL;
	}
	if (gSurfaceLock != NULL) {
		IOLockFree(gSurfaceLock);
		gSurfaceLock = NULL;
	}
	return false;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

/* One surface as one client has it. */
struct minisurf_client_ref {
	MiniIOSurface * surface;                /* held */
	IOMemoryMap *   map;                    /* the whole of it in the client's address space */
	IOMemoryMap *   pixelMap;               /* ... the pixels, where those are another client's memory */
	uint32_t        use[2];                 /* what this client added to the use counts */
	bool            detached;               /* the client let go of it and will release shortly */
};

class IOSurfaceRootUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(IOSurfaceRootUserClient);

	task_t                          fTask;                  /* retained: see initWithTask() */
	struct { MiniIOSurface *surface; uint32_t writers; } fGpuHolds[256];
	IOReturn gpuHandoff(IOExternalMethodArguments *args);
	void abandonGpuHolds(void);
	struct minisurf_client_ref *    fRefs;
	uint32_t                        fRefCount;
	uint32_t                        fRefCapacity;
	OSArray *                       fCoreVideoKeys;
	IOExternalTrap                  fTraps[kSurfaceTrapCount];

	struct minisurf_client_ref * findRef(uint32_t sid, bool detached);
	struct minisurf_client_ref * addRef(MiniIOSurface * surface);
	void dropRef(struct minisurf_client_ref * ref);
	IOReturn returnSurface(struct minisurf_client_ref * ref, bool known, IOExternalMethodArguments * args);

	IOReturn methodInit(IOExternalMethodArguments * args);
	IOReturn methodCreate(IOExternalMethodArguments * args);
	IOReturn methodWrapClientImage(IOExternalMethodArguments * args);
	IOReturn methodLookup(IOExternalMethodArguments * args);
	IOReturn methodLookupFromPort(IOExternalMethodArguments * args);
	IOReturn methodCreatePort(IOExternalMethodArguments * args);
	IOReturn methodSetValue(IOExternalMethodArguments * args, const uint8_t * in, size_t inSize);
	IOReturn methodCopyValue(IOExternalMethodArguments * args, const uint8_t * in, size_t inSize);
	IOReturn methodRemoveValue(IOExternalMethodArguments * args, const uint8_t * in, size_t inSize);
	IOReturn methodSetBulkAttachments(const uint8_t * in, size_t inSize);
	IOReturn methodSetCoreVideoBridgedKeys(const uint8_t * in, size_t inSize);

	IOReturn trapIncrementUseCount(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapDecrementUseCount(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapLock(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapUnlock(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapDetach(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapRelease(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapRemoveCoreVideoBridgedValues(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapRemoveBulkAttachments(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn trapUnsupported(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6);
	IOReturn lockCommon(uint32_t sid, uint32_t options, user_addr_t seedOut);
	IOReturn useCountCommon(uint32_t sid, uint32_t category, int delta);

public:
	virtual bool initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
	IOReturn pongExternalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference);
	virtual IOExternalTrap * getTargetAndTrapForIndex(IOService ** targetP, UInt32 index) APPLE_KEXT_OVERRIDE;
	static mach_port_name_t makeSendRight(task_t task, MiniIOSurface * surface);
};

OSDefineMetaClassAndStructors(IOSurfaceRootUserClient, IOUserClient);

bool
IOSurfaceRootUserClient::initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) {
		return false;
	}
	/* The connection can be sent to another process, which may call on it after its maker is gone. */
	task_reference(owningTask);
	fTask = owningTask;
	return true;
}

bool
IOSurfaceRootUserClient::start(IOService * provider)
{
	if (!IOUserClient::start(provider)) {
		return false;
	}
	bzero(fTraps, sizeof(fTraps));
	fTraps[kSurfaceTrapIncrementUseCount].func = (IOTrap) & IOSurfaceRootUserClient::trapIncrementUseCount;
	fTraps[kSurfaceTrapDecrementUseCount].func = (IOTrap) & IOSurfaceRootUserClient::trapDecrementUseCount;
	fTraps[kSurfaceTrapLock].func = (IOTrap) & IOSurfaceRootUserClient::trapLock;
	fTraps[kSurfaceTrapUnlock].func = (IOTrap) & IOSurfaceRootUserClient::trapUnlock;
	fTraps[kSurfaceTrapDetach].func = (IOTrap) & IOSurfaceRootUserClient::trapDetach;
	fTraps[kSurfaceTrapRelease].func = (IOTrap) & IOSurfaceRootUserClient::trapRelease;
	fTraps[kSurfaceTrapRemoveCoreVideoBridgedValues].func = (IOTrap) & IOSurfaceRootUserClient::trapRemoveCoreVideoBridgedValues;
	fTraps[kSurfaceTrapRemoveBulkAttachments].func = (IOTrap) & IOSurfaceRootUserClient::trapRemoveBulkAttachments;
	fTraps[kSurfaceTrapSignalEvent].func = (IOTrap) & IOSurfaceRootUserClient::trapUnsupported;
	fTraps[kSurfaceTrapAppendTransaction].func = (IOTrap) & IOSurfaceRootUserClient::trapUnsupported;
	fTraps[kSurfaceTrapPruneTransactionList].func = (IOTrap) & IOSurfaceRootUserClient::trapUnsupported;
	for (unsigned i = 0; i < kSurfaceTrapCount; i++) {
		fTraps[i].object = this;
	}
	return true;
}

IOReturn
IOSurfaceRootUserClient::clientClose(void)
{
	IOLockLock(gSurfaceLock);
	abandonGpuHolds();
	while (fRefCount != 0) {
		dropRef(&fRefs[fRefCount - 1]);
	}
	IOLockUnlock(gSurfaceLock);
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

void
IOSurfaceRootUserClient::free(void)
{
	if(gSurfaceLock) {IOLockLock(gSurfaceLock);abandonGpuHolds();IOLockUnlock(gSurfaceLock);}
	if (fRefs != NULL) {
		if (gSurfaceLock != NULL) {
			IOLockLock(gSurfaceLock);
			while (fRefCount != 0) {
				dropRef(&fRefs[fRefCount - 1]);
			}
			IOLockUnlock(gSurfaceLock);
		}
		IODelete(fRefs, struct minisurf_client_ref, fRefCapacity);
		fRefs = NULL;
	}
	OSSafeReleaseNULL(fCoreVideoKeys);
	if (fTask != TASK_NULL) {
		task_deallocate(fTask);
		fTask = TASK_NULL;
	}
	IOUserClient::free();
}

/* All three with the lock held. */
struct minisurf_client_ref *
IOSurfaceRootUserClient::findRef(uint32_t sid, bool detached)
{
	for (uint32_t i = 0; i < fRefCount; i++) {
		if (fRefs[i].surface->sid == sid && fRefs[i].detached == detached) {
			return &fRefs[i];
		}
	}
	return NULL;
}

struct minisurf_client_ref *
IOSurfaceRootUserClient::addRef(MiniIOSurface * surface)
{
	struct minisurf_client_ref * ref;
	IOMemoryMap * map, *pixelMap = NULL;

	if (fRefCount == fRefCapacity) {
		if (fRefCapacity >= MINISURF_TABLE_SIZE) {
			return NULL;
		}
		uint32_t capacity = fRefCapacity ? fRefCapacity * 2 : 16;
		struct minisurf_client_ref * refs = IONew(struct minisurf_client_ref, capacity);

		if (refs == NULL) {
			return NULL;
		}
		if (fRefs != NULL) {
			memcpy(refs, fRefs, fRefCount * sizeof(*refs));
			IODelete(fRefs, struct minisurf_client_ref, fRefCapacity);
		}
		fRefs = refs;
		fRefCapacity = capacity;
	}
	map = surface->memory->createMappingInTask(fTask, 0, kIOMapAnywhere);
	if (map == NULL) {
		IOLog("MiniIOSurface: cannot map surface %u (%u bytes) into the client\n", surface->sid, surface->info.allocSize);
		return NULL;
	}
	if (surface->client != NULL && surface->clientTask != fTask) {
		IOOptionBits pixelOptions = kIOMapAnywhere;
		if (surface->client->getDirection() == kIODirectionOut) {
			/* A read-only image can be shared for reading. Darwin24 must
			 * not be asked to create a writable foreign mapping for it. */
			pixelOptions |= kIOMapReadOnly;
		}
		pixelMap = surface->client->createMappingInTask(fTask, 0, pixelOptions);
		if (pixelMap == NULL) {
			map->release();
			return NULL;
		}
	}
	/* Publish a client reference only after both mappings exist. A failed
	 * foreign-task mapping must never return the owner's virtual address. */
	ref = &fRefs[fRefCount++];
	bzero(ref, sizeof(*ref));
	ref->surface = surface;
	ref->map = map;
	ref->pixelMap = pixelMap;
	surfaceHold(surface);
	return ref;
}

void
IOSurfaceRootUserClient::dropRef(struct minisurf_client_ref * ref)
{
	MiniIOSurface * s = ref->surface;

	for (unsigned c = 0; c < 2; c++) {
		s->useCount[c] -= ref->use[c];
	}
	s->shared()->useCount = (uint64_t) s->useCount[1] << 32 | s->useCount[0];
	OSSafeReleaseNULL(ref->map);
	OSSafeReleaseNULL(ref->pixelMap);
	*ref = fRefs[--fRefCount];
	surfaceUnhold(s);
}

static uint32_t
resultSize(const MiniIOSurface * s)
{
	uint32_t planes = s->info.planeCount ? s->info.planeCount : 1;

	return (uint32_t) (sizeof(minisurf_result18) + planes * sizeof(minisurf_plane18));
}

/* Describe the surface to the client. known: it has the surface already, do not build a second view. */
IOReturn
IOSurfaceRootUserClient::returnSurface(struct minisurf_client_ref * ref, bool known, IOExternalMethodArguments * args)
{
	MiniIOSurface * s = ref->surface;
	uint32_t size = resultSize(s);
	minisurf_result18 * r = (minisurf_result18 *) args->structureOutput;
	mach_vm_address_t address = ref->map->getAddress();

	if (r == NULL || args->structureOutputSize < size) {
		return kIOReturnBadArgument;
	}
	bzero(r, size);
	const minisurf_result & info = s->info;
	r->sid = info.sid;
	r->allocSize = info.allocSize;
	r->width = info.width;
	r->height = info.height;
	r->bytesPerRow = info.bytesPerRow;
	r->offset = info.offset;
	r->pixelFormat = info.pixelFormat;
	r->planeCount = info.planeCount;
	r->bytesPerElement = info.bytesPerElement;
	r->elementWidth = info.elementWidth;
	r->elementHeight = info.elementHeight;
	r->cacheMode = info.cacheMode;
	r->lockSeed = info.lockSeed;
	r->subsampling = info.subsampling;
	r->prohibitUseCount = info.prohibitUseCount;
	r->parentID = info.parentID;
	r->sliceCount = info.sliceCount;
	r->traceID = info.traceID;
	r->protectionOptions = info.protectionOptions;
	minisurf_plane18 * planes = (minisurf_plane18 *)(r + 1);
	for (uint32_t i = 0; i < (info.planeCount ? info.planeCount : 1); i++) {
		const minisurf_plane & p = s->planes[i];
		planes[i].width = p.width;
		planes[i].height = p.height;
		planes[i].offset = p.offset;
		planes[i].bytesPerRow = p.bytesPerRow;
		planes[i].size = p.size;
		planes[i].bytesPerElement = p.bytesPerElement;
		planes[i].elementWidth = p.elementWidth;
		planes[i].elementHeight = p.elementHeight;
		planes[i].componentCount = p.componentCount;
		planes[i].addressFormat = p.addressFormat;
		memcpy(planes[i].componentBitDepth, p.componentBitDepth, sizeof(p.componentBitDepth));
		memcpy(planes[i].componentBitOffset, p.componentBitOffset, sizeof(p.componentBitOffset));
		memcpy(planes[i].componentName, p.componentName, sizeof(p.componentName));
		memcpy(planes[i].componentType, p.componentType, sizeof(p.componentType));
		memcpy(planes[i].componentRange, p.componentRange, sizeof(p.componentRange));
		planes[i].compression = p.compression;
		memcpy(planes[i].extendedPixels, p.extendedPixels, sizeof(p.extendedPixels));
	}
	r->shared = address;
	r->aux = address + MINISURF_AUX_OFFSET;
	r->base = known ? ~0ULL : s->client == NULL ? address + PAGE_SIZE :
	    ref->pixelMap != NULL ? ref->pixelMap->getAddress() : s->clientAddress;
	args->structureOutputSize = size;
	return kIOReturnSuccess;
}

IOReturn
IOSurfaceRootUserClient::methodInit(IOExternalMethodArguments * args)
{
	struct {
		uint32_t allocAlignMask;
		uint32_t rowAlignMask;
		uint64_t maxBytesPerRow;
		uint64_t maxWidth;
		uint64_t maxHeight;
		uint16_t reserved;
		uint16_t version;
		uint32_t reserved24;
	} reply;

	static_assert(sizeof(reply) == 0x28, "22H374 init reply");
	static_assert(offsetof(decltype(reply), version) == 0x22, "22H374 init version");
	if (args->structureOutput == NULL || args->structureOutputSize < sizeof(reply)) {
		return kIOReturnBadArgument;
	}
	reply.allocAlignMask = (uint32_t) PAGE_MASK;
	reply.rowAlignMask = MINISURF_ROW_ALIGN - 1;
	reply.maxBytesPerRow = MINISURF_MAX_DIMENSION * 16;
	reply.maxWidth = MINISURF_MAX_DIMENSION;
	reply.maxHeight = MINISURF_MAX_DIMENSION;
	reply.reserved = 0;
	reply.version = 1;
	reply.reserved24 = 0;
	memcpy(args->structureOutput, &reply, sizeof(reply));
	args->structureOutputSize = sizeof(reply);
	return kIOReturnSuccess;
}

/*
 * A request that came out of line, copied once (IOFreeData() what this returns). Never parse a mapping of the
 * client's memory: another of its threads can take away the NUL that ends a key, or change a length, after the
 * check. The copy is aligned as well; the parser refuses a buffer that is not.
 */
static uint8_t *
requestCopy(IOMemoryDescriptor * from, size_t * size, IOReturn * error)
{
	uint64_t length = from->getLength();
	uint8_t * data;

	if (length == 0 || length > MINISURF_REQUEST_MAX) {
		*error = kIOReturnBadArgument;
		return NULL;
	}
	data = (uint8_t *) IOMallocData((vm_size_t) length);
	if (data == NULL) {
		*error = kIOReturnNoMemory;
		return NULL;
	}
	*error = from->prepare();
	if (*error == kIOReturnSuccess) {
		if (from->readBytes(0, data, (IOByteCount) length) != length) {
			*error = kIOReturnVMError;
		}
		from->complete();
	}
	if (*error != kIOReturnSuccess) {
		IOFreeData(data, (vm_size_t) length);
		return NULL;
	}
	*size = (size_t) length;
	return data;
}

/* The serialized object in a request, or NULL. */
static OSObject *
unserialize(const uint8_t * data, size_t size)
{
	if (data == NULL || size < 4) {
		return NULL;
	}
	return OSUnserializeXML((const char *) data, size, NULL);
}

IOReturn
IOSurfaceRootUserClient::methodCreate(IOExternalMethodArguments * args)
{
	IOReturn ret;
	uint8_t * copied = NULL;
	const uint8_t * in = (const uint8_t *) args->structureInput;
	size_t inSize = args->structureInputSize;
	OSObject * obj;
	OSDictionary * props;
	MiniIOSurface * s;
	struct minisurf_client_ref * ref;
	uint64_t began = mach_absolute_time();

	/* 22H374 passes one parent-ID scalar even for an ordinary create (0).
	 * A child must alias its parent's storage; never substitute a new,
	 * unrelated allocation while claiming the child operation succeeded. */
	if (args->scalarInputCount != 1) return kIOReturnBadArgument;
	if (args->scalarInput[0] != 0) return kIOReturnUnsupported;

	if (args->structureInputDescriptor != NULL) {
		in = copied = requestCopy(args->structureInputDescriptor, &inSize, &ret);
		if (copied == NULL) {
			return ret;
		}
	}
	obj = unserialize(in, inSize);
	if (copied != NULL) {
		IOFreeData(copied, inSize);
	}
	props = OSDynamicCast(OSDictionary, obj);
	if (props == NULL) {
		OSSafeReleaseNULL(obj);
		return kIOReturnBadArgument;
	}
	s = surfaceCreate(props, &ret);
	if (s == NULL) {
		IOLog("MiniIOSurface: create failed 0x%x: %ux%u format 0x%x alloc %u\n", ret,
		    dictNumber(props, "IOSurfaceWidth", 0), dictNumber(props, "IOSurfaceHeight", 0),
		    dictNumber(props, "IOSurfacePixelFormat", 0), dictNumber(props, "IOSurfaceAllocSize", 0));
		props->release();
		return ret;
	}
	{
		char procname[32] = "?";
		static unsigned keysSaid;

		proc_selfname(procname, sizeof(procname));
		/* what a traced program asks for, key by key (the first few surfaces) */
		if (gSurfaceTraceOf[0] != 0 && strncmp(procname, gSurfaceTraceOf, strlen(gSurfaceTraceOf)) == 0 && keysSaid++ < 6) {
			OSCollectionIterator * keys = OSCollectionIterator::withCollection(props);
			char line[256];
			size_t used = 0;
			OSSymbol * key;

			line[0] = 0;
			while (keys != NULL && (key = OSDynamicCast(OSSymbol, keys->getNextObject())) != NULL && used < sizeof(line)) {
				OSNumber * n = OSDynamicCast(OSNumber, props->getObject(key));

				used += (size_t) snprintf(line + used, sizeof(line) - used, " %s=%lld", key->getCStringNoCopy(),
				    n ? (long long) n->unsigned64BitValue() : -1LL);
			}
			OSSafeReleaseNULL(keys);
			traceLine("MiniIOSurface: %s asks for a surface with%s\n", procname, line);
		}
	}
	props->release();
	{
		char procname[32] = "?";

		proc_selfname(procname, sizeof(procname));
		if (gSurfaceTraceOf[0] != 0 && strncmp(procname, gSurfaceTraceOf, strlen(gSurfaceTraceOf)) != 0) {
			procname[0] = 0;        /* (not one of those asked about: not counted) */
		}
		if (procname[0] != 0 && gSurfaceTraced < gSurfaceTrace + gPongTraceExtra) {
			s->traced = gSurfaceTraceOf[0] != 0;
		}
	}
	if (s->traced || (gSurfaceTraceOf[0] == 0 && gSurfaceTraced < gSurfaceTrace + gPongTraceExtra)) {
		char procname[32] = "?";

		gSurfaceTraced++;
		proc_selfname(procname, sizeof(procname));
		traceLine("MiniIOSurface: %s[%d] created surface %u: %ux%u '%c%c%c%c', %u bytes per row, %u planes, %u bytes\n",
		    procname, proc_selfpid(), s->sid, s->info.width, s->info.height, (int) (s->info.pixelFormat >> 24 & 0xff),
		    (int) (s->info.pixelFormat >> 16 & 0xff), (int) (s->info.pixelFormat >> 8 & 0xff),
		    (int) (s->info.pixelFormat & 0xff), s->info.bytesPerRow, s->info.planeCount, s->info.allocSize);
	}

	IOLockLock(gSurfaceLock);
	ref = addRef(s);
	ret = ref ? returnSurface(ref, false, args) : kIOReturnNoMemory;
	if (ref != NULL && ret != kIOReturnSuccess) {
		dropRef(ref);
	}
	surfaceUnhold(s);                       /* the creator's hold; the client's own is in the ref */
	IOLockUnlock(gSurfaceLock);
	OSAddAtomic64((SInt64) (mach_absolute_time() - began), (SInt64 *) &gSurfaceMaking);
	OSIncrementAtomic(&gSurfacesMade);
	return ret;
}

/* 22H374 IOSurfaceClientWrapClientImage sends this 32-byte layout. Use the
 * same validated, pinned client-memory surface as IOSurfaceCreate(Address),
 * with its actual pixels shared across tasks; no GPU binding is involved. */
IOReturn
IOSurfaceRootUserClient::methodWrapClientImage(IOExternalMethodArguments *args)
{
	struct {
		uint64_t address;
		uint32_t width, height, format, bytesPerElement, bytesPerRow, allocSize;
	} image;
	static_assert(sizeof(image) == 32, "22H374 wrapped image request");
	if (!args->structureInput || args->structureInputSize != sizeof(image))
		return kIOReturnBadArgument;
	memcpy(&image, args->structureInput, sizeof(image));
	if (!image.address || !image.width || !image.height ||
	    image.width > MINISURF_MAX_DIMENSION || image.height > MINISURF_MAX_DIMENSION ||
	    !image.bytesPerElement || image.bytesPerElement > 16 ||
	    image.bytesPerRow < (uint64_t)image.width * image.bytesPerElement ||
	    image.allocSize < (uint64_t)image.bytesPerRow * image.height ||
	    image.allocSize > MINISURF_MAX_ALLOC || image.address > ~0ULL - image.allocSize)
		return kIOReturnBadArgument;
	OSDictionary *props = OSDictionary::withCapacity(7);
	if (!props) return kIOReturnNoMemory;
	const struct { const char *key; uint64_t value; } values[] = {
		{"IOSurfaceAddress", image.address}, {"IOSurfaceWidth", image.width},
		{"IOSurfaceHeight", image.height}, {"IOSurfacePixelFormat", image.format},
		{"IOSurfaceBytesPerElement", image.bytesPerElement},
		{"IOSurfaceBytesPerRow", image.bytesPerRow}, {"IOSurfaceAllocSize", image.allocSize}
	};
	for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
		OSNumber *value = OSNumber::withNumber(values[i].value, 64);
		bool added = value && props->setObject(values[i].key, value);
		OSSafeReleaseNULL(value);
		if (!added) { props->release(); return kIOReturnNoMemory; }
	}
	IOReturn ret;
	MiniIOSurface *surface = surfaceCreate(props, &ret);
	props->release();
	if (!surface) return ret;
	IOLockLock(gSurfaceLock);
	struct minisurf_client_ref *ref = addRef(surface);
	ret = ref ? returnSurface(ref, false, args) : kIOReturnNoMemory;
	if (ref && ret != kIOReturnSuccess) dropRef(ref);
	surfaceUnhold(surface);
	IOLockUnlock(gSurfaceLock);
	return ret;
}

IOReturn
IOSurfaceRootUserClient::methodLookup(IOExternalMethodArguments * args)
{
	IOReturn ret = kIOReturnNotFound;
	uint32_t sid;
	struct minisurf_client_ref * ref;
	bool added = false;

	if (args->scalarInputCount < 1) {
		return kIOReturnBadArgument;
	}
	sid = (uint32_t) args->scalarInput[0];
	IOLockLock(gSurfaceLock);
	ref = findRef(sid, false);
	if (ref == NULL && sid != 0 && sid < MINISURF_TABLE_SIZE && gSurfaceTable[sid] != NULL) {
		ref = addRef(gSurfaceTable[sid]);
		added = ref != NULL;
		if (ref == NULL) {
			ret = kIOReturnNoMemory;
		}
	}
	if (ref != NULL) {
		ret = returnSurface(ref, false, args);
		if (added && ret != kIOReturnSuccess) {
			dropRef(ref);
		}
	}
	IOLockUnlock(gSurfaceLock);
	return ret;
}

IOReturn
IOSurfaceRootUserClient::methodLookupFromPort(IOExternalMethodArguments * args)
{
	IOReturn ret;
	OSObject * obj = NULL;
	IOSurfaceSendRight * right;
	struct minisurf_client_ref * ref;
	bool known;

	if (args->scalarInputCount < 1) {
		return kIOReturnBadArgument;
	}
	ret = copyObjectForPortNameInTask(fTask, (mach_port_name_t) args->scalarInput[0], &obj);
	right = OSDynamicCast(IOSurfaceSendRight, obj);
	if (ret != kIOReturnSuccess || right == NULL || right->surface == NULL) {
		static unsigned said;

		if (said++ < 16) {
			char procname[32] = "?";

			proc_selfname(procname, sizeof(procname));
			traceLine("MiniIOSurface: %s[%d] looked up a surface from port %#llx: %s\n", procname, proc_selfpid(),
			    args->scalarInput[0], ret != kIOReturnSuccess ? "no object behind the port" : obj ? "not a surface's port" :
			    "no surface");
		}
		OSSafeReleaseNULL(obj);
		return kIOReturnBadArgument;
	}
	IOLockLock(gSurfaceLock);
	ref = findRef(right->surface->sid, false);
	known = ref != NULL;
	if (ref == NULL) {
		ref = addRef(right->surface);
	}
	ret = ref ? returnSurface(ref, known, args) : kIOReturnNoMemory;
	if (ref != NULL && !known && ret != kIOReturnSuccess) {
		dropRef(ref);
	}
	IOLockUnlock(gSurfaceLock);
	if (right->surface->traced) {
		char procname[32] = "?";
		uint32_t format = right->surface->info.pixelFormat, nonzero = 0, first = 0, middle = 0;
		const uint8_t * pixels = right->surface->kpixels;
		uint32_t size = right->surface->info.allocSize;

		/* what is in it by now: how many of its bytes are not zero, its first pixel and one in the middle */
		for (uint32_t at = 0; pixels != NULL && at + 4 <= size; at += 64) {
			nonzero += pixels[at] != 0 || pixels[at + 1] != 0 || pixels[at + 2] != 0 || pixels[at + 3] != 0;
		}
		if (pixels != NULL && size >= 8) {
			memcpy(&first, pixels, 4);
			memcpy(&middle, pixels + (size / 2 & ~3u), 4);
		}
		proc_selfname(procname, sizeof(procname));
		traceLine("MiniIOSurface: %s[%d] looked up surface %u (%ux%u '%c%c%c%c') from a port: %#x; of every 64 bytes %u of %u "
		    "begin with a pixel that is not 0, the first %#010x, one in the middle %#010x\n", procname, proc_selfpid(),
		    right->surface->sid, right->surface->info.width, right->surface->info.height, (int) (format >> 24 & 0xff),
		    (int) (format >> 16 & 0xff), (int) (format >> 8 & 0xff), (int) (format & 0xff), ret, nonzero, size / 64, first, middle);
	}
	obj->release();
	return ret;
}

mach_port_name_t
IOSurfaceRootUserClient::makeSendRight(task_t task, MiniIOSurface * s)
{
	IOSurfaceSendRight * right;
	mach_port_name_t name = 0;

	right = OSTypeAlloc(IOSurfaceSendRight);
	if (right == NULL || !right->init()) {
		OSSafeReleaseNULL(right);
		return 0;
	}
	IOLockLock(gSurfaceLock);
	surfaceHold(s);                         /* for as long as the send right exists */
	IOLockUnlock(gSurfaceLock);
	right->surface = s;
	copyPortNameForObjectInTask(task, right, &name);
	right->release();
	return name;
}

mach_port_name_t
MiniIOSurfaceMakeSendRight(task_t task, MiniIOSurface * surface)
{
	return IOSurfaceRootUserClient::makeSendRight(task, surface);
}

IOReturn
IOSurfaceRootUserClient::methodCreatePort(IOExternalMethodArguments * args)
{
	MiniIOSurface * s;
	mach_port_name_t name;

	if (args->scalarInputCount < 1 || args->scalarOutputCount < 1) {
		return kIOReturnBadArgument;
	}
	s = MiniIOSurfaceCopy((uint32_t) args->scalarInput[0]);
	if (s == NULL) {
		return kIOReturnNotFound;
	}
	name = makeSendRight(fTask, s);
	if (s->traced) {
		char procname[32] = "?";

		proc_selfname(procname, sizeof(procname));
		traceLine("MiniIOSurface: %s[%d] made a port for surface %u: %#x\n", procname, proc_selfpid(), s->sid, name);
	}
	MiniIOSurfaceDrop(s);
	args->scalarOutput[0] = name;
	args->scalarOutputCount = 1;
	return name != 0 ? kIOReturnSuccess : kIOReturnNoMemory;
}

/* 22H374 value requests have a 12-byte header; changes return a 4-byte seed. */
static IOReturn
returnSeed(IOExternalMethodArguments * args, uint32_t seed)
{
	if (args->structureOutput != NULL && args->structureOutputSize >= sizeof(seed)) {
		memcpy(args->structureOutput, &seed, sizeof(seed));
		args->structureOutputSize = sizeof(seed);
		return kIOReturnSuccess;
	}
	return kIOReturnNoSpace;
}

IOReturn
IOSurfaceRootUserClient::methodSetValue(IOExternalMethodArguments * args, const uint8_t * in, size_t inSize)
{
	uint32_t sid, seed = 0;
	OSObject * obj;
	OSArray * array;
	struct minisurf_client_ref * ref;
	IOReturn ret = kIOReturnBadArgument;

	if (inSize < MINISURF_VALUE_HEADER + 4 || args->structureOutput == NULL ||
	    args->structureOutputSize < sizeof(seed)) {
		return kIOReturnBadArgument;
	}
	memcpy(&sid, in, sizeof(sid));
	obj = unserialize(in + MINISURF_VALUE_HEADER, inSize - MINISURF_VALUE_HEADER);
	array = OSDynamicCast(OSArray, obj);
	if (array == NULL) {
		OSSafeReleaseNULL(obj);
		return kIOReturnBadArgument;
	}
	IOLockLock(gSurfaceLock);
	ref = findRef(sid, false);
	if (ref == NULL) {
		ret = kIOReturnNotFound;
	} else if (ref->surface->values != NULL) {
		MiniIOSurface * s = ref->surface;
		OSString * key = OSDynamicCast(OSString, array->getObject(1));
		OSDictionary * all = OSDynamicCast(OSDictionary, array->getObject(0));
		OSDictionary * replacement = NULL;

		if (array->getCount() == 2 && key != NULL) {
			replacement = OSDictionary::withDictionary(s->values);
			ret = replacement && replacement->setObject(key, array->getObject(0)) ?
			    kIOReturnSuccess : kIOReturnNoMemory;
		} else if (array->getCount() == 1 && all != NULL) {
			replacement = OSDictionary::withDictionary(s->values);
			ret = replacement && replacement->merge(all) ? kIOReturnSuccess : kIOReturnNoMemory;
		}
		if (ret == kIOReturnSuccess) {
			ret = s->replaceValues(replacement);
			if (ret == kIOReturnSuccess) seed = s->shared()->valuesSeed;
		}
		OSSafeReleaseNULL(replacement);
	}
	IOLockUnlock(gSurfaceLock);
	obj->release();
	return ret == kIOReturnSuccess ? returnSeed(args, seed) : ret;
}

IOReturn
IOSurfaceRootUserClient::methodRemoveValue(IOExternalMethodArguments * args, const uint8_t * in, size_t inSize)
{
	uint32_t sid, seed = 0;
	struct minisurf_client_ref * ref;
	IOReturn ret = kIOReturnNotFound;

	if (inSize < MINISURF_VALUE_HEADER + 1 || in[inSize - 1] != 0 ||
	    args->structureOutput == NULL || args->structureOutputSize < sizeof(seed)) {
		return kIOReturnBadArgument;
	}
	memcpy(&sid, in, sizeof(sid));
	IOLockLock(gSurfaceLock);
	ref = findRef(sid, false);
	if (ref != NULL && ref->surface->values != NULL) {
		MiniIOSurface * s = ref->surface;
		const char * key = (const char *) in + MINISURF_VALUE_HEADER;
		OSDictionary * replacement = OSDictionary::withDictionary(s->values);

		if (replacement == NULL) {
			ret = kIOReturnNoMemory;
		} else {
			if (key[0] == 0) replacement->flushCollection();
			else replacement->removeObject(key);
			ret = s->replaceValues(replacement);
			if (ret == kIOReturnSuccess) seed = s->shared()->valuesSeed;
			replacement->release();
		}
	}
	IOLockUnlock(gSurfaceLock);
	return ret == kIOReturnSuccess ? returnSeed(args, seed) : ret;
}

/* 22H374 reply: reserved word, seed, reserved word, then the serialized value. */
IOReturn
IOSurfaceRootUserClient::methodCopyValue(IOExternalMethodArguments * args, const uint8_t * in, size_t inSize)
{
	uint32_t sid, header[3] = { 0, 0, 0 };
	struct minisurf_client_ref * ref;
	OSSerialize * s = NULL;
	IOReturn ret = kIOReturnNotFound;
	uint32_t length = 0, total;

	if (inSize < MINISURF_VALUE_HEADER + 1 || in[inSize - 1] != 0) {
		return kIOReturnBadArgument;
	}
	memcpy(&sid, in, sizeof(sid));
	IOLockLock(gSurfaceLock);
	ref = findRef(sid, false);
	if (ref != NULL && ref->surface->values != NULL) {
		const char * key = (const char *) in + MINISURF_VALUE_HEADER;
		OSObject * value = key[0] ? ref->surface->values->getObject(key) : ref->surface->values;

		header[1] = ref->surface->shared()->valuesSeed;
		ret = kIOReturnSuccess;
		if (value != NULL) {
			s = OSSerialize::binaryWithCapacity(4096);
			if (s == NULL || !value->serialize(s)) {
				ret = kIOReturnNoMemory;
			} else if (s->getLength() > UINT32_MAX - sizeof(header)) {
				ret = kIOReturnNoSpace;
			} else {
				length = s->getLength();
			}
		}
	}
	IOLockUnlock(gSurfaceLock);

	total = (uint32_t) sizeof(header) + length;
	if (ret == kIOReturnSuccess) {
		if (args->structureOutputDescriptor != NULL) {
			IOMemoryDescriptor * out = args->structureOutputDescriptor;

			if (out->getLength() < total) {
				ret = kIOReturnNoSpace;
			} else if ((ret = out->prepare()) == kIOReturnSuccess) {
				if (out->writeBytes(0, header, sizeof(header)) != sizeof(header) ||
				    (length != 0 && out->writeBytes(sizeof(header), s->text(), length) != length)) {
					ret = kIOReturnVMError;
				}
				IOReturn completed = out->complete();
				if (ret == kIOReturnSuccess) {
					ret = completed;
				}
				if (ret == kIOReturnSuccess) {
					args->structureOutputDescriptorSize = total;
				}
			}
		} else if (args->structureOutput == NULL || args->structureOutputSize < total) {
			ret = kIOReturnNoSpace;
		} else {
			memcpy(args->structureOutput, header, sizeof(header));
			if (length != 0) {
				memcpy((uint8_t *) args->structureOutput + sizeof(header), s->text(), length);
			}
			args->structureOutputSize = total;
		}
	}
	OSSafeReleaseNULL(s);
	return ret;
}

/*
 * Colour space, transfer function and the like: a fixed structure kept in the shared page.
 * The request: the structure, its size, a mask of the fields that changed, the surface number.
 */
IOReturn
IOSurfaceRootUserClient::methodSetBulkAttachments(const uint8_t * in, size_t inSize)
{
	const struct minisurf_attachment_abi * abi = minisurfAttachmentAbi();
	uint64_t size, mask;
	uint32_t sid;
	struct minisurf_client_ref * ref;
	IOReturn ret = kIOReturnNotFound;

	/* Only the request of the user space that runs: in another one, colour metadata would be read as size and ID. */
	if (inSize != abi->request) {
		static bool said;

		if (!said) {
			said = true;
			IOLog("MiniIOSurface: attachment request of %#lx bytes refused, this user space sends %#x\n",
			    (unsigned long) inSize, abi->request);
		}
		return kIOReturnBadArgument;
	}
	memcpy(&size, in + abi->request - 0x18, sizeof(size));
	memcpy(&mask, in + abi->request - 0x10, sizeof(mask));
	memcpy(&sid, in + abi->request - 0x08, sizeof(sid));
	if (size > abi->bytes || (mask >> abi->fields) != 0) {
		return kIOReturnBadArgument;
	}
	for (unsigned i = 0; i < abi->fields; i++) {
		if ((mask & (1ULL << i)) && kSurfaceAttachmentFields[i].to > size) {
			return kIOReturnBadArgument;
		}
	}
	IOLockLock(gSurfaceLock);
	ref = findRef(sid, false);
	if (ref != NULL) {
		uint8_t * attachments = ref->surface->attachments();

		for (unsigned i = 0; i < abi->fields; i++) {
			if (mask & (1ULL << i)) {
				const auto & field = kSurfaceAttachmentFields[i];
				memcpy(attachments + field.from, in + field.from, field.to - field.from);
			}
		}
		ret = kIOReturnSuccess;
	}
	IOLockUnlock(gSurfaceLock);
	return ret;
}

IOReturn
IOSurfaceRootUserClient::methodSetCoreVideoBridgedKeys(const uint8_t * in, size_t inSize)
{
	if (inSize < MINISURF_VALUE_HEADER + 4) return kIOReturnBadArgument;
	OSObject * object = unserialize(in + MINISURF_VALUE_HEADER, inSize - MINISURF_VALUE_HEADER);
	OSArray * keys = OSDynamicCast(OSArray, object);
	if (keys == NULL) {
		OSSafeReleaseNULL(object);
		return kIOReturnBadArgument;
	}
	for (unsigned i = 0; i < keys->getCount(); i++) {
		if (OSDynamicCast(OSString, keys->getObject(i)) == NULL) {
			object->release();
			return kIOReturnBadArgument;
		}
	}
	IOLockLock(gSurfaceLock);
	OSArray * previous = fCoreVideoKeys;
	fCoreVideoKeys = keys; /* transfer the parsed object's reference */
	IOLockUnlock(gSurfaceLock);
	OSSafeReleaseNULL(previous);
	return kIOReturnSuccess;
}

/* Pong extension. A genuine IOSurface send right in the caller's task
 * authorizes the handoff. No numeric surface ID is treated as ownership.
 * Each connection retains its pending surfaces; a dead producer poisons its
 * incomplete frame rather than inventing GPU completion. */
void IOSurfaceRootUserClient::abandonGpuHolds(void)
{
    for(auto &hold:fGpuHolds)if(hold.surface) {
        auto *surface=hold.surface;
        surface->gpuFailed=true;surface->gpuWriters-=hold.writers;
        hold={};IOLockWakeup(gSurfaceLock,surface,false);surfaceUnhold(surface);
    }
}
IOReturn IOSurfaceRootUserClient::gpuHandoff(IOExternalMethodArguments *args)
{
    if(args->scalarInputCount!=3 || args->scalarInput[0]>UINT32_MAX || args->scalarOutputCount ||
       args->structureInputSize || args->structureOutputSize ||
       args->scalarInput[1]>1 || args->scalarInput[2]>1)return kIOReturnBadArgument;
    OSObject *object=nullptr;
    IOReturn result=copyObjectForPortNameInTask(fTask,(mach_port_name_t)args->scalarInput[0],&object);
    auto *right=OSDynamicCast(IOSurfaceSendRight,object);
    if(result || !right || !right->surface){OSSafeReleaseNULL(object);return kIOReturnNotPermitted;}
    auto *surface=right->surface;
    IOLockLock(gSurfaceLock);
    if(args->scalarInput[1]==0) {
        if(surface->displayReaders)result=kIOReturnBusy;
        {   /* z97, SM-T970: boot argument pong_surf_order_ms (0 = off, the default; at most 250) makes a GPU begin wait for
             * other clients' in-flight GPU jobs on this surface, the implicit order a stock GPU driver gives. Test of the
             * black WebKit tiles when both WebKit's GPU process and backboardd render with Metal (work/gpu_stage_d). With
             * it on, a failed job spoils only its own frame (gpuFailed is cleared) instead of the surface for good. */
            static int orderMs=-1;
            if(orderMs<0){uint32_t v=0;(void)PE_parse_boot_argn("pong_surf_order_ms",&v,sizeof(v));orderMs=v>250?250:(int)v;}
            if(!result && orderMs>0) {
                uint64_t deadline;clock_interval_to_deadline((uint32_t)orderMs,kMillisecondScale,&deadline);
                for(;;) {
                    uint32_t mine=0;for(unsigned i=0;i<256;i++)if(fGpuHolds[i].surface==surface){mine=fGpuHolds[i].writers;break;}
                    if(surface->gpuWriters<=mine || surface->displayReaders)break;
                    if(IOLockSleepDeadline(gSurfaceLock,surface,deadline,THREAD_ABORTSAFE)!=THREAD_AWAKENED)break;
                }
                if(surface->displayReaders)result=kIOReturnBusy;
                if(!result)surface->gpuFailed=false;
            }
        }
        if(!result && surface->gpuFailed)result=kIOReturnNotReady;
        if(!result) {
            unsigned slot=256,empty=256;
            for(unsigned i=0;i<256;i++) {
                if(fGpuHolds[i].surface==surface){slot=i;break;}
                if(!fGpuHolds[i].surface)empty=i;
            }
            if(slot==256)slot=empty;
            if(slot==256 || surface->gpuWriters==UINT32_MAX)result=kIOReturnNoResources;
            else {
                auto &hold=fGpuHolds[slot];
                if(!hold.surface){surfaceHold(surface);hold.surface=surface;}
                ++hold.writers;++surface->gpuWriters;
            }
        }
    } else {
        unsigned i=0;for(;i<256;i++)if(fGpuHolds[i].surface==surface)break;
        if(i==256 || !fGpuHolds[i].writers)result=kIOReturnBadArgument;
        else {
            if(args->scalarInput[2])surface->gpuFailed=true;
            --surface->gpuWriters;
            if(!--fGpuHolds[i].writers){fGpuHolds[i]={};surfaceUnhold(surface);}
            IOLockWakeup(gSurfaceLock,surface,false);
        }
    }
    IOLockUnlock(gSurfaceLock);object->release();return result;
}

IOReturn
IOSurfaceRootUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	IOReturn ret = pongExternalMethod(selector, args, dispatch, target, reference);
	uint32_t slot = selector < 63 ? selector : 63;

	gPongSurfCalls[slot]++;
	if (ret != kIOReturnSuccess) {
		char procname[24], line[96];

		gPongSurfFails[slot]++;
		proc_selfname(procname, sizeof(procname));
		snprintf(line, sizeof(line), "%s[%d] selector %u failed: %#x", procname, proc_selfpid(), selector, ret);
		pongSurfKeep(line);
	}
	return ret;
}

IOReturn
IOSurfaceRootUserClient::pongExternalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	const uint8_t * in = (const uint8_t *) args->structureInput;
	size_t inSize = args->structureInputSize;
	uint8_t * copied = NULL;
	struct minisurf_client_ref * ref;
	IOReturn ret;

	if(selector==0x504f4701u)return gpuHandoff(args);
	switch (selector) {
	case kSurfaceMethodInit:
		return methodInit(args);
	case kSurfaceMethodCreate:
		return methodCreate(args);
	case kSurfaceMethodWrapClientImage:
		return methodWrapClientImage(args);
	case kSurfaceMethodLookup:
		return methodLookup(args);
	case kSurfaceMethodLookupFromPort:
		return methodLookupFromPort(args);
	case kSurfaceMethodCreatePort:
		return methodCreatePort(args);

	case kSurfaceMethodSetValue:
	case kSurfaceMethodCopyValue:
	case kSurfaceMethodRemoveValue:
	case kSurfaceMethodSetBulkAttachments:
	case kSurfaceMethodSetCoreVideoBridgedKeys:
		if (args->structureInputDescriptor != NULL) {
			in = copied = requestCopy(args->structureInputDescriptor, &inSize, &ret);
			if (copied == NULL) {
				return ret;
			}
		}
		if (in == NULL) {
			ret = kIOReturnBadArgument;
		} else if (selector == kSurfaceMethodSetValue) {
			ret = methodSetValue(args, in, inSize);
		} else if (selector == kSurfaceMethodCopyValue) {
			ret = methodCopyValue(args, in, inSize);
		} else if (selector == kSurfaceMethodRemoveValue) {
			ret = methodRemoveValue(args, in, inSize);
		} else if (selector == kSurfaceMethodSetCoreVideoBridgedKeys) {
			ret = methodSetCoreVideoBridgedKeys(in, inSize);
		} else {
			ret = methodSetBulkAttachments(in, inSize);
		}
		if (copied != NULL) {
			IOFreeData(copied, inSize);
		}
		return ret;

	case kSurfaceMethodSetPurgeable:                /* in: surface, new state; out: old state */
		if (args->scalarInputCount < 2) {
			return kIOReturnBadArgument;
		}
		ret = kIOReturnNotFound;
		IOLockLock(gSurfaceLock);
		ref = findRef((uint32_t) args->scalarInput[0], false);
		if (ref != NULL) {
			if (args->scalarOutputCount >= 1) {
				args->scalarOutput[0] = ref->surface->purgeable;
				args->scalarOutputCount = 1;
			}
			if (args->scalarInput[1] != 3) {        /* 3 = keep current */
				ref->surface->purgeable = (uint32_t) args->scalarInput[1];
			}
			ret = kIOReturnSuccess;
		}
		IOLockUnlock(gSurfaceLock);
		return ret;

	case kSurfaceMethodBindAccel:                   /* in: surface, accelerator, sub-id */
		if (args->scalarInputCount < 3) {
			return kIOReturnBadArgument;
		}
		IOLockLock(gSurfaceLock);
		ref = findRef((uint32_t) args->scalarInput[0], false);
		if (ref != NULL) {
			ref->surface->shared()->accelID = (uint16_t) args->scalarInput[1];
			ref->surface->shared()->accelSubID = (uint16_t) args->scalarInput[2];
		}
		IOLockUnlock(gSurfaceLock);
		return ref ? kIOReturnSuccess : kIOReturnNotFound;

	case kSurfaceMethodSetYCbCrMatrix:              /* in: surface, matrix */
		if (args->scalarInputCount != 2 || args->scalarInput[1] > UINT8_MAX) {
			return kIOReturnBadArgument;
		}
		IOLockLock(gSurfaceLock);
		ref = findRef((uint32_t) args->scalarInput[0], false);
		if (ref != NULL) {
			ref->surface->attachments()[MINISURF_ATTACHMENT_YCBCR] = (uint8_t) args->scalarInput[1];
		}
		IOLockUnlock(gSurfaceLock);
		return ref ? kIOReturnSuccess : kIOReturnNotFound;

	case kSurfaceMethodSetIndexedTimestamp:
		if (args->scalarInputCount != 3 || args->scalarInput[1] >= 5) {
			return kIOReturnBadArgument;
		}
		IOLockLock(gSurfaceLock);
		ref = findRef((uint32_t) args->scalarInput[0], false);
		if (ref != NULL) {
			ref->surface->aux()->timestamps[args->scalarInput[1]] = args->scalarInput[2];
		}
		IOLockUnlock(gSurfaceLock);
		return ref ? kIOReturnSuccess : kIOReturnNotFound;

	case kSurfaceMethodDetachModeCode:
		if (args->scalarInputCount != 4) {
			return kIOReturnBadArgument;
		}
		IOLockLock(gSurfaceLock);
		ref = findRef((uint32_t) args->scalarInput[0], false);
		if (ref != NULL) {
			struct minisurf_aux * aux = ref->surface->aux();
			uint64_t mask = args->scalarInput[1];
			aux->detachModeCode = (aux->detachModeCode & ~mask) | (args->scalarInput[2] & mask);
			if (args->scalarInput[3] != 0) {
				aux->timestamps[2] = args->scalarInput[3];
			}
		}
		IOLockUnlock(gSurfaceLock);
		return ref ? kIOReturnSuccess : kIOReturnNotFound;

	case kSurfaceMethodQueryTransactionList:
		/*
		 * In: surface, user buffer, its entries, filter, prune; out: entries written, on the list, matching.
		 * QuartzCore asks for each surface it is handed. No list ever has an entry, because trap 11 and selector 57,
		 * the ways onto one, are refused: so say that, where an error has IOSurface.framework log a fault each time.
		 */
		if (!pong_user_is_27()) {
			break;
		}
		if (args->scalarInputCount != 5 || args->scalarOutputCount != 3) {
			return kIOReturnBadArgument;
		}
		IOLockLock(gSurfaceLock);
		ref = findRef((uint32_t) args->scalarInput[0], false);
		IOLockUnlock(gSurfaceLock);
		if (ref == NULL) {
			return kIOReturnBadArgument;
		}
		bzero(args->scalarOutput, 3 * sizeof(args->scalarOutput[0]));
		return kIOReturnSuccess;

	case kSurfaceMethodLog:
		/* Diagnostics have no state-changing completion to acknowledge. */
		if (args->scalarOutputCount != 0) {
			bzero(args->scalarOutput, args->scalarOutputCount * sizeof(args->scalarOutput[0]));
		}
		return kIOReturnSuccess;

	default:
		/* In particular, selector 24 is an event/serialized-value request,
		 * not the indexed timestamp setter (33). Do not claim ownership
		 * transfers or asynchronous timestamp events completed when this
		 * CPU backend has no implementation for them. */
		break;
	}

	if (selector < 128 && !(gSurfaceLogged[selector / 64] & (1ULL << (selector % 64)))) {
		gSurfaceLogged[selector / 64] |= 1ULL << (selector % 64);
		IOLog("MiniIOSurface: selector %u not implemented (scalars %u in, %u out; structure %u in, %u out)\n", selector,
		    args->scalarInputCount, args->scalarOutputCount, args->structureInputSize, args->structureOutputSize);
	}
	return kIOReturnUnsupported;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

IOExternalTrap *
IOSurfaceRootUserClient::getTargetAndTrapForIndex(IOService ** targetP, UInt32 index)
{
	/* XNU calls a trap it is given no function for a success, so the ones 24C101 added have to be refused by one. */
	if (index >= (pong_user_is_27() ? kSurfaceTrapCount : kSurfaceTrapCount18) || fTraps[index].func == NULL) {
		return NULL;
	}
	*targetP = this;
	return &fTraps[index];
}

IOReturn
IOSurfaceRootUserClient::useCountCommon(uint32_t sid, uint32_t category, int delta)
{
	struct minisurf_client_ref * ref;
	IOReturn ret = kIOReturnNotFound;

	if (category > 1) {
		return kIOReturnBadArgument;
	}
	IOLockLock(gSurfaceLock);
	ref = findRef(sid, false);
	if (ref != NULL) {
		MiniIOSurface * s = ref->surface;

		if (delta > 0 && (ref->use[category] == UINT32_MAX || s->useCount[category] == UINT32_MAX)) {
			IOLockUnlock(gSurfaceLock);
			return kIOReturnNoResources;
		}
		if (delta > 0 || ref->use[category] != 0) {
			ref->use[category] += delta;
			s->useCount[category] += delta;
			s->shared()->useCount = (uint64_t) s->useCount[1] << 32 | s->useCount[0];
		}
		ret = kIOReturnSuccess;
	}
	IOLockUnlock(gSurfaceLock);
	return ret;
}

/*
 * Traps 10 to 12: nothing here keeps events or transaction lists. IOSurface.framework passes the error on;
 * a success would leave somebody waiting for an event that never comes. All but 12 take the port of an
 * IOSurfaceSharedEvent, which this driver does not make either; 12 has no caller in the 24C101 frameworks.
 * If 11 is ever implemented, kSurfaceMethodQueryTransactionList has to return what it appended.
 */
IOReturn
IOSurfaceRootUserClient::trapUnsupported(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6)
{
	static bool said;

	if (!said) {
		said = true;
		IOLog("MiniIOSurface: surface events and transaction lists (traps 10 to 12) are not implemented\n");
	}
	return kIOReturnUnsupported;
}

IOReturn
IOSurfaceRootUserClient::trapRemoveBulkAttachments(void * p1, void * p2, void *, void *, void *, void *)
{
	const struct minisurf_attachment_abi * abi = minisurfAttachmentAbi();
	uint64_t mask = (uintptr_t) p2;
	if ((mask >> abi->fields) != 0) return kIOReturnBadArgument;
	IOLockLock(gSurfaceLock);
	struct minisurf_client_ref * ref = findRef((uint32_t) (uintptr_t) p1, false);
	if (ref != NULL) {
		uint8_t * attachments = ref->surface->attachments();
		for (unsigned i = 0; i < abi->fields; i++) {
			if (mask & (1ULL << i)) {
				const auto & field = kSurfaceAttachmentFields[i];
				bzero(attachments + field.from, field.to - field.from);
			}
		}
	}
	IOLockUnlock(gSurfaceLock);
	return ref ? kIOReturnSuccess : kIOReturnNotFound;
}

IOReturn
IOSurfaceRootUserClient::trapRemoveCoreVideoBridgedValues(void * p1, void * p2, void *, void *, void *, void *)
{
	IOReturn ret = kIOReturnNotFound;
	uint32_t seed = 0;
	IOLockLock(gSurfaceLock);
	struct minisurf_client_ref * ref = findRef((uint32_t) (uintptr_t) p1, false);
	if (ref != NULL) {
		MiniIOSurface * s = ref->surface;
		OSDictionary * replacement = OSDictionary::withDictionary(s->values);
		ret = kIOReturnNoMemory;
		if (replacement != NULL) {
			for (unsigned i = 0; fCoreVideoKeys != NULL && i < fCoreVideoKeys->getCount(); i++) {
				replacement->removeObject(OSDynamicCast(OSString, fCoreVideoKeys->getObject(i)));
			}
			ret = s->replaceValues(replacement);
			replacement->release();
			if (ret == kIOReturnSuccess) {
				bzero(s->attachments(), minisurfAttachmentAbi()->bytes);
				seed = s->shared()->valuesSeed;
			}
		}
	}
	IOLockUnlock(gSurfaceLock);
	if (ret == kIOReturnSuccess && p2 != NULL &&
	    copyout(&seed, (user_addr_t) (uintptr_t) p2, sizeof(seed)) != 0) return kIOReturnVMError;
	return ret;
}

IOReturn
IOSurfaceRootUserClient::trapIncrementUseCount(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6)
{
	return useCountCommon((uint32_t) (uintptr_t) p1, (uint32_t) (uintptr_t) p2, 1);
}

IOReturn
IOSurfaceRootUserClient::trapDecrementUseCount(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6)
{
	return useCountCommon((uint32_t) (uintptr_t) p1, (uint32_t) (uintptr_t) p2, -1);
}

/*
 * Lock and unlock do not exclude anybody: the memory is shared and always mapped.
 * What matters is the seed, which tells readers that the pixels may have changed.
 */
IOReturn
IOSurfaceRootUserClient::lockCommon(uint32_t sid, uint32_t options, user_addr_t seedOut)
{
	struct minisurf_client_ref * ref;
	uint32_t seed = 0;

	IOLockLock(gSurfaceLock);
	ref = findRef(sid, false);
	if (ref != NULL) {
		struct minisurf_shared * sh = ref->surface->shared();

		if (!(options & kSurfaceLockReadOnly)) {
			sh->seed++;
		}
		seed = sh->seed;
	}
	IOLockUnlock(gSurfaceLock);
	if (ref == NULL) {
		return kIOReturnNotFound;
	}
	if (seedOut != 0) {
		if (copyout(&seed, seedOut, sizeof(seed)) != 0) {
			return kIOReturnVMError;
		}
	}
	return kIOReturnSuccess;
}

IOReturn
IOSurfaceRootUserClient::trapLock(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6)
{
	return lockCommon((uint32_t) (uintptr_t) p1, (uint32_t) (uintptr_t) p2, (user_addr_t) (uintptr_t) p3);
}

IOReturn
IOSurfaceRootUserClient::trapUnlock(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6)
{
	return lockCommon((uint32_t) (uintptr_t) p1, (uint32_t) (uintptr_t) p2, (user_addr_t) (uintptr_t) p3);
}

/*
 * A client drops a surface in two steps: "detach" while it still holds its own lock, and
 * "release" after it. A lookup of the same surface in between must make a fresh view.
 */
IOReturn
IOSurfaceRootUserClient::trapDetach(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6)
{
	struct minisurf_client_ref * ref;

	IOLockLock(gSurfaceLock);
	ref = findRef((uint32_t) (uintptr_t) p1, false);
	if (ref != NULL) {
		ref->detached = true;
	}
	IOLockUnlock(gSurfaceLock);
	return kIOReturnSuccess;
}

IOReturn
IOSurfaceRootUserClient::trapRelease(void * p1, void * p2, void * p3, void * p4, void * p5, void * p6)
{
	struct minisurf_client_ref * ref;
	uint32_t sid = (uint32_t) (uintptr_t) p1;

	IOLockLock(gSurfaceLock);
	ref = findRef(sid, true);
	if (ref == NULL) {
		ref = findRef(sid, false);
	}
	if (ref != NULL) {
		dropRef(ref);
	}
	IOLockUnlock(gSurfaceLock);
	return ref ? kIOReturnSuccess : kIOReturnNotFound;
}

/* The Metal frontend brackets actual submissions with authorized send
 * rights. Reading starts only after those GPU jobs and cache acquisition
 * completed; subsequent writers wait until the display finishes copying. */
bool MiniIOSurfaceDrawn(MiniIOSurface *surface,uint64_t milliseconds)
{
    if(!surface)return false;
    uint64_t deadline;clock_interval_to_deadline((uint32_t)(milliseconds>1000?1000:milliseconds),kMillisecondScale,&deadline);
    IOLockLock(gSurfaceLock);
    while(surface->gpuWriters && !surface->gpuFailed) {
        if(IOLockSleepDeadline(gSurfaceLock,surface,deadline,THREAD_ABORTSAFE)!=THREAD_AWAKENED) {
            IOLockUnlock(gSurfaceLock);return false;
        }
    }
    const bool ready=!surface->gpuFailed && !surface->drawn;
    if(ready)++surface->displayReaders;
    IOLockUnlock(gSurfaceLock);return ready;
}
void MiniIOSurfaceDisplayDone(MiniIOSurface *surface)
{
    IOLockLock(gSurfaceLock);
    if(surface->displayReaders)--surface->displayReaders;
    IOLockWakeup(gSurfaceLock,surface,false);IOLockUnlock(gSurfaceLock);
}

extern "C" void
native_pong_ui_services_start(void)
{
	uint32_t keybag = 0;
	if (PE_parse_boot_argn("pong_software_keybag", &keybag, sizeof(keybag)) && keybag) {
		MiniAppleKeyStoreStart();
	}
	uint32_t enable = 0;
	if (!PE_parse_boot_argn("pong_display", &enable, sizeof(enable)) || !enable) {
		return;
	}
	IOService * provider = IOService::getPlatform();
	if (provider == NULL) {
		IOLog("Pong UI: no platform provider; native display startup skipped\n");
		return;
	}
	if (!MiniIOSurfaceStart(provider)) {
		IOLog("Pong UI: IOSurface startup failed; framebuffer skipped\n");
		return;
	}
	MiniIOMobileFramebufferStart(provider);
}

#endif /* Pong development IOSurface */

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/*
 * SM-T970 USB: `surfstat`, `surflog [n]`, `surftrace NAME N` (bsd/dev/pong_usb_ctl.c). Safari's page and the widgets are drawn
 * by other processes into surfaces the window server shows; this says which calls fail and what the trace saw.
 */
extern "C" int pong_surf_usb(char * reply, size_t cap, const char * cmd);

extern "C" int
pong_surf_usb(char * reply, size_t cap, const char * cmd)
{
	size_t o = 0;

	if (strncmp(cmd, "surftrace ", 10) == 0) {
		const char * a = cmd + 10;
		size_t n = 0;
		uint32_t count = 0;

		while (a[n] != 0 && a[n] != ' ' && n + 1 < sizeof(gSurfaceTraceOf)) {
			n++;
		}
		IOLockLock(gSurfaceLock);
		memcpy(gSurfaceTraceOf, a, n);
		gSurfaceTraceOf[n] = 0;
		for (a += n; *a == ' '; a++) {
		}
		for (; *a >= '0' && *a <= '9' && count < 100000; a++) {
			count = count * 10 + (uint32_t)(*a - '0');
		}
		gPongTraceExtra = gSurfaceTraced + (count ? count : 24) - gSurfaceTrace;
		IOLockUnlock(gSurfaceLock);
		snprintf(reply, cap, "surftrace: of '%s', %u more surfaces\n", gSurfaceTraceOf, count ? count : 24);
		return 0;
	}
	if (strncmp(cmd, "surflog", 7) == 0) {
		uint32_t total = (uint32_t) gPongSurfLogN, from = 0, k;
		const char * a = cmd + 7;

		while (*a == ' ') {
			a++;
		}
		for (; *a >= '0' && *a <= '9' && from < 100000; a++) {
			from = from * 10 + (uint32_t)(*a - '0');
		}
		o = (size_t) snprintf(reply, cap, "surflog: %u from %u:", total, from);
		for (k = from; k < total && k < PONG_SURF_LINES; k++) {
			const char * line = gPongSurfLog[(total - 1 - k) % PONG_SURF_LINES];
			size_t len = strnlen(line, sizeof(gPongSurfLog[0]));

			while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
				len--;
			}
			if (o + len + 16 >= cap) {
				break;
			}
			memcpy(reply + o, " | ", 3);
			memcpy(reply + o + 3, line, len);
			o += 3 + len;
		}
		snprintf(reply + o, cap - o, k < total && k < PONG_SURF_LINES ? " | next %u\n" : " | end\n", k);
		return 0;
	}
	o = (size_t) snprintf(reply, cap, "surfstat: %u surfaces, %llu KB; calls (selector calls/failed):", gSurfaceCount,
	    (unsigned long long)(gSurfaceBytes >> 10));
	for (uint32_t i = 0; i < 64 && o + 24 < cap; i++) {
		if (gPongSurfCalls[i] != 0) {
			o += (size_t) snprintf(reply + o, cap - o, " %u:%u/%u", i, gPongSurfCalls[i], gPongSurfFails[i]);
		}
	}
	snprintf(reply + o, cap - o, "; trace of '%s', %u traced\n", gSurfaceTraceOf, gSurfaceTraced);
	return 0;
}
