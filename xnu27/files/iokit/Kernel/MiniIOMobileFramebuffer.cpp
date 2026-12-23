/*
 * MiniIOMobileFramebuffer: a stand-in for Apple's display driver family, as seen by
 * IOMobileFramebuffer.framework (and through it by CoreAnimation's window server).
 *
 * The display is the framebuffer the boot loader left us (the one the kernel's text console
 * draws on). There is no hardware behind it that we drive: a "swap" copies the pixels of the
 * surfaces of its layers into that memory, and "vsync" is a timer.
 *
 * The protocol (selectors and the layout of the swap request) was worked out from the
 * 22H374 user-space interface, and compared with that of 24C101 (iPadOS 27.3.1): where the two
 * differ, the size of a request says which one it is. Everything not implemented is logged once.
 */

#include <pexpert/arm64/board_config.h>
#if defined(PONG) && (DEVELOPMENT || DEBUG) && !SECURE_KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <kern/thread_call.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <IOKit/IOKitServer.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/proc.h>

extern "C" {
#include <console/video_console.h>
extern struct vc_info vinfo;            /* the boot framebuffer, as the text console knows it */
}

#include <IOKit/IOBufferMemoryDescriptor.h>

#include "MiniIOSurface.h"

#if XNU_PONG_ADRENO_PLATFORM
extern "C" void pong_scanout_initialize(uint64_t,size_t,uint32_t,uint32_t,uint32_t);
extern "C" int pong_scanout_frame(IOMemoryDescriptor *,size_t,uint32_t,uint32_t,uint32_t);
extern "C" void native_gpu_trace_record(uint32_t,uint32_t,const uint64_t *,uint32_t);
static void pongDisplayTrace(uint32_t event,uint64_t id,uint64_t phase,uint64_t surface,uint64_t a=0,uint64_t b=0,uint64_t c=0) {
 const uint64_t values[]={id,phase,surface,a,b,c};native_gpu_trace_record(event,0,values,6);
}

extern "C" bool pong_scanout_quarantined(void);
extern "C" void pong_scanout_idle(void);
#endif
#if XNU_PONG_BACKLIGHT
extern "C" void pong_backlight_start(IOService *display);
#endif
extern "C" void pong_backlight_t970_start(IOService *display);
extern "C" void pong_panel_power_request(uint64_t state);       /* bsd/dev/pong_backlight_t970.c */
extern "C" int pong_panel_is_off(void);
extern "C" int pong_mmio_quiet;
/* z154 hangwatch (bsd/dev/pong_hangwatch.c): when the last swap came and from which process; the watch starts at the first. */
extern "C" {volatile uint64_t pong_swap_last;volatile int pong_swap_pid;void pong_hangwatch_start(void);}


/* Framebuffer user-client selectors checked against the 22H374 framework. */
enum {
	kFBMethodGetLayerDefaultSurface = 3,
	kFBMethodSwapBegin              = 4,
	kFBMethodSwapEnd                = 5,
	kFBMethodSwapWait               = 6,
	kFBMethodGetID                  = 7,
	kFBMethodGetDisplaySize         = 8,
	kFBMethodRequestPowerChange     = 12,
	kFBMethodSwapSignal             = 20,
	kFBMethodSetDisplayDevice       = 22,
	kFBMethodSetDigitalOutMode      = 23,           /* in: colour, timing identifier */
	kFBMethodSetWhiteOnBlackMode    = 19,           /* (19, 51, 54, 55: _kern_* / IOMobileFramebuffer* of 22H374, z116) */
	kFBMethodGetDigitalOutState     = 25,
	kFBMethodGetDotPitch            = 28,
	kFBMethodGetDisplayArea         = 29,
	kFBMethodEnableDisableVideoPowerSavings = 33,   /* (was taken for SetColorRemapMode, which is 51 in 22H374) */
	kFBMethodSetColorRemapMode      = 51,
	kFBMethodSwapCancel             = 52,
	kFBMethodGetMatrix              = 54,           /* in: scope; out: 9 doubles */
	kFBMethodSetMatrix              = 55,           /* in: scope, 9 doubles (row major) */
	kFBMethodGetColorRemapMode      = 57,
	kFBMethodNotifications          = 72,
	kFBMethodChangeFrameInfo        = 73,
	kFBMethodSupportedFrameInfo     = 74,
	kFBMethodGetCurrentAbsoluteTime = 77,
	kFBMethodGetBlock               = 79,
	kFBMethodSwapCancelAll          = 81,
	kFBMethodGetProtectionOptions   = 82,
};

/* 22H374 _kern_SwapEnd sends 0x514 bytes from client+0x18. SwapBegin
 * writes the ID at client+0xb0; SwapSetLayer writes surface IDs at +0xb4,
 * rects at +0xc4/+0x124, and masks at +0x164/+0x168. Four layers remain.
 */
#define SWAP_SIZE               0x514
#define SWAP_ID                 0x98
#define SWAP_SURFACE(layer)     (0x9c + 4 * (layer))    /* surface number, 0 = none */
#define SWAP_SOURCE(layer)      (0xac + 16 * (layer))   /* x, y, width, height in the surface */
#define SWAP_ENABLED(layer)     (0xec + 4 * (layer))
#define SWAP_DEST(layer)        (0x10c + 16 * (layer))  /* x, y, width, height on the display */
#define SWAP_LAYERS_SET         0x14c                   /* bit per layer given in this swap */
#define SWAP_LAYERS_CLEARED     0x150
#define SWAP_LAYERS             4

/*
 * 24C101 sends 0x830 bytes. It put 0x40 bytes in before the ID, and everything from the ID to the
 * transforms (0x15c, here 0x19c) moved by just that, four layers still: its request is read with
 * the offsets above from 0x40 bytes on. What comes after the transforms moved by other amounts --
 * nothing here reads it. Any other size is a format nobody looked at: refused.
 */
#define SWAP_SIZE_27            0x830
#define SWAP_SHIFT_27           0x40
static_assert(SWAP_SHIFT_27 + SWAP_SIZE <= SWAP_SIZE_27, "a shifted 27 request holds a whole SWAP_SIZE");

/* Where the offsets above count from in a swap request of this size; -1: not a size we know. */
static inline int
swapShift(uint32_t size)
{
	return size == SWAP_SIZE ? 0 : size == SWAP_SIZE_27 ? SWAP_SHIFT_27 : -1;
}

/*
 * The current mode is block 0x40 of 22H374 and 0x41 of 24C101, 0x2c bytes both times. (The blocks
 * after it moved as well: 0x48 and 0x4a are 0x4a and 0x4c in 24C101.)
 */
#define BLOCK_MODE              0x40
#define BLOCK_MODE_27           0x41
#define BLOCK_MODE_SIZE         0x2c

/*
 * A request of a size nobody looked at, refused: said once for every size, and for eight of them at
 * most -- whoever sends sizes in turn does not fill the log.
 */
static void
refusedSize(uint32_t selector, uint32_t size)
{
	static volatile UInt32 seen[8];
	const UInt32 key = selector << 16 | (size & 0xffff);    /* (never 0: no selector here is) */

	for (unsigned i = 0; i < sizeof(seen) / sizeof(seen[0]); i++) {
		if (seen[i] == 0 && OSCompareAndSwap(0, key, &seen[i])) {
			IOLog("MiniIOMobileFramebuffer: selector %u with a structure of %u bytes: size not known, refused\n", selector, size);
			return;
		}
		if (seen[i] == key) {
			return;
		}
	}
}

/* 22H374 has the notification types 0 to 6, 24C101 0 to 11; the refresh is 5 in both, and the only
 * one ever sent. (7, buffers released, is asked for only of a display with the property
 * SupportRelbufInfoCb: do not publish that without sending it.) */
#define kFBNotifyVSync          5
#define kFBNotifyTypes          12
#define kFBRefreshHz            120                     /* Pong NT37705; fb_hz may select a lower mode */

#define FRAME_TIMES             64                      /* milliseconds told apart between two frames */
#define FRAME_PAUSE             90                      /* from so many on, nothing was moving: not a slow frame */
#define SWAP_GPU_MS             500                     /* keep the previous picture when this frame is unfinished */
#define SWAP_HELD_MS            700                     /* a swap that cannot be taken by then is not shown at all */

#define FOURCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))

static uint64_t gFBLogged[2];           /* selectors already reported */
static uint8_t  gFBCalls[128];          /* how many calls of each selector were traced */

/*
 * Default to the actual Pong boot panel geometry supplied by the loader.
 * An explicit fbscale/fbwidth/fbheight selects a scaled software workspace;
 * it does not change the physical panel or advertise an Apple display mode.
 */
#define kFBDefaultWidth         0
#define kFBDefaultHeight        0
static TUNABLE(uint32_t, gFBDotsPerInch, "fb_dpi", 0);

static TUNABLE(uint32_t, gFBWidth, "fbwidth", kFBDefaultWidth);
static TUNABLE(uint32_t, gFBHeight, "fbheight", kFBDefaultHeight);
/*
 * fbscale changes software workspace density relative to the native Pong
 * panel and its DT scale. Do not substitute an iOS16 iPhone X coordinate grid.
 */
#define kFBDefaultScale         3
static TUNABLE(uint32_t, gFBScale, "fbscale", 0);
/* Boot-arg fbtrace=N: log the first N calls of every selector (default 3). */
static TUNABLE(uint32_t, gFBTrace, "fbtrace", 0);

static TUNABLE(uint32_t, gDiff, "fb_diff", 0);
/*
 * Boot-arg fb_filter=0: the picture is scaled to the panel nearest neighbour, as it once was. The
 * iPhone's 1125 x 2436 on this panel's 1080 x 2400 is 45 columns and 36 rows fewer: nearest
 * neighbour leaves out every 25th column and every 67th row, and where one of them goes through a
 * letter or a slanting line, that is a step in it or a stroke a pixel thinner -- text and lines a
 * little crooked, here and there and never in the same places twice. By default every pixel of the
 * panel is worked out from the four of the picture around where it falls (bilinear).
 */
static TUNABLE(uint32_t, gFilter, "fb_filter", 1);
static TUNABLE(uint32_t, gRefreshHz, "fb_hz", kFBRefreshHz);
static TUNABLE(uint32_t, gOnTheBeat, "fb_beat", 1);
/*
 * Boot-arg fb_threads=N (1 to 8): so many processors scale a frame onto the panel together (see
 * drawRows()). Three by default: a frame is in the panel's memory 3 ms after its turn instead of 9
 * to 10 (the phone, 15 October; fb_threads=1 is how it was).
 */
static TUNABLE(uint32_t, gThreads, "fb_threads", 1);
#define SWAP_QUEUE              2                       /* frames that may wait for the panel at most (fb_queue) */
static TUNABLE(uint32_t, gQueue, "fb_queue", 2);
static inline unsigned
swapQueue(void)
{
	return gQueue >= 1 && gQueue <= SWAP_QUEUE ? gQueue : 1;
}
/*
 * Boot-arg touch_lat=1: a line for every swap handed over ("tl: s ID at US") and for every frame
 * put on the panel ("tl: v ID ready US shown US done US": the GPU done with it, its beat come, the
 * pixels in the panel's memory), in microseconds of mach_absolute_time, for measuring how long a
 * touch takes to show (tools/latency.py; the touch's own lines: bsd/dev/redwood_input.c).
 */
static TUNABLE(uint32_t, gTouchLat, "touch_lat", 0);

static inline uint64_t
micros(uint64_t absolute)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(absolute, &ns);
	return ns / 1000;
}

static inline uint32_t
refreshHz(void)
{
	return gRefreshHz == 60 || gRefreshHz == 90 || gRefreshHz == 120 ? gRefreshHz : kFBRefreshHz;
}
static uint32_t
swapWord(const uint8_t * swap, unsigned offset)
{
	uint32_t value;

	memcpy(&value, swap + offset, sizeof(value));
	return value;
}

/* Four bytes per element alone does not imply one pixel per element:
 * compressed/block layouts can have shorter rows. Check the complete linear
 * view before any CPU read or first-frame console handoff. */
static bool
canDrawLinearBGRA(const MiniIOSurface * surface)
{
	if (surface == NULL || surface->kpixels == NULL) return false;
	const minisurf_result & info = surface->info;
	if (info.pixelFormat != FOURCC('B', 'G', 'R', 'A') || info.planeCount != 0 ||
	    info.bytesPerElement != 4 || info.elementWidth != 1 || info.elementHeight != 1 ||
	    info.width == 0 || info.height == 0 || info.bytesPerRow < (uint64_t)info.width * 4) return false;
	uint64_t lastRow = (uint64_t)info.width * 4;
	if (info.offset > info.allocSize || lastRow > (uint64_t)info.allocSize - info.offset) return false;
	/* Divide the available span rather than multiplying untrusted geometry
	 * and then adding the offset, which could itself overflow uint64_t. */
	return (uint64_t)(info.height - 1) <=
	       ((uint64_t)info.allocSize - info.offset - lastRow) / info.bytesPerRow;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

struct RowJob;

static IORegistryEntry * createDisplayNode(void);

class IOMobileFramebuffer : public IOService
{
	OSDeclareDefaultStructors(IOMobileFramebuffer);

public:
	IOLock *        fLock;
	uint8_t *       fBase;                  /* the boot framebuffer: the panel */
	uint32_t        fPanelWidth, fPanelHeight, fRowBytes;
	uint32_t        fWidth, fHeight;        /* the display as user space sees it */
	MiniIOSurface * fDefaultSurface;
	IORegistryEntry * fStartingDisplayNode; /* retained only until startup commits */
	uint32_t        fSwapID;
	uint32_t        fSwapsShown;
	uint32_t        fLayersShown;           /* which layers the last swap had a surface in */
	bool            fGraphics;              /* the text console has been told to stop */
	/*
	 * A frame goes to the panel when the GPU is done with it: a thread of ours waits for that
	 * and copies it there, and whoever made the frame is back at the next one meanwhile. One
	 * frame waits at a time: the swap after it is held, in SwapEnd, until this one is being
	 * copied to the panel. Whoever draws is so at most two frames ahead of the panel, and
	 * needs a third surface to be that: CoreAnimation makes itself a new one for every frame.
	 * By default two frames may wait (boot-arg fb_queue=1: one, as before): CoreAnimation draws on a
	 * clock of its own, and a SwapEnd held past its next tick makes that tick late, the clock going
	 * on from there (rc.jobs.fps: 28% of the frames over 16.7 ms with two, 33% with one).
	 */
	IOLock *        fSwapLock;              /* around the next five */
	uint8_t         fSwap[SWAP_QUEUE][SWAP_SIZE];   /* the swaps on their way to the panel (fb_queue), from fSwapFirst on */
	MiniIOSurface * fSwapSurfaces[SWAP_QUEUE][SWAP_LAYERS]; /* ... their surfaces, held from SwapEnd on: their maker may let go of them */
	unsigned        fSwapFirst, fSwapsWaiting;
	struct {uint32_t id;IOReturn result;} fRetired[64];
	IOReturn waitSwap(uint32_t id,uint32_t flags,uint64_t timeout);
	/*
	 * ... and not whenever the GPU happens to be done, but on a beat of the refresh rate
	 * (boot-arg fb_beat=0: at once): frames then follow each other at an even pace whatever
	 * each took to draw, as long as there is one for every beat. The beat is this driver's own.
	 * (CoreAnimation does not go by the refresh notifications of this driver -- it never asks
	 * for them -- but by a clock of its own at the rate it reads here; and where the panel's
	 * scan is nobody can read: the display block's register clock is off.) It starts with a
	 * frame that comes later than a beat and a half after the one before -- the first after a
	 * pause, or every one of a renderer that does not keep up, the software one: such a frame
	 * is shown at once, a beat would only make it later still -- and gives way by an eighth of
	 * what a frame is early or late, so that frames are ready some six milliseconds before
	 * their beat: neither a slow one nor a quick one then lands on the wrong side of it.
	 */
	uint64_t        fBeat;                  /* the beat the last frame was shown on */
	uint64_t        fReady;                 /* when the last frame was ready to be shown */
	uint32_t        fStatOnBeat;            /* frames that waited for a refresh, and for how long together */
	uint64_t        fStatBeatWait;
	uint32_t        fStatSurfaces[8];       /* the first different surfaces the bottom layer was given */
	uint32_t        fStatHeld, fStatLost;   /* swaps that waited for the one before; that gave up waiting */
	uint64_t        fSwapTime;              /* when the last swap was handed over */
	uint32_t        fStatSwapsLate;         /* swaps that came more than a refresh and a quarter after the one before (and no pause) */
	uint64_t        fStatWaiting;           /* how long frames waited for the GPU here */
	/* how the display is doing: frames and time spent drawing them here since fStatSince */
	uint32_t        fStatFrames;
	uint64_t        fStatSince, fStatDrawing;
	/* ... and how evenly: the time from each frame to the next, counted by the millisecond (the last count: longer) */
	uint64_t        fLastFrame;
	uint32_t        fFrameTimes[FRAME_TIMES + 1], fFramePauses, fFrameLongest;
	/* boot-arg fb_diff=1: which pixels of the panel each frame changed (it costs: the panel's memory is slow to read) */
	bool            fDiff;
	bool            fGpuOnly;              /* explicit bring-up policy, never the default */
	uint64_t        fDiffPixels;
	uint32_t        fDiffLeft, fDiffTop, fDiffRight, fDiffBottom;
	/* the screen recording, if one was asked for */
	uint32_t *      fColumn;                /* drawLayer(): source column for every panel column */
	uint16_t *      fColumnWeight;          /* ... with fb_filter: how much of the column after it, of 256 */
	uint32_t *      fBlendRow;              /* ... and a row of the picture blended from two (fBlendRowSize pixels) */
	uint32_t        fBlendRowSize;

	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	bool publishModes(void);
	bool failStart(IOService * provider);
	MiniIOSurface * defaultSurface(void);
	IOReturn present(const uint8_t * swap);
	IOReturn show(const uint8_t * swap, MiniIOSurface ** surfaces);
	int panelBackBuffer(const uint8_t * swap, MiniIOSurface ** surfaces);
	void presenter(void);
	static void presenterMain(void * self, wait_result_t result);
	void reportFrameTimes(void);
	void beginGraphics(void);
	void drawLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst);
	void drawRows(const struct RowJob * job, int32_t y0, int32_t y1, uint32_t * blendRow, uint32_t * colorRow);
	uint32_t *      fColorRows[8];          /* fb_color: a row of every drawer, before it goes through the colour matrix */
	static void helperMain(void * self, wait_result_t result);
	/* the scaling shared out (fb_threads): fThreads drawers, the presenter and fThreads - 1 helpers */
	unsigned        fThreads;
	IOLock *        fHelperLock;
	const struct RowJob * fHelperJob;
	uint64_t        fHelperGeneration;
	unsigned        fHelpersBusy, fHelpersStarted;
	uint32_t *      fHelperBlend[7];
};

OSDefineMetaClassAndStructors(IOMobileFramebuffer, IOService);

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

/*
 * The display controller behind the framebuffer (SM-T970, SM8250): its MDSS at 0xae00000 (Linux:
 * drivers/gpu/drm/msm/disp/dpu1, whose catalog counts from 0xae01000). The UEFI's DisplayDxe set it
 * going -- pipes fetching the "Display Reserved" framebuffer at 0x9c000000, through the mixers, DSC and
 * interface 1 to the command-mode panel S6TUUM3 (2800 x 1752, two halves of 1400), sent a frame on its
 * TE pulses by INTF1's autorefresh -- and nobody touched it since: every frame was copied by the
 * processors into that one buffer while the panel read it. Ported from the G986N (y2q, the same SoC):
 * ref/G986N-iOS/docs/y2q-display.md, work/gap_audit/OPTIMIZE.md section 1.
 *
 * - fb_flip=2/3: a frame is drawn into a buffer the panel is not showing and the pipes are pointed at
 *   it. Their address registers are double buffered: what is written with a flush of their bits in
 *   their CTL path is taken at the next frame's start, and the bits clear then. Default 0: one
 *   buffer, as before.
 * - fb_hwscale=1 (the default; with fb_flip only): a workspace smaller than the panel (fbscale) is
 *   drawn at its own size, only copied, and enlarged by the VIG pipes' QSEED3 scalers. 0: by the
 *   processors, as before.
 * - fb_autorefresh=N: INTF1 sends the panel a frame on every N-th TE pulse (the firmware: 2, 30 a
 *   second of the panel's 60). Default 0: as the firmware left it.
 * - USB `dpu` (pong_dpu_usb()): what the controller is doing, read only.
 *
 * Nothing here turns a clock or a power switch on: a block without them does not answer a read and
 * the processor waits for it for ever. Without them the controller is not touched (one buffer).
 */
extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern "C" vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
#define PANEL_WIMG_WCOMB        0x6             /* VM_WIMG_WCOMB, as video_console.c maps the boot framebuffer */

static TUNABLE(uint32_t, gFlip, "fb_flip", 0);
static TUNABLE(uint32_t, gHwScaleArg, "fb_hwscale", 1);
static TUNABLE(uint32_t, gAutorefresh, "fb_autorefresh", 0);
/*
 * Boot-arg fb_120hz=1: the panel switched to 120 Hz. The UEFI turns it on at 60 (its TE: 60 a second, the device,
 * 11-16) with the same DSI link the 120 Hz mode uses (the stock dtsi's wqxga120hs and wqxga60hs both run 1530 Mbps,
 * DSC 2 x 1400 x 12), so only the panel's frequency register changes: DCS 0x60 0x20 (0x00: 60 Hz; stock on-command,
 * JeyKul's s6tuum3 patch 0020), sent over the running link (pong_panel_dcs(), bsd/dev/pong_backlight_t970.c). Then
 * INTF1's tear check counts lines twice as fast as the UEFI set it (sync120()) and sends a
 * frame on every TE pulse. fb_120hz=2: the DCS only, the tear check left as the UEFI set it. fb_120hz=3: 60 or 120
 * as the frames come (panelRateFrame()).
 */
static TUNABLE(uint32_t, g120Hz, "fb_120hz", 0);
#define INTF_TEAR_SYNC_CONFIG_VSYNC 0x288       /* bits 0-18: vsync clocks a line; 19: count; 20: restart at the TE pin */
extern "C" int pong_panel_dcs(const uint8_t * bytes, unsigned int count);
static int              g120Sent = -99;         /* pong_panel_dcs()'s answer (-99: not asked) */
static uint32_t         g120Sync[2];            /* INTF1's SYNC_CONFIG_VSYNC before and after */

#define PANEL_FRONT_PHYS        0x9c000000ull   /* the UEFI's framebuffer: "Display Reserved" (gts7xlwifiPkg MemoryMapLib) */
#define PANEL_RESERVED_END      0x9e400000ull   /* ... 36 MB, kept out of the kernel's memory */
#define PANEL_DFPS_DATA         0x9e300000ull   /* ... whose last MB is the boot loader's dfps_data_region (live dts): no buffer there */

#define GCC_DISP_AHB_CBCR       0x0010b00cull   /* gcc_disp_ahb_clk: the bus clock of the display's clock controller */
#define DISPCC_BASE             0x0af00000ull
#define DISPCC_PCLK0_CBCR       0x2004
#define DISPCC_MDP_CBCR         0x200c
#define DISPCC_VSYNC_CBCR       0x2024
#define DISPCC_AHB_CBCR         0x2080          /* the bus clock of the MDSS's registers */
#define DISPCC_MDSS_GDSCR       0x3000
#define CBCR_OFF                (1u << 31)
#define GDSC_POWER_ON           (1u << 31)

#define MDSS_BASE               0x0ae00000ull
#define MDSS_SIZE               0x00085000ull
#define MDP_TOP                 0x01000
#define MDP_VSYNC_SEL           0x414           /* (in MDP top) */
#define MDSS_CTL(n)             (0x02000 + 0x200 * (n))
#define CTL_TOP                 0x014
#define CTL_FLUSH               0x018
#define CTL_INTF_ACTIVE         0x0f4
#define CTL_FETCH_PIPE_ACTIVE   0x0fc
#define MDSS_LM(n)              (0x45000 + 0x1000 * (n))
#define MDSS_INTF(n)            (0x6b000 + 0x800 * (n))         /* 0: DP, 1: DSI0 (the panel), 2: DSI1, 3: DP */
#define MDSS_INTF1              MDSS_INTF(1)
#define INTF_FRAME_COUNT        0x0ac
#define INTF_LINE_COUNT         0x0b0
#define INTF_TEAR_AUTOREFRESH   0x2b4           /* bit 31: on; bits 0-15: a frame every so many TE pulses */
#define AUTOREFRESH_ON          (1u << 31)
#define SSPP_SRC_SIZE           0x00
#define SSPP_OUT_SIZE           0x0c
#define SSPP_OUT_XY             0x10
#define SSPP_SRC0_ADDR          0x14
#define SSPP_SRC_YSTRIDE0       0x24
#define SSPP_SRC_FORMAT         0x30

#define PANEL_PIPES             8
static const uint32_t kPipeBase[PANEL_PIPES] = { 0x05000, 0x07000, 0x09000, 0x0b000, 0x25000, 0x27000, 0x29000, 0x2b000 };
static const uint32_t kPipeFlush[PANEL_PIPES] = { 1u << 0, 1u << 1, 1u << 2, 1u << 18, 1u << 11, 1u << 12, 1u << 24, 1u << 25 };
static const char * const kPipeName[PANEL_PIPES] = { "vig0", "vig1", "vig2", "vig3", "dma0", "dma1", "dma2", "dma3" };

#define PANEL_LATCH_MS          100             /* a flip not taken by then: the panel has stopped, flipping too */
#define PANEL_BUFFERS           3

static uint8_t *        gMdss;                  /* the controller's registers (dpuMap()) */
static volatile uint32_t * gGccDispAhb;
static uint8_t *        gDispcc;
static uint32_t         gAlive[4];              /* what panelAlive() last read */
static uint32_t         gPipes;                 /* the pipes that fetch the framebuffer */
static uint32_t         gPipeFlush;             /* ... their bits in the flush of the CTL path that has them */
static int              gCtl = -1;
static uint64_t         gPanelPhys[PANEL_BUFFERS];      /* the buffers: [0] the firmware's, then the others */
static uint8_t *        gPanelVirt[PANEL_BUFFERS];
static unsigned         gPanelBuffers;
static int              gShown;                 /* the buffer the hardware shows (or may: see panelFlip()) */
static int              gPending = -1;          /* ... the one it has been told to show from the next frame on */
static int              gNewest;                /* the last one a frame was drawn into */
static uint64_t         gPendingSince;          /* when the pipes were first told something they have not taken yet */
static uint32_t         gStatFlips, gStatReplaced;      /* flips told the pipes; of them, put in place of one not taken */
/*
 * The flips since boot, for USB `dpu` (z161): told, how many times a flip was found not taken although
 * the panel had been sent frames since (stuck: flipping given up, the buffer on show drawn into), not
 * taken while the panel was sent nothing (the display off, a long autorefresh count: waited, no failure),
 * drawn over because no buffer was free (two buffers), panelLatched() timeouts; why flipping stopped.
 */
static uint32_t         gFlipTotal, gFlipStuck, gFlipWaited, gFlipNoFree, gLatchTimeouts;
static uint32_t         gPendingFrame;          /* INTF1's frame count when the pending flip was told */
static const char *     gFlipWhy = "";
static uint32_t         gStatPanelFrame;        /* INTF1's frame count at the last report */
/* the last five-second report of show(), for USB `dpu`: frames, ms, us each in the driver, flips, replaced, frames sent to the panel */
static uint32_t         gLastReport[6];
/* (z160) ... and how evenly: frames within 10/18/26/35 ms of the one before and longer, the longest, the ms half and 95 in
 * 100 stayed under, pauses; then per frame us waiting for the GPU, frames that waited for the beat and their us, swaps
 * held, lost, late; the ms the panel's frame count covers (it runs from report to report, not over the window). */
static uint32_t         gFrameReport[16];
static bool             gHwScale;               /* frames are at the display's size and the pipes scale them to the panel */
static bool             gScaled;                /* ... and the pipes have been told so */
static bool             gFlipping;

/*
 * Colour (z116, boot-arg fb_color=1; 0, the default: these selectors are refused as before). What iOS
 * asks of the display's colour -- IOMobileFramebufferSetMatrix(fb, scope, double m[9]) (selector 55;
 * the boot calls it with scope 9), SetWhiteOnBlackMode (19: inverted colours), SetColorRemapMode (51)
 * -- is kept, and the frames are copied to the panel through one 3 x 3 matrix made of it: every scope's
 * matrix, the lower scope first, then inverted if asked. The kernel has no floating point: the doubles
 * are read from their bits into 16.16 fixed point, and a pixel is worked out in 8.8 (colorApply()). The
 * matrix acts on the pixels as they are (gamma encoded), not on linear light. Which scope is Night
 * Shift, True Tone or a colour filter, and what the remap modes mean, the device test says (USB `dpu`,
 * and the log of every call): work/gap_audit/DPU_TEST.md.
 */
static TUNABLE(uint32_t, gColor, "fb_color", 0);
#define COLOR_SCOPES            16
#define Q16_ONE                 (1 << 16)
static uint64_t         gColorBits[COLOR_SCOPES][9];    /* the doubles as given, for GetMatrix */
static int32_t          gColorScope[COLOR_SCOPES][9];   /* ... in 16.16 */
static uint32_t         gColorScopes;           /* the scopes given a matrix */
static bool             gColorInvert;
static uint64_t         gColorRemap;
static uint32_t         gColorCalls;
static int32_t          gColorQ[12];            /* the matrix the frames go through: 9 coefficients and 3 offsets, 8.8 */
static bool             gColorActive;           /* ... and it is not the identity */

/* A double's bits in 16.16 (kept within +-64; NaN and infinity: 0). */
static int32_t
q16FromDouble(uint64_t bits)
{
	int32_t e = (int32_t) (bits >> 52 & 0x7ff) - 1023;
	uint64_t mant = (bits & ((1ull << 52) - 1)) | (1ull << 52);
	int32_t v;

	if (e == 1024 || e < -17) {
		return 0;                       /* (NaN, infinity, zero and anything under 2^-17) */
	}
	v = e >= 6 ? 64 * Q16_ONE : (int32_t) (mant >> (36 - e));   /* (mant * 2^(e - 52) * 2^16) */
	return bits >> 63 ? -v : v;
}

/* gColorQ from the scopes' matrices and the inversion. With the framebuffer's lock held. */
static void
colorRecompute(void)
{
	int64_t m[9] = { Q16_ONE, 0, 0, 0, Q16_ONE, 0, 0, 0, Q16_ONE }, t[9];

	for (int s = 0; s < COLOR_SCOPES; s++) {
		if (!(gColorScopes & (1u << s))) {
			continue;
		}
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				t[3 * i + j] = (gColorScope[s][3 * i] * m[j] + gColorScope[s][3 * i + 1] * m[3 + j] +
				    gColorScope[s][3 * i + 2] * m[6 + j]) / Q16_ONE;
				t[3 * i + j] = t[3 * i + j] < -64 * Q16_ONE ? -64 * Q16_ONE : t[3 * i + j] > 64 * Q16_ONE ? 64 * Q16_ONE : t[3 * i + j];
			}
		}
		memcpy(m, t, sizeof(m));
	}
	gColorActive = gColorInvert;
	for (int i = 0; i < 9; i++) {
		int64_t q = (m[i] + 128) >> 8;

		q = q < -32768 ? -32768 : q > 32767 ? 32767 : q;
		gColorQ[i] = (int32_t) (gColorInvert ? -q : q);
		gColorActive |= q != (i % 4 == 0 ? 256 : 0);
	}
	for (int i = 9; i < 12; i++) {
		gColorQ[i] = gColorInvert ? 255 * 256 + 128 : 128;     /* (+128: rounding of the >> 8 in colorApply()) */
	}
}

/* Pixels `x0` to `x1` of a row through gColorQ, from `from` (cached) to `to` (the panel's memory). */
static void
colorApply(uint32_t * to, const uint32_t * from, int32_t x0, int32_t x1)
{
	const int32_t * q = gColorQ;

	for (int32_t x = x0; x < x1; x++) {
		uint32_t v = from[x];
		int32_t r = (int32_t) (v >> 16 & 0xff), g = (int32_t) (v >> 8 & 0xff), b = (int32_t) (v & 0xff);
		int32_t R = (q[0] * r + q[1] * g + q[2] * b + q[9]) >> 8;
		int32_t G = (q[3] * r + q[4] * g + q[5] * b + q[10]) >> 8;
		int32_t B = (q[6] * r + q[7] * g + q[8] * b + q[11]) >> 8;

		R = R < 0 ? 0 : R > 255 ? 255 : R;
		G = G < 0 ? 0 : G > 255 ? 255 : G;
		B = B < 0 ? 0 : B > 255 ? 255 : B;
		to[x] = 0xff000000u | (uint32_t) R << 16 | (uint32_t) G << 8 | (uint32_t) B;
	}
}

static inline uint32_t
mdssRead(uint32_t offset)
{
	return *(volatile uint32_t *) (gMdss + offset);
}

static inline void
mdssWrite(uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *) (gMdss + offset) = value;
}

/* The clock controller's and the controller's registers mapped, once (some 0.5 MB of the I/O map). */
static bool
dpuMap(void)
{
	vm_offset_t gcc, dispcc, mdss;

	if (__atomic_load_n(&gMdss, __ATOMIC_ACQUIRE) != NULL) {
		return true;
	}
	/* ponytail: start() and a USB `dpu` racing here would both map; harmless, once, 0.5 MB of the I/O map */
	gcc = ml_io_map(GCC_DISP_AHB_CBCR & ~(uint64_t) PAGE_MASK, PAGE_SIZE);
	dispcc = ml_io_map(DISPCC_BASE, 0x4000);
	mdss = ml_io_map(MDSS_BASE, MDSS_SIZE);
	if (gcc == 0 || dispcc == 0 || mdss == 0) {
		return false;
	}
	gGccDispAhb = (volatile uint32_t *) (gcc + (GCC_DISP_AHB_CBCR & PAGE_MASK));
	gDispcc = (uint8_t *) dispcc;
	__atomic_store_n(&gMdss, (uint8_t *) mdss, __ATOMIC_RELEASE);
	return true;
}

/*
 * Are the controller's registers safe to read? GCC answers always: first the bus clock of the
 * display's clock controller, then behind it the MDSS power switch, the bus clock of its registers and
 * its core clock. `now`: gcc disp_ahb, mdss_gdsc, ahb, mdp, vsync, pclk0 (0: not read). Read only.
 */
static bool
dpuPowered(uint32_t now[6])
{
	bzero(now, 6 * sizeof(now[0]));
	now[0] = *gGccDispAhb;
	if (now[0] & CBCR_OFF) {
		return false;
	}
	now[1] = *(volatile uint32_t *) (gDispcc + DISPCC_MDSS_GDSCR);
	now[2] = *(volatile uint32_t *) (gDispcc + DISPCC_AHB_CBCR);
	now[3] = *(volatile uint32_t *) (gDispcc + DISPCC_MDP_CBCR);
	now[4] = *(volatile uint32_t *) (gDispcc + DISPCC_VSYNC_CBCR);
	now[5] = *(volatile uint32_t *) (gDispcc + DISPCC_PCLK0_CBCR);
	return (now[1] & GDSC_POWER_ON) && !(now[2] & CBCR_OFF) && !(now[3] & CBCR_OFF);
}

/* dpuPowered(), asked before the controller is touched: someone may take them away. A change is said once. */
static bool
panelAlive(const char * where)
{
	uint32_t now[6];
	bool on = dpuPowered(now);

	if (memcmp(now, gAlive, sizeof(gAlive)) != 0) {
		IOLog("MiniIOMobileFramebuffer: dpu: %s: gcc disp_ahb %#x, mdss_gdsc %#x ahb %#x mdp %#x (were %#x %#x %#x %#x)\n", where,
		    now[0], now[1], now[2], now[3], gAlive[0], gAlive[1], gAlive[2], gAlive[3]);
		memcpy(gAlive, now, sizeof(gAlive));
	}
	return on;
}

/* Have the pipes taken what they were last told (the flush bits clear)? Then that buffer is the one shown. */
static void
panelUpdate(void)
{
	if (gPending >= 0 && !(mdssRead(MDSS_CTL(gCtl) + CTL_FLUSH) & gPipeFlush)) {
		gShown = gPending;
		gPending = -1;
	}
}

/*
 * The pipes' scalers (QSEED3, version 3.0 on this controller: Linux's dpu_hw_setup_scaler3() with what
 * _dpu_plane_setup_scaler3() works out for an RGB picture), as the G986N has them. The firmware has
 * each pipe fetch its part of the framebuffer at the panel's size -- on the y2q two pipes, a half of
 * the panel each, the second one's output at the panel's middle (the mixers split the source) -- and
 * nothing is scaled. Scaled, a pipe fetches the columns of the display's picture that its part of
 * the panel shows and enlarges them, bilinear: the step from one panel pixel to the next is display
 * over panel, in 21 bits of fraction, and where a part begins between two source columns the scaler
 * starts with that fraction. The registers are double buffered like the address: taken with the next
 * flush, the address with them.
 */
#define SSPP_SCALER             0xa00
#define QSEED3_OP_ENABLE        (1u << 0)
#define QSEED3_OP_Y_RGB_BIL     (3u << 16)      /* DPU_SCALE_BIL */
#define QSEED3_OP_ALPHA_EN      (1u << 10)
#define QSEED3_OP_ALPHA_BIL     (1u << 29)      /* DPU_SCALE_ALPHA_BIL */
#define QSEED3_OP_NOT_DX        (1u << 14)
#define QSEED3_OP_BLEND         (1u << 31)
#define QSEED3_PRELOAD_VALUE    (4u | 2u << 8 | 4u << 16 | 2u << 24)    /* DPU_QSEED4_DEFAULT_PRELOAD_H, _V */
#define PHASE_SHIFT             21
#define SRC_FORMAT_ALPHA        (1u << 8)       /* SRCC3_EN: the format has alpha */

/* every register of a pipe that scaling changes: the pipe's rectangles, its pixel extension, its scaler */
static const uint16_t kPipeScaleRegs[] = {
	0x000, 0x008, 0x00c, 0x010,                                             /* src size, src xy, out size, out xy */
	0x100, 0x104, 0x108, 0x110, 0x114, 0x118, 0x120, 0x124, 0x128,         /* SW_PIX_EXT C0, C1C2, C3: LR, TB, REQ_PIXELS */
	SSPP_SCALER + 0x04, SSPP_SCALER + 0x10, SSPP_SCALER + 0x14, SSPP_SCALER + 0x18, SSPP_SCALER + 0x1c, SSPP_SCALER + 0x20,
	SSPP_SCALER + 0x40, SSPP_SCALER + 0x44, SSPP_SCALER + 0x48,
	SSPP_SCALER + 0x90, SSPP_SCALER + 0x94, SSPP_SCALER + 0x98, SSPP_SCALER + 0x9c,
};
#define PIPE_SCALE_REGS         (sizeof(kPipeScaleRegs) / sizeof(kPipeScaleRegs[0]))
static uint32_t gPipeFirmware[PANEL_PIPES][PIPE_SCALE_REGS];   /* as the firmware left them */
static uint32_t gPipeScaledRegs[PANEL_PIPES][PIPE_SCALE_REGS]; /* ... and scaled */

static void
pipeScaledSet(uint32_t * regs, uint32_t offset, uint32_t value)
{
	for (unsigned i = 0; i < PIPE_SCALE_REGS; i++) {
		if (kPipeScaleRegs[i] == offset) {
			regs[i] = value;
		}
	}
}

/*
 * Work out the scaled registers of the pipes, for a picture of `width` x `height` on the panel's
 * `panelWidth` x `panelHeight`. False: these pipes cannot do it (a DMA pipe has no scaler, or a pipe's
 * part of the panel is not a whole column of it).
 */
static bool
panelScaled(uint32_t width, uint32_t height, uint32_t panelWidth, uint32_t panelHeight)
{
	uint32_t stepX = (uint32_t) (((uint64_t) width << PHASE_SHIFT) / panelWidth);
	uint32_t stepY = (uint32_t) (((uint64_t) height << PHASE_SHIFT) / panelHeight);

	if (width > panelWidth || height > panelHeight || (gPipes & ~0xfu) != 0) {
		IOLog("MiniIOMobileFramebuffer: dpu: %ux%u on %ux%u by pipes %#x: not scaled by the pipes\n", width, height, panelWidth,
		    panelHeight, gPipes);
		return false;
	}
	for (int p = 0; p < PANEL_PIPES; p++) {
		uint32_t b = kPipeBase[p], * regs = gPipeScaledRegs[p], outX, outW, outH, srcX, srcW, last, init, op;
		uint64_t first;

		if (!(gPipes & (1u << p))) {
			continue;
		}
		for (unsigned i = 0; i < PIPE_SCALE_REGS; i++) {
			gPipeFirmware[p][i] = regs[i] = mdssRead(b + kPipeScaleRegs[i]);
		}
		outX = mdssRead(b + SSPP_OUT_XY) & 0xffff;
		outW = mdssRead(b + SSPP_OUT_SIZE) & 0xffff;
		outH = mdssRead(b + SSPP_OUT_SIZE) >> 16;
		if ((mdssRead(b + SSPP_OUT_XY) >> 16) != 0 || outH != panelHeight || outW == 0 || outX + outW > panelWidth) {
			IOLog("MiniIOMobileFramebuffer: dpu: %s shows %ux%u at %#x of the panel: not scaled by the pipes\n", kPipeName[p], outW,
			    outH, mdssRead(b + SSPP_OUT_XY));
			return false;
		}
		/* the source columns its panel columns fall on: from the one under the first, to the one after the last's */
		first = (uint64_t) outX * stepX;
		srcX = (uint32_t) (first >> PHASE_SHIFT);
		init = (uint32_t) (first & ((1u << PHASE_SHIFT) - 1));
		last = (uint32_t) (((uint64_t) (outX + outW - 1) * stepX) >> PHASE_SHIFT) + 2;
		srcW = (last < width ? last : width) - srcX;
		op = QSEED3_OP_ENABLE | QSEED3_OP_Y_RGB_BIL | QSEED3_OP_NOT_DX | QSEED3_OP_BLEND;
		if (mdssRead(b + SSPP_SRC_FORMAT) & SRC_FORMAT_ALPHA) {
			op |= QSEED3_OP_ALPHA_EN | QSEED3_OP_ALPHA_BIL;
		}
		pipeScaledSet(regs, SSPP_SRC_SIZE, height << 16 | srcW);
		pipeScaledSet(regs, 0x008, srcX);
		for (uint32_t pe = 0x100; pe <= 0x128; pe += 4) {
			pipeScaledSet(regs, pe, (pe & 0xf) == 8 ? (height << 16 | srcW) : 0);
		}
		pipeScaledSet(regs, SSPP_SCALER + 0x04, op);
		pipeScaledSet(regs, SSPP_SCALER + 0x10, stepX);
		pipeScaledSet(regs, SSPP_SCALER + 0x14, stepY);
		pipeScaledSet(regs, SSPP_SCALER + 0x18, stepX);
		pipeScaledSet(regs, SSPP_SCALER + 0x1c, stepY);
		pipeScaledSet(regs, SSPP_SCALER + 0x20, QSEED3_PRELOAD_VALUE);
		pipeScaledSet(regs, SSPP_SCALER + 0x40, height << 16 | srcW);
		pipeScaledSet(regs, SSPP_SCALER + 0x44, height << 16 | srcW);
		pipeScaledSet(regs, SSPP_SCALER + 0x48, outH << 16 | outW);
		pipeScaledSet(regs, SSPP_SCALER + 0x90, init);
		pipeScaledSet(regs, SSPP_SCALER + 0x94, 0);
		pipeScaledSet(regs, SSPP_SCALER + 0x98, init);
		pipeScaledSet(regs, SSPP_SCALER + 0x9c, 0);
		IOLog("MiniIOMobileFramebuffer: dpu: %s: scaler version %#x (op mode %#x); scaled: columns %u to %u of %u (phase %#x) "
		    "onto %u at %u, step %#x x %#x\n", kPipeName[p], mdssRead(b + SSPP_SCALER), gPipeFirmware[p][13], srcX, srcX + srcW - 1,
		    width, init, outW, outX, stepX, stepY);
	}
	return true;
}

/* The pipes told to scale (or to show the panel's size as the firmware had them), from the next flush on. */
static void
panelScale(bool scaled)
{
	for (int p = 0; p < PANEL_PIPES; p++) {
		if (gPipes & (1u << p)) {
			for (unsigned i = 0; i < PIPE_SCALE_REGS; i++) {
				mdssWrite(kPipeBase[p] + kPipeScaleRegs[i], scaled ? gPipeScaledRegs[p][i] : gPipeFirmware[p][i]);
			}
		}
	}
	gScaled = scaled;
}

/*
 * Point the pipes at buffer `which`: taken by the hardware at the next frame's start. A flip told
 * before and not taken yet is replaced: its buffer is never shown and is free again -- unless a frame
 * began while the pipes were being told (INTF1's frame count moved), when it may have been taken just
 * before; it is then counted as shown, until the pipes are seen to take this one.
 */
static void
panelFlip(unsigned which)
{
	uint32_t before, after, waiting;

	__builtin_arm_dsb(0xf);                 /* (the frame's pixels in memory before the hardware is told of them) */
	before = mdssRead(MDSS_INTF1 + INTF_FRAME_COUNT);
	waiting = mdssRead(MDSS_CTL(gCtl) + CTL_FLUSH) & gPipeFlush;
	if (gHwScale != gScaled) {
		panelScale(gHwScale);           /* (the first frame at the display's size) */
	}
	for (int p = 0; p < PANEL_PIPES; p++) {
		if (gPipes & (1u << p)) {
			mdssWrite(kPipeBase[p] + SSPP_SRC0_ADDR, (uint32_t) gPanelPhys[which]);
		}
	}
	mdssWrite(MDSS_CTL(gCtl) + CTL_FLUSH, gPipeFlush);
	after = mdssRead(MDSS_INTF1 + INTF_FRAME_COUNT);
	gStatFlips++;
	gFlipTotal++;
	gStatReplaced += gPending >= 0 && waiting && after == before;
	if (gPending < 0 || !waiting || after != before) {
		if (gPending >= 0) {
			gShown = gPending;
		}
		gPendingSince = mach_absolute_time();
		gPendingFrame = after;
	}
	gPending = (int) which;
	gNewest = (int) which;
}

/* Has the last flip been taken (the buffer shown before it no longer read)? Waits up to `ms`. */
static bool
panelLatched(uint32_t ms)
{
	uint64_t deadline;

	clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
	while (mdssRead(MDSS_CTL(gCtl) + CTL_FLUSH) & gPipeFlush) {
		if (mach_absolute_time() > deadline) {
			gLatchTimeouts++;
			return false;
		}
		IODelay(100);
	}
	panelUpdate();
	return true;
}

/*
 * How often the panel is sent a frame: INTF1 does it by itself on every N-th TE pulse (rui's T970
 * port read 0x80000002 here, 30 a second of the panel's 60 TE, and wrote 0x80000001: BacklightProbe.cpp
 * t970_dpu_set_refresh()). Only the frame count is changed, and only when asked (fb_autorefresh=N).
 */
static void
panelAutorefresh(void)
{
	uint32_t config = mdssRead(MDSS_INTF1 + INTF_TEAR_AUTOREFRESH);
	uint32_t want = gAutorefresh != 0 ? gAutorefresh : g120Hz != 0 ? 1 : 0;     /* (120 Hz: a frame on every TE) */

	if (!(config & AUTOREFRESH_ON) || want == 0 || want > 0xffff || (config & 0xffff) == want) {
		IOLog("MiniIOMobileFramebuffer: dpu: intf1 autorefresh %#x left as it is (fb_autorefresh=%u)\n", config, gAutorefresh);
		return;
	}
	mdssWrite(MDSS_INTF1 + INTF_TEAR_AUTOREFRESH, AUTOREFRESH_ON | want);
	IOLog("MiniIOMobileFramebuffer: dpu: intf1 autorefresh %#x now (was %#x)\n", mdssRead(MDSS_INTF1 + INTF_TEAR_AUTOREFRESH), config);
}

/*
 * Boot-arg fb_ar_idle=N (0, the default: off): while nothing moves, INTF1 sends the panel a frame on
 * every N-th TE pulse only (a command-mode panel keeps showing what it has; DSI, DSC and the panel's
 * input are busy only for what is sent). A still screen still gets a frame some every 50 ms (11-17):
 * those go out at the idle count, at most N TE pulses late. Moving -- two frame intervals in a row under
 * fb_ar_active_us (30000), as fb_120hz=3 tells it -- puts back the count it had (every TE with
 * fb_autorefresh=1 or fb_120hz) until fb_ar_idle_ms (1000) after the last moving frame. fb_ar_off=M: M
 * instead of N while the display is off (z104's DCS 0x28, pong_panel_is_off()); 0: N. Only the frame
 * count is changed, as fb_autorefresh does it (the work/gap_audit/POWER_ANALYSIS.md request, 11-17).
 */
static TUNABLE(uint32_t, gArIdle, "fb_ar_idle", 0);
static TUNABLE(uint32_t, gArOff, "fb_ar_off", 0);
static TUNABLE(uint32_t, gArIdleMs, "fb_ar_idle_ms", 1000);
static TUNABLE(uint32_t, gArActiveUs, "fb_ar_active_us", 30000);
static IOLock *         gArLock;
static thread_call_t    gArCall;
static uint32_t         gArActive, gArNow;      /* the count while frames come; the count now */
static uint32_t         gArDowns, gArUps, gArShort;
static uint64_t         gArLast;

/* INTF1's autorefresh count to `count` (it stays on). With gArLock held. */
static void
panelArSet(uint32_t count)
{
	uint32_t config;

	if (count == 0 || count > 0xffff || count == gArNow || !panelAlive("autorefresh")) {
		return;
	}
	config = mdssRead(MDSS_INTF1 + INTF_TEAR_AUTOREFRESH);
	if (!(config & AUTOREFRESH_ON)) {
		return;
	}
	mdssWrite(MDSS_INTF1 + INTF_TEAR_AUTOREFRESH, AUTOREFRESH_ON | count);
	gArNow = count;
}

/* No frame for fb_ar_idle_ms: the idle count (or the display-off one); looked at again while idle, for the display going off. */
static void
panelArIdle(thread_call_param_t, thread_call_param_t)
{
	uint64_t deadline;
	uint32_t want = pong_panel_is_off() && gArOff != 0 ? gArOff : gArIdle;

	IOLockLock(gArLock);
	if (gArNow != want) {
		panelArSet(want);
		gArDowns++;
	}
	IOLockUnlock(gArLock);
	clock_interval_to_deadline(gArIdleMs, kMillisecondScale, &deadline);
	thread_call_enter_delayed(gArCall, deadline);
}

static void
panelArInit(void)
{
	gArActive = gArNow = mdssRead(MDSS_INTF1 + INTF_TEAR_AUTOREFRESH) & 0xffff;
	gArLock = IOLockAlloc();
	gArCall = thread_call_allocate(panelArIdle, NULL);
	if (gArLock == NULL || gArCall == NULL || gArActive == 0) {
		gArCall = NULL;
		return;
	}
	IOLog("MiniIOMobileFramebuffer: dpu: fb_ar_idle=%u: autorefresh %u while frames come, %u after %u ms without one (%u display off)\n",
	    gArIdle, gArActive, gArIdle, gArIdleMs, gArOff ? gArOff : gArIdle);
	panelArIdle(NULL, NULL);
}

/* A frame drawn at `now` is about to go to the panel: if things move, every TE again, idle fb_ar_idle_ms after the last such frame. */
static void
panelArFrame(uint64_t now)
{
	uint64_t us, deadline;
	bool moving;

	if (gArCall == NULL) {
		return;
	}
	IOLockLock(gArLock);
	us = gArLast != 0 ? micros(now) - micros(gArLast) : 0;
	gArLast = now;
	gArShort = us != 0 && us < gArActiveUs ? gArShort + 1 : 0;
	/* (and the first frame after the display-off count: a flip must be taken within PANEL_LATCH_MS) */
	moving = gArShort >= 2 || (gArNow != gArActive && gArNow != gArIdle);
	if (moving && gArNow != gArActive) {
		panelArSet(gArActive);
		gArUps++;
	}
	IOLockUnlock(gArLock);
	if (moving) {
		clock_interval_to_deadline(gArIdleMs, kMillisecondScale, &deadline);
		thread_call_enter_delayed(gArCall, deadline);
	}
}

/*
 * INTF1's line counter for 120 Hz: half the UEFI's 60 Hz count, lines and flags kept (the device, 11-16: 0x1800b6,
 * 182 vsync clocks a line, so the UEFI counts some 1758 lines a frame, not the stock mode's 1912 -- 91, not 83).
 */
static uint32_t
sync120(uint32_t sync)
{
	return (sync & ~0x7ffffu) | ((sync & 0x7ffffu) / 2);
}

/* fb_120hz: the panel's frequency register, then INTF1's line counter (see g120Hz). */
static void
panel120Hz(void)
{
	static const uint8_t freq[2] = { 0x60, 0x20 };
	uint32_t sync = mdssRead(MDSS_INTF1 + INTF_TEAR_SYNC_CONFIG_VSYNC);

	g120Sync[0] = sync;
	g120Sent = pong_panel_dcs(freq, sizeof(freq));
	IOSleep(50);                            /* (the stock on-command waits 50 ms after it) */
	if (g120Sent == 0 && g120Hz == 1 && (sync & (1u << 19))) {
		mdssWrite(MDSS_INTF1 + INTF_TEAR_SYNC_CONFIG_VSYNC, sync120(sync));
	}
	g120Sync[1] = mdssRead(MDSS_INTF1 + INTF_TEAR_SYNC_CONFIG_VSYNC);
	IOLog("MiniIOMobileFramebuffer: dpu: fb_120hz=%u: DCS 60 20 %s (%d), intf1 sync_config_vsync %#x -> %#x\n", g120Hz,
	    g120Sent == 0 ? "sent" : "NOT SENT", g120Sent, g120Sync[0], g120Sync[1]);
}

/*
 * fb_120hz=3: the refresh rate follows the frames, as ProMotion does it. A command-mode panel keeps
 * showing what it was last sent, so the rate is the panel's own: 60 Hz while nothing moves, 120 as
 * soon as two intervals in a row are under fb_vrr_active_us (something moves), back to 60 when no
 * such frame has come for fb_vrr_idle_ms. On the device a still screen still gets a frame some every
 * 50 ms (11-17: 20 a second, 48-51 ms), a drag some every 20-25 ms (40-50 a second): 30 ms tells them
 * apart, and the frames of a still screen neither raise the rate nor keep it up. (11-16: an average
 * under 12.5 ms was never reached; 11-17: any interval under 50 ms caught the still screen's frames
 * and the rate never came down.) The switch is the stock runtime command (samsung,vrr_tx_cmds:
 * 60 20, no wait; 60 00 back) and INTF1's line counter for that mode; the DSI link stays as it is
 * (the same rate for both modes). What iOS itself could say (selector 87, AnnounceNextSwapTimestamp;
 * displayMaxRefreshInterval) is not used yet: work/gap_audit/DPU_TEST.md.
 */
static TUNABLE(uint32_t, gRateActiveUs, "fb_vrr_active_us", 30000);
static TUNABLE(uint32_t, gRateIdleMs, "fb_vrr_idle_ms", 500);
static IOLock *         gRateLock;
static thread_call_t    gRateIdle;
static bool             gRateFast;              /* the panel at 120 now */
static uint64_t         gRateLast, gRateAvgUs;  /* the last frame's time, the average interval */
static uint32_t         gRateShort;             /* intervals under fb_vrr_active_us in a row */
static uint32_t         gRateUp, gRateDown, gRateFailed;

/* The panel to 120 (`fast`) or 60, with the line counter for it. With gRateLock held. */
static void
panelRateSet(bool fast)
{
	uint8_t freq[2] = { 0x60, (uint8_t) (fast ? 0x20 : 0x00) };
	uint32_t sync;

	if (fast == gRateFast) {
		return;
	}
	g120Sent = pong_panel_dcs(freq, sizeof(freq));    /* (USB `dpu`: the last switch's answer) */
	if (g120Sent != 0) {
		gRateFailed++;
		return;
	}
	if ((g120Sync[0] & (1u << 19)) && panelAlive("the refresh rate")) {
		sync = fast ? sync120(g120Sync[0]) : g120Sync[0];
		mdssWrite(MDSS_INTF1 + INTF_TEAR_SYNC_CONFIG_VSYNC, sync);
	}
	gRateFast = fast;
	if (fast) {
		gRateUp++;
	} else {
		gRateDown++;
	}
}

static void
panelRateIdle(thread_call_param_t, thread_call_param_t)
{
	IOLockLock(gRateLock);
	panelRateSet(false);
	gRateAvgUs = 0;
	IOLockUnlock(gRateLock);
}

static void
panelRateInit(void)
{
	g120Sync[0] = g120Sync[1] = mdssRead(MDSS_INTF1 + INTF_TEAR_SYNC_CONFIG_VSYNC);
	gRateLock = IOLockAlloc();
	gRateIdle = thread_call_allocate(panelRateIdle, NULL);
	IOLog("MiniIOMobileFramebuffer: dpu: fb_120hz=3: 60 Hz, 120 after two frame intervals under %u us, 60 %u ms after the last "
	    "(intf1 sync %#x)\n", gRateActiveUs, gRateIdleMs, g120Sync[0]);
}

/* A frame was put on the panel at `now` (fb_120hz=3). */
static void
panelRateFrame(uint64_t now)
{
	uint64_t us, deadline;
	bool moving;

	if (gRateLock == NULL || gRateIdle == NULL) {
		return;
	}
	IOLockLock(gRateLock);
	us = gRateLast != 0 ? micros(now) - micros(gRateLast) : 0;
	gRateLast = now;
	if (us != 0 && us < 200000) {
		gRateAvgUs = gRateAvgUs == 0 ? us : (gRateAvgUs * 3 + us) / 4;
	}
	gRateShort = us != 0 && us < gRateActiveUs ? gRateShort + 1 : 0;
	moving = gRateShort >= 2;
	if (moving) {
		panelRateSet(true);
	}
	IOLockUnlock(gRateLock);
	if (moving) {
		/* (back to 60: panelRateIdle(), fb_vrr_idle_ms after the last moving frame; a still screen's frames do not count) */
		clock_interval_to_deadline(gRateIdleMs, kMillisecondScale, &deadline);
		thread_call_enter_delayed(gRateIdle, deadline);
	}
}

/*
 * fb_vsync_lock=1 (default 0, z160): the refresh notifications CoreAnimation paces itself by (armVSync) and fb_beat
 * run at the panel's clock, not at exactly 1/refreshHz of ours. The panel's TE comes from its own oscillator; ours off
 * from it by x makes one frame in every 1/(120 x) s go out twice or not at all -- a stutter every so many seconds of
 * scrolling. Measured on INTF1's frame counter: while the TE rate (60/120) and the autorefresh count stay the same,
 * frames x count / rate is the time our clock should have seen; segments of 1 s or more (closed every 10 s) are summed
 * and the difference kept in millionths. Only the period changes, not the phase. USB `dpu`: the "vsync lock:" line.
 */
static TUNABLE(uint32_t, gVsyncLock, "fb_vsync_lock", 0);
static uint64_t         gLockActual, gLockExpected; /* over the segments: our clock's time, the panel's frames' (abs) */
static uint32_t         gLockSegments;
static int32_t          gLockPpm;                   /* our period longer by so many millionths (the panel is slower) */

static uint32_t
panelTeHz(void)
{
	if (g120Hz == 3) {
		return gRateFast ? 120 : 60;
	}
	return (g120Hz == 1 || g120Hz == 2) && g120Sent == 0 ? 120 : 60;
}

/* One look at INTF1's frame counter, from the refresh notification (about refreshHz a second, maybe more clients). */
static void
vsyncLockSample(void)
{
	static int busy;
	static uint32_t f0, pf, hz0, n0;
	static uint64_t t0, pt, onesec;
	uint32_t power[6], f, n, hz;
	uint64_t t;
	bool same;

	if (!gVsyncLock || __atomic_exchange_n(&busy, 1, __ATOMIC_ACQUIRE)) {
		return;
	}
	if (!dpuMap() || !dpuPowered(power)) {
		t0 = 0;
		__atomic_store_n(&busy, 0, __ATOMIC_RELEASE);
		return;
	}
	f = mdssRead(MDSS_INTF1 + INTF_FRAME_COUNT);
	n = mdssRead(MDSS_INTF1 + INTF_TEAR_AUTOREFRESH);
	n = (n & AUTOREFRESH_ON) ? n & 0xffff : 0;
	hz = panelTeHz();
	t = mach_absolute_time();
	if (onesec == 0) {
		nanoseconds_to_absolutetime(NSEC_PER_SEC, &onesec);
	}
	same = t0 != 0 && n == n0 && hz == hz0 && f >= pf;
	if (same) {
		pf = f;
		pt = t;
	}
	if (!same || t - t0 >= 10 * onesec) {
		/* the segment ends at the last sample of the same mode: counted when 1 s or longer */
		if (t0 != 0 && n0 != 0 && hz0 != 0 && pt - t0 >= onesec && pf > f0) {
			gLockActual += pt - t0;
			gLockExpected += (uint64_t) (pf - f0) * n0 * onesec / hz0;
			gLockSegments++;
			if (gLockExpected > 600 * onesec) {
				gLockActual /= 2;       /* (the last ten minutes or so count most) */
				gLockExpected /= 2;
			}
			if (gLockExpected >= 2 * onesec) {
				int64_t ppm = ((int64_t) gLockActual - (int64_t) gLockExpected) * 1000000 / (int64_t) gLockExpected;
				/* (beyond 2 % it is not the clock but a mode taken for another) */
				gLockPpm = ppm > 20000 || ppm < -20000 ? gLockPpm : (int32_t) ppm;
			}
		}
		f0 = pf = f;
		t0 = pt = t;
		hz0 = hz;
		n0 = n;
	}
	__atomic_store_n(&busy, 0, __ATOMIC_RELEASE);
}

/* One refresh at refreshHz, on the panel's clock with fb_vsync_lock. */
static uint64_t
vsyncPeriod(void)
{
	uint64_t period;

	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &period);
	if (gVsyncLock) {
		period = (uint64_t) ((int64_t) period + (int64_t) period * gLockPpm / 1000000);
	}
	return period;
}

/*
 * The panel's controller set up as the boot-args ask: 120 Hz, autorefresh, then the pipes that show the
 * framebuffer, the CTL path that has them, the scalers and the other buffers. Nothing is touched
 * unless fb_flip or fb_autorefresh is given.
 */
static void
panelInit(uint32_t rowBytes, uint32_t width, uint32_t height, uint32_t displayWidth, uint32_t displayHeight)
{
	uint64_t frontSize = (uint64_t) rowBytes * height, size, next;
	unsigned want;

	if (gFlip == 0 && gAutorefresh == 0 && g120Hz == 0 && gArIdle == 0) {
		return;
	}
	if ((uint64_t) vinfo.v_physaddr != PANEL_FRONT_PHYS || PANEL_FRONT_PHYS + frontSize > PANEL_RESERVED_END) {
		IOLog("MiniIOMobileFramebuffer: dpu: the framebuffer is at %#llx (%llu bytes), not the UEFI's: one buffer\n",
		    (unsigned long long) vinfo.v_physaddr, frontSize);
		return;
	}
	if (!dpuMap() || !panelAlive("start")) {
		IOLog("MiniIOMobileFramebuffer: dpu: the display block is without power or clock: not touched, one buffer\n");
		return;
	}
	if (g120Hz == 1 || g120Hz == 2) {
		panel120Hz();
	} else if (g120Hz == 3) {
		panelRateInit();                /* (60 Hz until frames come faster: panelRateFrame()) */
	}
	panelAutorefresh();
	if (gArIdle != 0) {
		panelArInit();                  /* (after the count fb_autorefresh / fb_120hz asked for: that is the one frames get) */
	}
	if (gFlip == 0) {
		return;
	}
	for (int p = 0; p < PANEL_PIPES; p++) {
		if (mdssRead(kPipeBase[p] + SSPP_SRC0_ADDR) == (uint32_t) PANEL_FRONT_PHYS) {
			if ((mdssRead(kPipeBase[p] + SSPP_SRC_YSTRIDE0) & 0xffff) != rowBytes) {
				IOLog("MiniIOMobileFramebuffer: dpu: %s fetches the framebuffer with rows of %u bytes, not %u: one buffer\n",
				    kPipeName[p], mdssRead(kPipeBase[p] + SSPP_SRC_YSTRIDE0) & 0xffff, rowBytes);
				gPipes = 0;
				break;
			}
			gPipes |= 1u << p;
			gPipeFlush |= kPipeFlush[p];
		}
	}
	/* the CTL path whose mixers take those pipes: the first active one (the firmware has one) */
	for (int n = 0; n < 6 && gCtl < 0; n++) {
		if (mdssRead(MDSS_CTL(n) + CTL_INTF_ACTIVE) != 0 || mdssRead(MDSS_CTL(n) + CTL_TOP) != 0) {
			gCtl = n;
		}
	}
	if (gPipes == 0 || gCtl < 0) {
		IOLog("MiniIOMobileFramebuffer: dpu: no pipe shows the framebuffer as it is (pipes %#x ctl %d): one buffer\n", gPipes, gCtl);
		return;
	}
	gHwScale = gHwScaleArg && (displayWidth != width || displayHeight != height) &&
	    panelScaled(displayWidth, displayHeight, width, height);
	/* the other buffers: at the display's size when the pipes scale, where they fit in Display Reserved, else in the kernel's memory */
	size = (uint64_t) rowBytes * (gHwScale ? displayHeight : height);
	gPanelPhys[0] = PANEL_FRONT_PHYS;
	gPanelVirt[0] = (uint8_t *) vinfo.v_baseaddr;
	gPanelBuffers = 1;
	next = (PANEL_FRONT_PHYS + frontSize + 0xfffffull) & ~0xfffffull;
	want = gFlip >= 3 ? 3 : 2;
	while (gPanelBuffers < want) {
		uint64_t phys = 0, mapped = (size + PAGE_MASK) & ~(uint64_t) PAGE_MASK;
		uint8_t * virt = NULL;

		if (next + mapped <= PANEL_DFPS_DATA) {
			/* (megabytes: more than the kernel's I/O map holds, which ml_io_map() takes from) */
			virt = (uint8_t *) ml_io_map_unmappable((vm_offset_t) next, (vm_size_t) mapped, PANEL_WIMG_WCOMB);
			phys = next;
			next += mapped;
		} else {
			/* one piece under 4 GB (the pipes' address registers have 32 bits), kept for good */
			IOBufferMemoryDescriptor * buffer = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
			    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache, size, 0x00000000fffff000ull);

			if (buffer != NULL && buffer->getPhysicalSegment(0, NULL, kIOMemoryMapperNone) + size <= 0x100000000ull) {
				phys = buffer->getPhysicalSegment(0, NULL, kIOMemoryMapperNone);
				virt = (uint8_t *) buffer->getBytesNoCopy();
			} else {
				OSSafeReleaseNULL(buffer);
			}
		}
		if (virt == NULL) {
			IOLog("MiniIOMobileFramebuffer: dpu: no memory for buffer %u (%llu bytes)\n", gPanelBuffers, size);
			break;
		}
		gPanelPhys[gPanelBuffers] = phys;
		gPanelVirt[gPanelBuffers] = virt;
		gPanelBuffers++;
	}
	if (gPanelBuffers < 2) {
		gHwScale = false;
		IOLog("MiniIOMobileFramebuffer: dpu: one buffer\n");
		return;
	}
	gShown = gNewest = 0;
	gPending = -1;
	gFlipping = true;
	IOLog("MiniIOMobileFramebuffer: dpu: the framebuffer is fetched by pipes %#x (ctl%d, flush bits %#x); frames are drawn into "
	    "another buffer and flipped to at a frame's start: %u buffers at %#llx %#llx %#llx, %s\n", gPipes, gCtl, gPipeFlush,
	    gPanelBuffers, gPanelPhys[0], gPanelPhys[1], gPanelPhys[2], gHwScale ? "scaled by the pipes" : "at the panel's size");
}

/*
 * USB `dpu`: what the controller is doing, read only -- its clocks, the CTL paths, the mixers, the
 * eight pipes (which fetch the framebuffer, with what rows and format), INTF1 and INTF2 with their
 * tear check (0x280 0x284 0x288 0x28c 0x294 0x298 0x2a0 0x2a4 0x2b0 0x2b4: vsync_sel, en, sync, height,
 * init, read pointer, start, rd_ptr_irq, write pointer, autorefresh), their frame counts 100 ms apart,
 * and the flipping's state.
 */
static size_t
dpuReport(char * out, size_t cap)
{
	static const uint16_t kTear[] = { 0x280, 0x284, 0x288, 0x28c, 0x294, 0x298, 0x2a0, 0x2a4, 0x2b0, 0x2b4 };
	uint32_t now[6], frames[2][2];
	uint64_t times[2], us;
	size_t at = 0;

#define DPU_SAY(...) do { if (at < cap) { int said = snprintf(out + at, cap - at, __VA_ARGS__); at += said > 0 ? (size_t) said : 0; } } while (0)
	DPU_SAY("dpu: fb %#llx %ux%u rowbytes %u; fb_flip %u fb_hwscale %u fb_autorefresh %u\n", (unsigned long long) vinfo.v_physaddr,
	    (unsigned) vinfo.v_width, (unsigned) vinfo.v_height, (unsigned) vinfo.v_rowbytes, gFlip, gHwScaleArg, gAutorefresh);
	if (!dpuMap()) {
		DPU_SAY("dpu: not mapped\n");
		return at;
	}
	bool on = dpuPowered(now);
	DPU_SAY("clk: gcc disp_ahb %x, dispcc mdss_gdsc %x ahb %x mdp %x vsync %x pclk0 %x\n", now[0], now[1], now[2], now[3], now[4],
	    now[5]);
	if (!on) {
		DPU_SAY("dpu: the display block is without power or clock: not read\n");
		return at;
	}
	DPU_SAY("mdss rev %x mdp rev %x vsync_sel %x\n", mdssRead(0), mdssRead(MDP_TOP), mdssRead(MDP_TOP + MDP_VSYNC_SEL));
	for (int n = 0; n < 6; n++) {
		uint32_t c = MDSS_CTL(n), top = mdssRead(c + CTL_TOP), intf = mdssRead(c + CTL_INTF_ACTIVE);

		if (n != 0 && top == 0 && intf == 0) {
			continue;
		}
		DPU_SAY("ctl%d layer %x %x %x %x %x %x ext %x %x top %x flush %x intf %x pipes %x\n", n, mdssRead(c), mdssRead(c + 4),
		    mdssRead(c + 8), mdssRead(c + 0xc), mdssRead(c + 0x10), mdssRead(c + 0x24), mdssRead(c + 0x40), mdssRead(c + 0x44), top,
		    mdssRead(c + CTL_FLUSH), intf, mdssRead(c + CTL_FETCH_PIPE_ACTIVE));
	}
	DPU_SAY("lm op/out:");
	for (int n = 0; n < 6; n++) {
		DPU_SAY(" %x/%x", mdssRead(MDSS_LM(n)), mdssRead(MDSS_LM(n) + 4));
	}
	DPU_SAY("\n");
	for (int p = 0; p < PANEL_PIPES; p++) {
		uint32_t b = kPipeBase[p];

		DPU_SAY("%s src %x xy %x out %x oxy %x addr %x stride %x fmt %x op %x", kPipeName[p], mdssRead(b + SSPP_SRC_SIZE),
		    mdssRead(b + 0x08), mdssRead(b + SSPP_OUT_SIZE), mdssRead(b + SSPP_OUT_XY), mdssRead(b + SSPP_SRC0_ADDR),
		    mdssRead(b + SSPP_SRC_YSTRIDE0), mdssRead(b + SSPP_SRC_FORMAT), mdssRead(b + 0x38));
		if (p < 4) {
			DPU_SAY(" qseed %x op %x", mdssRead(b + SSPP_SCALER), mdssRead(b + SSPP_SCALER + 4));      /* (the DMA pipes have none) */
		}
		DPU_SAY("\n");
	}
	for (int i = 1; i <= 2; i++) {
		uint32_t b = MDSS_INTF(i);

		DPU_SAY("intf%d en %x cfg %x frame %u line %u tear", i, mdssRead(b), mdssRead(b + 4), mdssRead(b + INTF_FRAME_COUNT),
		    mdssRead(b + INTF_LINE_COUNT));
		for (unsigned r = 0; r < sizeof(kTear) / sizeof(kTear[0]); r++) {
			DPU_SAY(" %x", mdssRead(b + kTear[r]));
		}
		DPU_SAY("\n");
	}
	for (int k = 0; k < 2; k++) {
		if (k == 1) {
			IODelay(100 * 1000);
			if (!dpuPowered(now)) {
				DPU_SAY("dpu: power or clock gone in 100 ms\n");
				return at;
			}
		}
		frames[k][0] = mdssRead(MDSS_INTF(1) + INTF_FRAME_COUNT);
		frames[k][1] = mdssRead(MDSS_INTF(2) + INTF_FRAME_COUNT);
		times[k] = mach_absolute_time();
	}
	us = micros(times[1]) - micros(times[0]);
	DPU_SAY("frames in %llu us: intf1 +%u (%llu.%llu a second), intf2 +%u (%llu.%llu)\n", us, frames[1][0] - frames[0][0],
	    us ? (uint64_t) (frames[1][0] - frames[0][0]) * 1000000 / us : 0, us ? (uint64_t) (frames[1][0] - frames[0][0]) * 10000000 / us % 10 : 0,
	    frames[1][1] - frames[0][1], us ? (uint64_t) (frames[1][1] - frames[0][1]) * 1000000 / us : 0,
	    us ? (uint64_t) (frames[1][1] - frames[0][1]) * 10000000 / us % 10 : 0);
	DPU_SAY("flip: %s, %u buffers %llx %llx %llx, pipes %x ctl %d flush bits %x, scaled %d/%d, shown %d pending %d newest %d; "
	    "%u flips, %u in place of one not taken\n", gFlipping ? "on" : "off", gPanelBuffers, gPanelPhys[0], gPanelPhys[1], gPanelPhys[2],
	    gPipes, gCtl, gPipeFlush, gHwScale, gScaled, gShown, gPending, gNewest, gStatFlips, gStatReplaced);
	DPU_SAY("flips since boot %u: stuck %u, waited (panel sent nothing) %u, drawn over (no free buffer) %u, latch timeouts %u; "
	    "flush now %x, intf1 frames since the pending flip %u%s%s\n", gFlipTotal, gFlipStuck, gFlipWaited, gFlipNoFree, gLatchTimeouts,
	    gCtl >= 0 ? mdssRead(MDSS_CTL(gCtl) + CTL_FLUSH) : 0, gPending >= 0 ? mdssRead(MDSS_INTF1 + INTF_FRAME_COUNT) - gPendingFrame : 0,
	    gFlipWhy[0] ? "; stopped: " : "", gFlipWhy);
	DPU_SAY("last 5 s report: %u frames in %u ms, %u us each in the driver; %u flips, %u replaced; the panel was sent %u frames\n",
	    gLastReport[0], gLastReport[1], gLastReport[2], gLastReport[3], gLastReport[4], gLastReport[5]);
	DPU_SAY("frame times: under 10 ms %u, 18 %u, 26 %u, 35 %u, longer %u (longest %u ms); half under %u ms, 95 in 100 under %u; "
	    "%u pauses | GPU wait %u us a frame; %u waited %u us for the beat; %u held %u lost %u late | panel frames over %u ms\n",
	    gFrameReport[0], gFrameReport[1], gFrameReport[2], gFrameReport[3], gFrameReport[4], gFrameReport[5], gFrameReport[6],
	    gFrameReport[7], gFrameReport[8], gFrameReport[9], gFrameReport[10], gFrameReport[11], gFrameReport[12], gFrameReport[13],
	    gFrameReport[14], gFrameReport[15]);
	uint64_t lockNs;
	absolutetime_to_nanoseconds(gLockExpected, &lockNs);
	DPU_SAY("vsync lock: fb_vsync_lock %u, our period %+d ppm, from %u segments (%llu ms of frames), TE %u Hz now\n", gVsyncLock,
	    gLockPpm, gLockSegments, lockNs / NSEC_PER_MSEC, panelTeHz());
	DPU_SAY("ar idle: fb_ar_idle %u off %u after %u ms; count %u while frames come, %u now; %u down %u up\n", gArIdle, gArOff,
	    gArIdleMs, gArActive, gArNow, gArDowns, gArUps);
	DPU_SAY("120hz: fb_120hz %u, DCS 60 20 answer %d, intf1 sync_config_vsync %x -> %x now %x; adaptive: at %s, %u up %u down %u failed, "
	    "frames every %llu us\n", g120Hz, g120Sent, g120Sync[0], g120Sync[1], mdssRead(MDSS_INTF1 + INTF_TEAR_SYNC_CONFIG_VSYNC),
	    gRateFast ? "120" : "60", gRateUp, gRateDown, gRateFailed, gRateAvgUs);
	DPU_SAY("color: fb_color %u, scopes %x, inverted %d, remap %llu, %s; 8.8 matrix %d %d %d / %d %d %d / %d %d %d, offsets %d %d %d; %u SetMatrix calls\n",
	    gColor, gColorScopes, gColorInvert, gColorRemap, gColorActive ? "applied" : "identity", gColorQ[0], gColorQ[1], gColorQ[2],
	    gColorQ[3], gColorQ[4], gColorQ[5], gColorQ[6], gColorQ[7], gColorQ[8], gColorQ[9], gColorQ[10], gColorQ[11], gColorCalls);
#undef DPU_SAY
	return at;
}

extern "C" int pong_dpu_usb(char * reply, size_t cap);

extern "C" int
pong_dpu_usb(char * reply, size_t cap)
{
	if (reply == NULL || cap == 0) {
		return 0;
	}
	reply[0] = '\0';
	dpuReport(reply, cap);
	return (int) strlen(reply);
}

static bool
setNumber(OSDictionary * dict, const char * key, uint64_t value)
{
	OSNumber * n = OSNumber::withNumber(value, 32);
	bool added = false;

	if (n != NULL) {
		added = dict->setObject(key, n);
		n->release();
	}
	return added;
}

/*
 * The modes of the display, the way CoreAnimation reads them (the properties TimingElements
 * and ColorElements; without a mode it draws nothing). One timing, the panel's size at
 * refreshHz() (120 Hz; boot-arg fb_hz=60 or 90), with one colour mode, 8-bit RGB. The identifiers are what "the current mode"
 * (block 0x40; 0x41 for 24C101) answers with.
 */
#define kFBTimingID     1
#define kFBColorID      1

bool
IOMobileFramebuffer::publishModes(void)
{
	OSDictionary * timing = OSDictionary::withCapacity(8);
	OSDictionary * horizontal = OSDictionary::withCapacity(4);
	OSDictionary * vertical = OSDictionary::withCapacity(4);
	OSDictionary * color = OSDictionary::withCapacity(8);
	OSArray * timings = OSArray::withCapacity(1);
	OSArray * colors = OSArray::withCapacity(1);
	const uint32_t rate = refreshHz() << 16;                /* 16.16 fixed point */
	bool success = false;

	if (timing == NULL || horizontal == NULL || vertical == NULL || color == NULL || timings == NULL || colors == NULL) {
		goto out;
	}
	if (!setNumber(color, "ID", kFBColorID) ||
	    !setNumber(color, "PixelEncoding", 0) ||             /* RGB 4:4:4 */
	    !setNumber(color, "Depth", 8) || !setNumber(color, "Colorimetry", 1) ||
	    !setNumber(color, "EOTF", 1) || !setNumber(color, "DynamicRange", 0) ||
	    !setNumber(color, "Score", 1) || !color->setObject("IsVirtual", kOSBooleanFalse) ||
	    !colors->setObject(color) ||
	    !setNumber(horizontal, "Active", fWidth) || !setNumber(horizontal, "Total", fWidth) ||
	    !setNumber(horizontal, "SyncRate", rate) || !setNumber(horizontal, "PreciseSyncRate", rate) ||
	    !setNumber(vertical, "Active", fHeight) || !setNumber(vertical, "Total", fHeight) ||
	    !setNumber(vertical, "SyncRate", rate) || !setNumber(vertical, "PreciseSyncRate", rate) ||
	    !setNumber(timing, "ID", kFBTimingID) || !setNumber(timing, "Score", 1) ||
	    !timing->setObject("IsVirtual", kOSBooleanFalse) || !timing->setObject("IsOverscanned", kOSBooleanFalse) ||
	    !timing->setObject("HorizontalAttributes", horizontal) || !timing->setObject("VerticalAttributes", vertical) ||
	    !timing->setObject("ColorModes", colors) || !timings->setObject(timing)) goto out;
	if (!setProperty("TimingElements", timings)) goto out;
	if (!setProperty("ColorElements", colors)) {
		removeProperty("TimingElements");
		goto out;
	}
	success = true;
out:
	OSSafeReleaseNULL(timings);
	OSSafeReleaseNULL(colors);
	OSSafeReleaseNULL(timing);
	OSSafeReleaseNULL(horizontal);
	OSSafeReleaseNULL(vertical);
	OSSafeReleaseNULL(color);
	return success;
}

/* Only used before any presenter/helper has been launched. */
bool
IOMobileFramebuffer::failStart(IOService * provider)
{
	if (fStartingDisplayNode != NULL) {
		fStartingDisplayNode->detachAll(gIODTPlane);
		fStartingDisplayNode->release();
		fStartingDisplayNode = NULL;
	}
	/* (allocated at the boot framebuffer's width: fPanelWidth may be the display's since, see start()) */
	if (fColumn != NULL) { IODelete(fColumn, uint32_t, vinfo.v_width); fColumn = NULL; }
	if (fColumnWeight != NULL) { IODelete(fColumnWeight, uint16_t, vinfo.v_width); fColumnWeight = NULL; }
	for (unsigned i = 0; i < 8; i++) {
		if (fColorRows[i] != NULL) { IODelete(fColorRows[i], uint32_t, vinfo.v_width); fColorRows[i] = NULL; }
	}
	if (fHelperLock != NULL) { IOLockFree(fHelperLock); fHelperLock = NULL; }
	if (fSwapLock != NULL) { IOLockFree(fSwapLock); fSwapLock = NULL; }
	if (fLock != NULL) { IOLockFree(fLock); fLock = NULL; }
	IOService::stop(provider);
	return false;
}

bool
IOMobileFramebuffer::start(IOService * provider)
{
	thread_t thread;

	if (!IOService::start(provider)) {
		return false;
	}
	uint32_t gpuOnly = 0;
	PE_parse_boot_argn("pong_gpu_only", &gpuOnly, sizeof(gpuOnly));
	fGpuOnly = gpuOnly != 0;
	if (vinfo.v_baseaddr == 0 || vinfo.v_width == 0 || vinfo.v_height == 0 || vinfo.v_depth != 32) {
		IOLog("MiniIOMobileFramebuffer: no usable boot framebuffer (%ux%u, depth %u)\n", vinfo.v_width, vinfo.v_height,
		    vinfo.v_depth);
		return false;
	}
	if (vinfo.v_width > 16384 || vinfo.v_height > 16384 ||
	    vinfo.v_rowbytes < vinfo.v_width * 4 ||
	    (uint64_t)vinfo.v_baseaddr > ~0ULL - (uint64_t)vinfo.v_rowbytes * vinfo.v_height) {
		IOLog("MiniIOMobileFramebuffer: invalid boot framebuffer range\n");
		return false;
	}
	fBase = (uint8_t *) vinfo.v_baseaddr;
	fPanelWidth = vinfo.v_width;
	fPanelHeight = vinfo.v_height;
	fRowBytes = vinfo.v_rowbytes;
	fLock = IOLockAlloc();
	fSwapLock = IOLockAlloc();
	fHelperLock = IOLockAlloc();
	fColumn = IONewZero(uint32_t, vinfo.v_width);
	fColumnWeight = IONewZero(uint16_t, vinfo.v_width);
	if (!fLock || !fSwapLock || !fHelperLock || !fColumn || !fColumnWeight) {
		IOLog("MiniIOMobileFramebuffer: no memory for display state\n");
		return failStart(provider);
	}
	fThreads = gThreads >= 1 && gThreads <= 8 ? gThreads : 1;
	if (gColor) {
		/* fb_color: a row for each of the fThreads drawers (see drawRows()); without them the matrix is not applied */
		for (unsigned i = 0; i < fThreads; i++) {
			fColorRows[i] = IONewZero(uint32_t, vinfo.v_width);
		}
		colorRecompute();
		IOLog("MiniIOMobileFramebuffer: fb_color=%u: colour matrix, inverted colours and remap accepted, applied as frames are copied\n",
		    gColor);
	}
#if XNU_PONG_ADRENO_PLATFORM
	pong_scanout_initialize((uint64_t)fBase,(size_t)fRowBytes*fPanelHeight,
	    fRowBytes,fPanelWidth,fPanelHeight);
#endif
	fWidth = gFBWidth ? gFBWidth : fPanelWidth;
	fHeight = gFBHeight ? gFBHeight : fPanelHeight;
	uint32_t nativeScale = kFBDefaultScale;
	IORegistryEntry * chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
	if (chosen != NULL) {
		OSData * data = OSDynamicCast(OSData, chosen->getProperty("display-scale"));
		uint32_t scale = 0;
		if (data != NULL && data->getLength() == sizeof(scale)) {
			memcpy(&scale, data->getBytesNoCopy(), sizeof(scale));
			if (scale >= 1 && scale <= 8) nativeScale = scale;
		}
		chosen->release();
	}
	if (gFBScale != 0 && gFBScale != nativeScale) {
		static const char * const places[][2] = { { "/chosen", "display-scale" }, { "/product", "artwork-scale-factor" } };
		uint32_t scale = gFBScale;
		uint64_t width = (uint64_t) fPanelWidth * scale / nativeScale;
		uint64_t height = (uint64_t) fPanelHeight * scale / nativeScale;

		if (scale <= 8 && width != 0 && height != 0 && width <= 16384 && height <= 16384) {
			fWidth = (uint32_t) width;
			fHeight = (uint32_t) height;
			/* Keep the published logical size and MobileGestalt scale in agreement. */
			for (unsigned i = 0; i < sizeof(places) / sizeof(places[0]); i++) {
				IORegistryEntry * node = IORegistryEntry::fromPath(places[i][0], gIODTPlane);
				if (node != NULL) {
					node->setProperty(places[i][1], &scale, sizeof(scale));
					node->release();
				}
			}
		} else {
			IOLog("MiniIOMobileFramebuffer: invalid fbscale=%u; retain native workspace\n", scale);
		}
	}
	if (!pong_mmio_quiet) {
		panelInit(fRowBytes, fPanelWidth, fPanelHeight, fWidth, fHeight);
	}
	if (gHwScale) {
		/* (the pipes scale the frames to the panel: here they are drawn at the display's size, into its top left) */
		IOLog("MiniIOMobileFramebuffer: the panel's %ux%u is scaled to by its pipes\n", fPanelWidth, fPanelHeight);
		fPanelWidth = fWidth;
		fPanelHeight = fHeight;
	}
	fDiff = gDiff != 0;
	fDiffLeft = fDiffTop = ~0u;
	IOLog("MiniIOMobileFramebuffer: display %ux%u on a panel of %ux%u (%u bytes per row)\n", fWidth, fHeight,
	    fPanelWidth, fPanelHeight, fRowBytes);

	if (!setProperty(kIOUserClientClassKey, "IOMobileFramebufferUserClient") ||
	    !setProperty("PongSoftwareRenderer", kOSBooleanTrue) || !publishModes()) {
		IOLog("MiniIOMobileFramebuffer: incomplete display mode; service not published\n");
		return failStart(provider);
	}
	/* Pong REC DRM and its selected NT37705 timing expose 1080x2412 at
	 * 120/90/60 Hz. Publish the native CoreAnimation heartbeat contract as
	 * well as IOMFB mode timing; without it AppleDisplay retains its 60 Hz
	 * minimum despite a faster synthetic vsync timer. A fixed step does not
	 * claim APT/VRR that this framebuffer does not implement. */
	OSDictionary *refresh = OSDictionary::withCapacity(2);
	OSNumber *interval = OSNumber::withNumber((1ULL << 32) / refreshHz(), 32);
	OSNumber *step = OSNumber::withNumber(0ULL, 32);
	if (!refresh || !interval || !step) {
		OSSafeReleaseNULL(interval); OSSafeReleaseNULL(step); OSSafeReleaseNULL(refresh);
		return failStart(provider);
	}
	refresh->setObject("displayMinRefreshInterval", interval);
	refresh->setObject("displayRefreshStepMachTime", step);
	setProperty("IOMFBDisplayRefresh", refresh);
	OSSafeReleaseNULL(interval); OSSafeReleaseNULL(step); OSSafeReleaseNULL(refresh);
	IOLog("MiniIOMobileFramebuffer: fixed refresh %u Hz, %ux%u panel mode; GPU frame rate observed separately\n", refreshHz(), fPanelWidth, fPanelHeight);
	fStartingDisplayNode = createDisplayNode();
	if (fStartingDisplayNode == NULL) {
		IOLog("MiniIOMobileFramebuffer: incomplete display DT node; service not published\n");
		return failStart(provider);
	}
	/* All fallible display-state setup finishes before persistent workers
	 * start. A failed mode/allocation must leave neither orphan threads nor
	 * a registered display with incomplete properties. */
	if (kernel_thread_start(&IOMobileFramebuffer::presenterMain, this, &thread) != KERN_SUCCESS) {
		IOLog("MiniIOMobileFramebuffer: no thread to put frames on the panel with\n");
		return failStart(provider);
	}
	thread_set_thread_name(thread, "frames to the panel");
	thread_deallocate(thread);
	for (unsigned i = 0; i + 1 < fThreads; i++) {
		if (kernel_thread_start(&IOMobileFramebuffer::helperMain, this, &thread) != KERN_SUCCESS) {
			fThreads = i + 1;
			break;
		}
		thread_set_thread_name(thread, "frames to the panel: a helper");
		thread_deallocate(thread);
	}
	setName("disp0");
	registerService();
	fStartingDisplayNode->release(); /* the DT plane retains the committed node */
	fStartingDisplayNode = NULL;
	return true;
}

MiniIOSurface *
IOMobileFramebuffer::defaultSurface(void)
{
	IOLockLock(fLock);
	if (fDefaultSurface == NULL) {
		fDefaultSurface = MiniIOSurfaceCreateSimple(fWidth, fHeight, FOURCC('B', 'G', 'R', 'A'));
	}
	IOLockUnlock(fLock);
	return fDefaultSurface;
}

/*
 * Two pixels mixed: `w` of 256 of the second. Two of the four channels at a time, in one word.
 */
static inline uint32_t
blend(uint32_t a, uint32_t b, uint32_t w)
{
	uint32_t rb = ((a & 0xff00ff) * (256 - w) + (b & 0xff00ff) * w) >> 8 & 0xff00ff;
	uint32_t ga = ((a >> 8 & 0xff00ff) * (256 - w) + (b >> 8 & 0xff00ff) * w) & 0xff00ff00;

	return rb | ga;
}

/*
 * Where the middle of the `i`th of `out` pixels falls among `in` of them, in 256ths of a pixel,
 * kept within the first and the last.
 */
static inline int64_t
sample_at(int64_t i, int64_t in, int64_t out)
{
	int64_t at = ((2 * i + 1) * in - out) * 128 / out;

	return at < 0 ? 0 : at > (in - 1) * 256 ? (in - 1) * 256 : at;
}

/*
 * The rows of one layer, from `y0` to `y1` (panel rows), as drawLayer() has worked them out:
 * scaling a whole frame takes one processor some 9 ms, so with boot-arg fb_threads=N it is shared
 * out between N of them, each with rows of its own and a row of blending of its own.
 */
struct RowJob {
	const uint8_t * pixels;
	uint32_t        stride;
	int32_t         sx, sy, sw, sh, px0, py0, px1, py1, cx0, cx1;
	bool            filter, unscaled;
};

void
IOMobileFramebuffer::drawRows(const RowJob * job, int32_t y0, int32_t y1, uint32_t * blendRow, uint32_t * colorRow)
{
	const uint8_t * pixels = job->pixels;
	uint32_t stride = job->stride;
	int32_t sx = job->sx, sy = job->sy, sw = job->sw, sh = job->sh;
	int32_t px0 = job->px0, py0 = job->py0, px1 = job->px1, py1 = job->py1, cx0 = job->cx0, cx1 = job->cx1;
	bool filter = job->filter;
	/* Clip before the loop: a translated layer can have millions of rows
	 * outside the panel. Empty horizontal clips must not index fColumn. */
	if (y0 < 0) y0 = 0;
	if (y1 > (int32_t) fPanelHeight) y1 = (int32_t) fPanelHeight;
	if (y0 >= y1 || cx0 >= cx1) return;
	/* fb_color: a row is made in `colorRow` (cached, indexed as the panel's) and goes through the matrix into the panel's memory */
	bool color = gColorActive && colorRow != NULL;

	for (int32_t y = y0; y < y1; y++) {
		const uint32_t * from;
		uint32_t * to, * panel;

		panel = (uint32_t *) (fBase + (size_t) y * fRowBytes);
		to = color ? colorRow : panel;
		if (job->unscaled) {
			/* not scaled at all */
			const uint32_t *row = (const uint32_t *)(pixels + (size_t)(sy + y - py0) * stride) + sx;
			for (int32_t x=0;x<sw;x++) to[px0+x]=row[x] | 0xff000000u;
			if (color) colorApply(panel, colorRow, px0, px0 + sw);
			continue;
		}
		if (filter) {
			int64_t at = sample_at(y - py0, sh, py1 - py0);
			uint32_t row = (uint32_t) (at >> 8), weight = (uint32_t) (at & 255);
			const uint32_t * upper = (const uint32_t *) (pixels + (size_t) (sy + row) * stride) + sx;

			if (weight == 0 || row + 1 >= (uint32_t) sh) {
				from = upper;
			} else {
				const uint32_t * lower = (const uint32_t *) (pixels + (size_t) (sy + row + 1) * stride) + sx;
				uint32_t first = fColumn[cx0], last = fColumn[cx1 - 1] + 1 < (uint32_t) sw ? fColumn[cx1 - 1] + 1 : fColumn[cx1 - 1];

				uint32_t * __restrict mixed = blendRow;

				for (uint32_t c = first; c <= last; c++) {
					uint32_t a = upper[c], b = lower[c];

					mixed[c] = a == b ? a : blend(a, b, weight);           /* (most of a screen is the same as next to it) */
				}
				from = blendRow;
			}
		} else {
			from = (const uint32_t *) (pixels + (size_t) (sy + (int64_t) (y - py0) * sh / (py1 - py0)) * stride);
		}
		if (fDiff) {
			for (int32_t x = cx0; x < cx1; x++) {
				uint32_t value = filter ? blend(from[fColumn[x]], from[fColumn[x] + (fColumnWeight[x] != 0)], fColumnWeight[x]) :
				    from[fColumn[x]];

				if (to[x] != value) {
					fDiffPixels++;
					fDiffLeft = (uint32_t) x < fDiffLeft ? (uint32_t) x : fDiffLeft;
					fDiffRight = (uint32_t) x > fDiffRight ? (uint32_t) x : fDiffRight;
					fDiffTop = (uint32_t) y < fDiffTop ? (uint32_t) y : fDiffTop;
					fDiffBottom = (uint32_t) y > fDiffBottom ? (uint32_t) y : fDiffBottom;
				}
			}
		}
		if (filter) {
			const uint32_t * __restrict column = fColumn + cx0;
			const uint16_t * __restrict weights = fColumnWeight + cx0;
			uint32_t * __restrict out = to + cx0;

			for (uint32_t i = 0, n = (uint32_t) (cx1 - cx0); i < n; i++) {
				uint32_t c = column[i], w = weights[i], a = from[c];

				out[i] = (w == 0 || a == from[c + 1] ? a : blend(a, from[c + 1], w)) | 0xff000000u;
			}
		} else {
			for (int32_t x = cx0; x < cx1; x++) {
				to[x] = from[fColumn[x]] | 0xff000000u;
			}
		}
		if (color) {
			colorApply(panel, colorRow, cx0, cx1);
		}
	}
}

/* A helper of the scaling (fb_threads): waits for rows to do, does them, says so. */
void
IOMobileFramebuffer::helperMain(void * self, wait_result_t result __unused)
{
	IOMobileFramebuffer * fb = (IOMobileFramebuffer *) self;
	unsigned index;
	uint64_t done = 0;

	IOLockLock(fb->fHelperLock);
	index = fb->fHelpersStarted++;
	IOLockUnlock(fb->fHelperLock);
	for (;;) {
		const RowJob * job;
		int32_t rows, y0, y1;
		uint32_t * blend;

		IOLockLock(fb->fHelperLock);
		while (fb->fHelperGeneration == done) {
			IOLockSleep(fb->fHelperLock, &fb->fHelperGeneration, THREAD_UNINT);
		}
		done = fb->fHelperGeneration;
		job = fb->fHelperJob;
		IOLockUnlock(fb->fHelperLock);
		/* share index + 1 of fThreads (the presenter takes share 0) */
		int32_t first = job->py0 < 0 ? 0 : job->py0;
		int32_t last = job->py1 > (int32_t) fb->fPanelHeight ? (int32_t) fb->fPanelHeight : job->py1;
		rows = last - first;
		y0 = first + (int32_t) ((int64_t) rows * (index + 1) / fb->fThreads);
		y1 = first + (int32_t) ((int64_t) rows * (index + 2) / fb->fThreads);
		blend = fb->fHelperBlend[index];
		fb->drawRows(job, y0, y1, blend, fb->fColorRows[index + 1]);
		IOLockLock(fb->fHelperLock);
		fb->fHelpersBusy--;
		if (fb->fHelpersBusy == 0) {
			IOLockWakeup(fb->fHelperLock, &fb->fHelpersBusy, true);
		}
		IOLockUnlock(fb->fHelperLock);
	}
}

/* Called under fLock, only after a usable first layer has been validated.
 * Releasing the console stops subsequent characters; it does not erase old
 * glyphs outside the first layer's dirty rectangle. Clear the full panel once
 * after the console has stopped, before any UI pixels are written. The normal
 * console path still records ramoops before checking disableConsoleOutput. */
void
IOMobileFramebuffer::beginGraphics(void)
{
	if (fGraphics) return;
	IOLog("MiniIOMobileFramebuffer: first visible frame; releasing boot console\n");
	PE_initialize_console(NULL, kPEGraphicsMode);
	PE_initialize_console(NULL, kPEReleaseScreen);
	for (uint32_t y = 0; y < fPanelHeight; y++) {
		uint32_t *row=(uint32_t *)(fBase + (size_t)y * fRowBytes);
					for (uint32_t x=0;x<fPanelWidth;x++) row[x]=0xff000000u;
	}
	fGraphics = true;
}

/*
 * Put a rectangle of a 32-bit surface on the screen. `dst` is in display coordinates; the
 * panel may be of another size, and the layer itself may be scaled: both are done in one
 * step, bilinear (or nearest neighbour: fb_filter=0).
 */
void
IOMobileFramebuffer::drawLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst)
{
	if (!canDrawLinearBGRA(s)) return;
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	int32_t px0, py0, px1, py1, cx0, cx1;
	bool filter = gFilter != 0;
	RowJob job;

	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) s->info.width;
		sh = (int32_t) s->info.height;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || fWidth == 0 || fHeight == 0 ||
	    sx < 0 || sy < 0 || (uint64_t) sx + (uint32_t) sw > s->info.width ||
	    (uint64_t) sy + (uint32_t) sh > s->info.height) {
		return;
	}
	/* Preserve the unclipped transform for sampling, without overflowing
	 * 32-bit endpoint additions or narrowing a large off-screen position. */
	int64_t left = (int64_t) dx * fPanelWidth / fWidth;
	int64_t top = (int64_t) dy * fPanelHeight / fHeight;
	int64_t right = ((int64_t) dx + dw) * fPanelWidth / fWidth;
	int64_t bottom = ((int64_t) dy + dh) * fPanelHeight / fHeight;
	if (right <= left || bottom <= top || right <= 0 || bottom <= 0 ||
	    left >= fPanelWidth || top >= fPanelHeight ||
	    left < INT32_MIN || top < INT32_MIN || right > INT32_MAX || bottom > INT32_MAX ||
	    right - left > INT32_MAX || bottom - top > INT32_MAX) {
		return;
	}
	px0 = (int32_t) left;
	py0 = (int32_t) top;
	px1 = (int32_t) right;
	py1 = (int32_t) bottom;
	cx0 = px0 < 0 ? 0 : px0;
	cx1 = px1 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : px1;
	int32_t visibleY0 = py0 < 0 ? 0 : py0;
	int32_t visibleY1 = py1 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : py1;
	if (cx0 >= cx1 || visibleY0 >= visibleY1) return;
	beginGraphics();
	/* (blending, a row of the picture mixed from two: room for it, for every one who draws rows) */
	if (filter && fBlendRowSize < (uint32_t) sw) {
		uint32_t capacity = (uint32_t) sw;
		uint32_t * row = IONew(uint32_t, capacity);
		uint32_t * helpers[7] = { NULL };
		bool ready = row != NULL;
		for (unsigned i = 0; ready && i + 1 < fThreads; i++) {
			helpers[i] = IONew(uint32_t, capacity);
			ready = helpers[i] != NULL;
		}
		if (ready) {
			if (fBlendRow != NULL) IODelete(fBlendRow, uint32_t, fBlendRowSize);
			for (unsigned i = 0; i < 7; i++) {
				if (fHelperBlend[i] != NULL) IODelete(fHelperBlend[i], uint32_t, fBlendRowSize);
				fHelperBlend[i] = helpers[i];
			}
			fBlendRow = row;
			fBlendRowSize = capacity;
		} else {
			if (row != NULL) IODelete(row, uint32_t, capacity);
			for (unsigned i = 0; i < 7; i++) {
				if (helpers[i] != NULL) IODelete(helpers[i], uint32_t, capacity);
			}
		}
	}
	filter = filter && fBlendRow != NULL && fBlendRowSize >= (uint32_t) sw;
	/* which pixel of a source row each pixel of a panel row takes: worked out once, not 2.6 million times */
	for (int32_t x = cx0; x < cx1; x++) {
		if (filter) {
			int64_t at = sample_at(x - px0, sw, px1 - px0);

			fColumn[x] = (uint32_t) (at >> 8);              /* (in the blended row: from sx on) */
			fColumnWeight[x] = (uint16_t) (fColumn[x] + 1 < (uint32_t) sw ? at & 255 : 0);
		} else {
			fColumn[x] = (uint32_t) (sx + (int64_t) (x - px0) * sw / (px1 - px0));
		}
	}
	job.pixels = s->pixels();
	job.stride = s->info.bytesPerRow;
	job.sx = sx;
	job.sy = sy;
	job.sw = sw;
	job.sh = sh;
	job.px0 = px0;
	job.py0 = py0;
	job.px1 = px1;
	job.py1 = py1;
	job.cx0 = cx0;
	job.cx1 = cx1;
	job.filter = filter;
	job.unscaled = px1 - px0 == sw && py1 - py0 == sh && px0 >= 0 && (uint32_t) px1 <= fPanelWidth;
	if (fThreads <= 1 || fDiff) {
		drawRows(&job, visibleY0, visibleY1, fBlendRow, fColorRows[0]);
		return;
	}
	/* shared out: the helpers take their rows, this thread the first share, then waits for them */
	IOLockLock(fHelperLock);
	if (fHelpersStarted + 1 < fThreads) {
		IOLockUnlock(fHelperLock);
		drawRows(&job, visibleY0, visibleY1, fBlendRow, fColorRows[0]);
		return;
	}
	fHelperJob = &job;
	fHelpersBusy = fThreads - 1;
	fHelperGeneration++;
	IOLockWakeup(fHelperLock, &fHelperGeneration, false);
	IOLockUnlock(fHelperLock);
	drawRows(&job, visibleY0, visibleY0 + (visibleY1 - visibleY0) / fThreads, fBlendRow, fColorRows[0]);
	IOLockLock(fHelperLock);
	while (fHelpersBusy != 0) {
		IOLockSleep(fHelperLock, &fHelpersBusy, THREAD_UNINT);
	}
	IOLockUnlock(fHelperLock);
}

/*
 * How evenly the frames of the last seconds came: how many followed the one before within the
 * time of one refresh at 120, 60, 40 and 30 a second, and the times half and 95 in 100 of them
 * stayed under. With the lock held.
 */
void
IOMobileFramebuffer::reportFrameTimes(void)
{
	static const uint32_t limits[] = { 10, 18, 26, 35, FRAME_TIMES + 1 };
	uint32_t within[sizeof(limits) / sizeof(limits[0])] = { 0 }, total = 0, sum = 0, half = 0, most = 0;

	for (uint32_t ms = 0; ms <= FRAME_TIMES; ms++) {
		for (uint32_t i = 0; i < sizeof(limits) / sizeof(limits[0]); i++) {
			if (ms < limits[i]) {
				within[i] += fFrameTimes[ms];
				break;
			}
		}
		total += fFrameTimes[ms];
	}
	for (uint32_t ms = 0; ms <= FRAME_TIMES && total != 0; ms++) {
		sum += fFrameTimes[ms];
		if (half == 0 && 2 * sum >= total) {
			half = ms + 1;
		}
		if (most == 0 && 100 * sum >= 95 * total) {
			most = ms + 1;
		}
	}
	if (total != 0) {
		IOLog("MiniIOMobileFramebuffer: from one frame to the next: %u times under 10 ms, %u under 18, %u under 26, %u under 35, "
		    "%u longer (the longest %u ms); half under %u ms, 95 in 100 under %u ms; %u pauses\n", within[0], within[1],
		    within[2], within[3], within[4], fFrameLongest, half, most, fFramePauses);
	}
	for (uint32_t i = 0; i < 5; i++) {
		gFrameReport[i] = within[i];
	}
	gFrameReport[5] = fFrameLongest;
	gFrameReport[6] = half;
	gFrameReport[7] = most;
	gFrameReport[8] = fFramePauses;
	bzero(fFrameTimes, sizeof(fFrameTimes));
	fFramePauses = fFrameLongest = 0;
}

/* SwapEnd: the swap is handed to the thread that puts frames on the panel, as soon as that has no other waiting. */
IOReturn
IOMobileFramebuffer::present(const uint8_t * swap)
{
	AbsoluteTime deadline;

	uint64_t now = mach_absolute_time(), period, pause;

	/* (a frame that is late on the panel was late here already, or it was not: for telling whose it is) */
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz() * 5 / 4, &period);
	nanoseconds_to_absolutetime(FRAME_PAUSE * NSEC_PER_MSEC, &pause);
	clock_interval_to_deadline(SWAP_HELD_MS, kMillisecondScale, &deadline);
	if (gTouchLat) {
		IOLog("tl: s %u at %llu\n", swapWord(swap, SWAP_ID), micros(now));
	}
	IOLockLock(fSwapLock);
	fStatSwapsLate += fSwapTime != 0 && now - fSwapTime > period && now - fSwapTime < pause;
	fSwapTime = now;
	if (!pong_swap_last) {
		pong_hangwatch_start();
	}
	pong_swap_last = now;
	pong_swap_pid = proc_selfpid();
	fStatHeld += fSwapsWaiting >= swapQueue();
	while (fSwapsWaiting >= swapQueue()) {
		if (IOLockSleepDeadline(fSwapLock, &fSwapsWaiting, deadline, THREAD_UNINT) == THREAD_TIMED_OUT &&
		    fSwapsWaiting >= swapQueue()) {
			fStatLost++;                    /* (the GPU has stopped answering: the frame before is waiting for it) */
			IOLockUnlock(fSwapLock);
			return kIOReturnTimeout;
		}
	}
	unsigned slot = (fSwapFirst + fSwapsWaiting) % SWAP_QUEUE;

	memcpy(fSwap[slot], swap, SWAP_SIZE);
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(swap, SWAP_SURFACE(layer));

		fSwapSurfaces[slot][layer] = sid != 0 ? MiniIOSurfaceCopy(sid) : NULL;
	}
	fSwapsWaiting++;
	IOLockWakeup(fSwapLock, fSwap, true);
	IOLockUnlock(fSwapLock);
	return kIOReturnSuccess;
}

/* 22H374 IOMFBDisplay::is_ready/update_power_state use ID zero before
 * the first SwapBegin. Zero means the queued work, not an invalid frame.
 * High-bit flags are readiness polls (can_update expects Busy); they must
 * never sleep for a future frame and stall the render server. */
IOReturn IOMobileFramebuffer::waitSwap(uint32_t id,uint32_t flags,uint64_t timeout)
{
    uint64_t deadline;
    clock_interval_to_deadline((uint32_t)(timeout && timeout<1000?timeout:1000),kMillisecondScale,&deadline);
    IOLockLock(fSwapLock);
    if(!id) {
        if(!fSwapsWaiting){IOLockUnlock(fSwapLock);return kIOReturnSuccess;}
        const unsigned last=(fSwapFirst+fSwapsWaiting-1)%SWAP_QUEUE;
        id=swapWord(fSwap[last],SWAP_ID);
    }
    while(fRetired[id%64].id!=id) {
        if(flags&0x80000000u){IOLockUnlock(fSwapLock);return kIOReturnBusy;}
        if(IOLockSleepDeadline(fSwapLock,&fSwapsWaiting,deadline,THREAD_ABORTSAFE)!=THREAD_AWAKENED) {
            IOLockUnlock(fSwapLock);return kIOReturnTimeout;
        }
    }
    IOReturn result=fRetired[id%64].result;IOLockUnlock(fSwapLock);return result;
}

void
IOMobileFramebuffer::presenterMain(void * self, wait_result_t result __unused)
{
	((IOMobileFramebuffer *) self)->presenter();
}

void
IOMobileFramebuffer::presenter(void)
{
	static uint8_t swap[SWAP_SIZE];         /* (one thread) */
	MiniIOSurface * surfaces[SWAP_LAYERS];

	for (;;) {
		IOLockLock(fSwapLock);
		while (fSwapsWaiting == 0) {
			IOLockSleep(fSwapLock, fSwap, THREAD_UNINT);
		}
		memcpy(swap, fSwap[fSwapFirst], SWAP_SIZE);
		memcpy(surfaces, fSwapSurfaces[fSwapFirst], sizeof(surfaces));
		IOLockUnlock(fSwapLock);
        IOReturn result=show(swap,surfaces);
        IOLockLock(fSwapLock);
        const uint32_t id=swapWord(swap,SWAP_ID);
        fRetired[id%64]={id,result};
        fSwapFirst=(fSwapFirst+1)%SWAP_QUEUE;--fSwapsWaiting;
        IOLockWakeup(fSwapLock,&fSwapsWaiting,false);
        IOLockUnlock(fSwapLock);
		for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
			if (surfaces[layer] != NULL) {
				MiniIOSurfaceDrop(surfaces[layer]);
			}
		}
		MiniIOSurfaceClearKept();               /* (the next frame is some milliseconds away) */
	}
}

/*
 * Where a frame is drawn (fb_flip): into a buffer neither on show nor about to be, its number for
 * panelFlip() once the frame is in it (fBase is pointed at it). A frame whose bottom layer does not
 * cover the whole display leaves some of that buffer as it was frames ago: the newest one is copied
 * into it first (slowly: that memory is not cached). -1: one buffer, the one on show.
 */
int
IOMobileFramebuffer::panelBackBuffer(const uint8_t * swap, MiniIOSurface ** surfaces)
{
	MiniIOSurface * s = surfaces[0];
	int32_t src[4], dst[4];
	uint64_t waited;
	int back;
	bool covered;

	if (!gFlipping) {
		return -1;
	}
	if (!panelAlive("a frame")) {
		/* (the controller is off: nothing is on show, whichever buffer the frame goes to) */
		fBase = gPanelVirt[gNewest];
		return -1;
	}
	panelUpdate();
	if (gPending >= 0 && gPanelBuffers == 2) {
		panelLatched(PANEL_LATCH_MS);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - gPendingSince, &waited);
	if (gPending >= 0 && waited >= PANEL_LATCH_MS * NSEC_PER_MSEC) {
		/*
		 * Not taken. A failure only if the panel was sent frames meanwhile (the flush is taken at a
		 * transfer's start): then the pipes do not take what they are told, the buffer they show is
		 * the one shown before, and that is where frames go from now on, one buffer. Sent nothing (the
		 * display off, a long fb_ar_idle/fb_ar_off count): it is taken at the next transfer, nothing is
		 * wrong. (Before z161: given up after 100 ms whatever the panel did, and the frames went into
		 * the buffer not taken -- the hardware could take it later and show it for good, a frozen screen.)
		 */
		uint32_t sent = mdssRead(MDSS_INTF1 + INTF_FRAME_COUNT) - gPendingFrame;

		if (sent >= 3) {
			IOLog("MiniIOMobileFramebuffer: dpu: a flip to buffer %d was not taken in %llu ms although the panel was sent %u frames "
			    "(ctl%d flush %#x, bits %#x): one buffer, the one on show (%d), from now on\n", gPending, waited / NSEC_PER_MSEC, sent, gCtl,
			    mdssRead(MDSS_CTL(gCtl) + CTL_FLUSH), gPipeFlush, gShown);
			gFlipStuck++;
			gFlipWhy = "a flip not taken while the panel was sent frames";
			gFlipping = false;
			fBase = gPanelVirt[gShown];
			return -1;
		}
		gFlipWaited++;
	}
	for (back = 0; back < (int) gPanelBuffers && (back == gShown || back == gPending); back++) {
	}
	if (back >= (int) gPanelBuffers) {
		back = gPending;                /* (two buffers, the last flip not taken yet: this frame goes in its place) */
		gFlipNoFree++;
	}
	fBase = gPanelVirt[back];
	memcpy(src, swap + SWAP_SOURCE(0), sizeof(src));
	memcpy(dst, swap + SWAP_DEST(0), sizeof(dst));
	if (swapWord(swap, SWAP_SURFACE(0)) == 0) {
		covered = (swapWord(swap, SWAP_LAYERS_SET) & 1) && fGraphics;       /* (made black: see show()) */
	} else {
		covered = s != NULL && canDrawLinearBGRA(s) &&
		    (src[2] <= 0 || src[3] <= 0 || (src[0] >= 0 && src[1] >= 0 && (uint64_t) src[0] + (uint32_t) src[2] <= s->info.width &&
		    (uint64_t) src[1] + (uint32_t) src[3] <= s->info.height)) &&
		    (dst[2] <= 0 || dst[3] <= 0 || (dst[0] <= 0 && dst[1] <= 0 && (int64_t) dst[0] + dst[2] >= (int64_t) fWidth &&
		    (int64_t) dst[1] + dst[3] >= (int64_t) fHeight));
	}
	if (!covered && back != gNewest) {
		for (uint32_t y = 0; y < fPanelHeight; y++) {
			memcpy(fBase + (size_t) y * fRowBytes, gPanelVirt[gNewest] + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4);
		}
	}
	return back;
}

/* A swap's surfaces onto the panel, once the GPU is done with them. */
IOReturn
IOMobileFramebuffer::show(const uint8_t * swap, MiniIOSurface ** surfaces)
{
	uint32_t set = swapWord(swap, SWAP_LAYERS_SET);
	uint64_t began = mach_absolute_time(), nanos, ready, shown, drawn;
	uint32_t layers = 0;
	bool report;
	bool surfacesReady = true;
#if XNU_PONG_ADRENO_PLATFORM
    pongDisplayTrace(20,swapWord(swap,SWAP_ID),1,swapWord(swap,SWAP_SURFACE(0)));
#endif
    struct Readers {
        MiniIOSurface *held[SWAP_LAYERS]={};
        ~Readers(){for(auto *surface:held)if(surface)MiniIOSurfaceDisplayDone(surface);}
    } readers;

	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		if (surfaces[layer] != NULL && !MiniIOSurfaceDrawn(surfaces[layer], SWAP_GPU_MS)) {
			surfacesReady = false;
#if XNU_PONG_ADRENO_PLATFORM
            pongDisplayTrace(22,swapWord(swap,SWAP_ID),3,swapWord(swap,SWAP_SURFACE(layer)),SWAP_GPU_MS);
#endif
			IOLog("MiniIOMobileFramebuffer: swap %u: GPU surface %u incomplete after %u ms; retaining the last completed frame\n",
			    swapWord(swap, SWAP_ID), swapWord(swap, SWAP_SURFACE(layer)), SWAP_GPU_MS);
		} else if(surfaces[layer]){readers.held[layer]=surfaces[layer];
#if XNU_PONG_ADRENO_PLATFORM
            pongDisplayTrace(22,swapWord(swap,SWAP_ID),1,swapWord(swap,SWAP_SURFACE(layer)));
#endif
        }
	}
	fStatWaiting += mach_absolute_time() - began;
	began = ready = mach_absolute_time();
	if (gOnTheBeat && !gFlipping) {
		/* (with buffers flipped the pipes take a frame at the panel's own beat: ours is not needed) */
		uint64_t period, aim, next;

		period = vsyncPeriod();
		aim = period * 3 / 8;
		next = fReady;
		fReady = began;
		if (fBeat == 0 || began - next > period * 3 / 2) {
			fBeat = began;
		} else {
			for (next = fBeat + period; next < began; next += period) {
			}
			if (next - began > aim) {
				next -= (next - began - aim) / 8;
			} else {
				next += (aim - (next - began)) / 8;
			}
			clock_delay_until(next);
			fBeat = next;
			fStatOnBeat++;
			fStatBeatWait += mach_absolute_time() - began;
			began = mach_absolute_time();
		}
	}
	shown = began;
    if (!surfacesReady) { fStatLost++; return kIOReturnNotReady; }
    IOLockLock(fLock);
    if (fLastFrame != 0) {
		absolutetime_to_nanoseconds(began - fLastFrame, &nanos);
		nanos /= NSEC_PER_MSEC;
		if (nanos >= FRAME_PAUSE) {
			fFramePauses++;
		} else {
			fFrameTimes[nanos < FRAME_TIMES ? nanos : FRAME_TIMES]++;
			fFrameLongest = nanos > fFrameLongest ? (uint32_t) nanos : fFrameLongest;
		}
	}
	fLastFrame = began;
	report = fSwapsShown < 8;
	if (report) {
		IOLog("MiniIOMobileFramebuffer: swap %u (#%u): surfaces %u %u %u %u, layers set 0x%x cleared 0x%x\n",
		    swapWord(swap, SWAP_ID), fSwapsShown, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)),
		    swapWord(swap, SWAP_SURFACE(2)), swapWord(swap, SWAP_SURFACE(3)), set, swapWord(swap, SWAP_LAYERS_CLEARED));
	}
	/* The firmware scanout is linear BGRA. Hand off only one full-size,
	 * unscaled layer; other layouts use CPU composition unless explicitly disabled.
	 * No CPU writes may race an outstanding GPU copy after a timeout. */
	bool gpuFrame=false;
#if XNU_PONG_ADRENO_PLATFORM
	if(!swapWord(swap,SWAP_SURFACE(0)) && !swapWord(swap,SWAP_SURFACE(1)) &&
	   !swapWord(swap,SWAP_SURFACE(2)) && !swapWord(swap,SWAP_SURFACE(3)))pong_scanout_idle();
	if(pong_scanout_quarantined()){IOLockUnlock(fLock);return kIOReturnNotReady;}
	MiniIOSurface *base=surfaces[0];
	int32_t source[4],destination[4];
	memcpy(source,swap+SWAP_SOURCE(0),sizeof(source));
	memcpy(destination,swap+SWAP_DEST(0),sizeof(destination));
	/* (not while flipping: the GPU copy writes the firmware's buffer, which may be on show; nor with a colour matrix: it would skip it) */
	if(!gFlipping && !gColorActive && surfacesReady && base && !swapWord(swap,SWAP_SURFACE(1)) && !swapWord(swap,SWAP_SURFACE(2)) &&
	    !swapWord(swap,SWAP_SURFACE(3)) && canDrawLinearBGRA(base) &&
	    base->info.width>=fPanelWidth && base->info.height>=fPanelHeight &&
	    !source[0] && !source[1] && !destination[0] && !destination[1] &&
	    source[2]==(int32_t)fPanelWidth && source[3]==(int32_t)fPanelHeight &&
	    destination[2]==(int32_t)fPanelWidth && destination[3]==(int32_t)fPanelHeight) {
		IOMemoryDescriptor *memory=base->client?base->client:base->memory;
		size_t offset=(size_t)(base->pixels()-(base->client?base->kpixels:base->kbase));
		beginGraphics();
		gpuFrame=pong_scanout_frame(memory,offset,base->info.bytesPerRow,fPanelWidth,fPanelHeight)==1;
        pongDisplayTrace(20,swapWord(swap,SWAP_ID),gpuFrame?4:8,swapWord(swap,SWAP_SURFACE(0)),fPanelWidth,fPanelHeight,base->info.bytesPerRow);
	}
	/* A delivered GPU copy whose completion is uncertain must never race a
	 * CPU write. Result 2 poisons the handoff; result 0 permits CPU fallback. */
	if(pong_scanout_quarantined()){IOLockUnlock(fLock);return kIOReturnNotReady;}
#endif
	if(fGpuOnly && !gpuFrame) {
		static unsigned missed=0;
		if(missed++<4)IOLog("PONG GPU ONLY: no completed GPU frame; CPU composition disabled\n");
		IOLockUnlock(fLock);return kIOReturnNotReady;
	}
	/* (fb_flip: the buffer this frame goes to; display off: nothing is drawn, see below) */
	int back = (gpuFrame || pong_panel_is_off()) ? -1 : panelBackBuffer(swap, surfaces);
	bool drew = false;

	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(swap, SWAP_SURFACE(layer));
		int32_t src[4], dst[4];
		MiniIOSurface * s;

		layers |= sid != 0 ? 1u << layer : 0;
		/* the frames' surfaces: is it a few, in turn? */
		for (unsigned i = 0; layer == 0 && sid != 0 && i < 8; i++) {
			if (fStatSurfaces[i] == 0 || fStatSurfaces[i] == sid) {
				fStatSurfaces[i] = sid;
				break;
			}
		}
		if (sid == 0) {
			/* the bottom layer taken away: nothing is shown, the screen is black */
			if (!gpuFrame && layer == 0 && (set & 1) && fGraphics) {
				for (uint32_t y = 0; y < fPanelHeight; y++) {
					uint32_t *row=(uint32_t *)(fBase + (size_t)y * fRowBytes);
					for (uint32_t x=0;x<fPanelWidth;x++) row[x]=0xff000000u;
				}
				drew = true;
			}
			continue;
		}
		memcpy(src, swap + SWAP_SOURCE(layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
		s = surfaces[layer];
		if (report) {
			IOLog("MiniIOMobileFramebuffer: swap %u layer %u: surface %u%s (%ux%u '%c%c%c%c') "
			    "from %d,%d %dx%d to %d,%d %dx%d, layers set 0x%x\n", swapWord(swap, SWAP_ID), layer, sid,
			    s ? "" : " MISSING", s ? s->info.width : 0, s ? s->info.height : 0,
			    s ? (int) (s->info.pixelFormat >> 24 & 0xff) : '?', s ? (int) (s->info.pixelFormat >> 16 & 0xff) : '?',
			    s ? (int) (s->info.pixelFormat >> 8 & 0xff) : '?', s ? (int) (s->info.pixelFormat & 0xff) : '?',
			    src[0], src[1], src[2], src[3], dst[0], dst[1], dst[2], dst[3], set);
		}
		if (s == NULL) {
			continue;
		}
		if (s->info.bytesPerElement == 4 && s->info.planeCount == 0) {
			if (!gpuFrame && !pong_panel_is_off()) {   /* (display off: nobody sees it) */
				drawLayer(s, src, dst);
				drew = true;
			}
		}
	}
	if (drew && gArIdle != 0) {
		panelArFrame(began);            /* (fb_ar_idle: every TE again, when things move, before the frame is flipped to or sent) */
	}
	if (drew && back >= 0) {
		panelFlip((unsigned) back);     /* (on show from the next frame's start) */
	}
	if (drew && g120Hz == 3) {
		panelRateFrame(began);          /* (fb_120hz=3: 120 while frames come fast) */
	}
	drawn = mach_absolute_time();
	fSwapsShown++;
	if (gTouchLat) {
		IOLog("tl: v %u ready %llu shown %llu done %llu\n", swapWord(swap, SWAP_ID), micros(ready), micros(shown),
		    micros(drawn));
	}
	if (layers != fLayersShown) {
		IOLog("MiniIOMobileFramebuffer: swap #%u: surfaces in layers 0x%x now (0x%x before): %u %u %u %u\n", fSwapsShown, layers,
		    fLayersShown, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)), swapWord(swap, SWAP_SURFACE(2)),
		    swapWord(swap, SWAP_SURFACE(3)));
		fLayersShown = layers;
	}

	/* every five seconds in which something was drawn: how many frames, and what each cost here */
	fStatFrames++;
	fStatDrawing += mach_absolute_time() - began;
	if (fStatSince == 0) {
		fStatSince = began;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - fStatSince, &nanos);
	if (nanos >= 5 * NSEC_PER_SEC) {
		uint64_t drawing, waiting, beat;
		unsigned different;

		absolutetime_to_nanoseconds(fStatDrawing, &drawing);
		absolutetime_to_nanoseconds(fStatWaiting, &waiting);
		absolutetime_to_nanoseconds(fStatBeatWait, &beat);
		IOLog("MiniIOMobileFramebuffer: %u frames in %llu ms (%llu a second), %llu us each in the driver, after %llu us "
		    "waiting for the GPU and, %u of them, %llu us for the next refresh; %u swaps waited for the frame before, "
		    "%u gave up; %u swaps came a refresh late themselves\n", fStatFrames, nanos / NSEC_PER_MSEC,
		    fStatFrames * NSEC_PER_SEC / nanos, drawing / fStatFrames / NSEC_PER_USEC,
		    waiting / fStatFrames / NSEC_PER_USEC, fStatOnBeat, fStatOnBeat ? beat / fStatOnBeat / NSEC_PER_USEC : 0,
		    fStatHeld, fStatLost, fStatSwapsLate);
		gFrameReport[9] = (uint32_t) (waiting / fStatFrames / NSEC_PER_USEC);
		gFrameReport[10] = fStatOnBeat;
		gFrameReport[11] = fStatOnBeat ? (uint32_t) (beat / fStatOnBeat / NSEC_PER_USEC) : 0;
		gFrameReport[12] = fStatHeld;
		gFrameReport[13] = fStatLost;
		gFrameReport[14] = fStatSwapsLate;
		fStatSwapsLate = 0;
		gLastReport[0] = fStatFrames;
		gLastReport[1] = (uint32_t) (nanos / NSEC_PER_MSEC);
		gLastReport[2] = (uint32_t) (drawing / fStatFrames / NSEC_PER_USEC);
		if (__atomic_load_n(&gMdss, __ATOMIC_ACQUIRE) != NULL && panelAlive("the report")) {
			uint32_t panelFrame = mdssRead(MDSS_INTF1 + INTF_FRAME_COUNT);

			gLastReport[3] = gStatFlips;
			gLastReport[4] = gStatReplaced;
			gLastReport[5] = gStatPanelFrame != 0 ? panelFrame - gStatPanelFrame : 0;
			static uint64_t panelAt;        /* (when gStatPanelFrame was read) */
			uint64_t panelNs = 0;
			absolutetime_to_nanoseconds(panelAt != 0 ? mach_absolute_time() - panelAt : 0, &panelNs);
			gFrameReport[15] = (uint32_t) (panelNs / NSEC_PER_MSEC);
			panelAt = mach_absolute_time();
			IOLog("MiniIOMobileFramebuffer: dpu: %u flips, %u of them in place of one the panel had not taken; the panel was sent "
			    "%u frames\n", gLastReport[3], gLastReport[4], gLastReport[5]);
			gStatPanelFrame = panelFrame;
			gStatFlips = gStatReplaced = 0;
		}
		for (different = 0; different < 8 && fStatSurfaces[different] != 0; different++) {
		}
		if (different == 8 && fStatFrames > 8) {
			uint32_t made, freed, again;
			uint64_t making, freeing;

			/* (CoreAnimation has made itself a new surface for every frame: see "the frames' surfaces" above) */
			MiniIOSurfaceCost(&made, &making, &freed, &freeing, &again);
			IOLog("MiniIOMobileFramebuffer: the frames came in surfaces %u, %u, %u, %u, %u and on, none twice; in that time "
			    "%u surfaces of all kinds were made, in %llu us each (%u of them of memory kept from one before), and %u "
			    "freed, in %llu us each\n", fStatSurfaces[0], fStatSurfaces[1], fStatSurfaces[2], fStatSurfaces[3],
			    fStatSurfaces[4], made, making, again, freed, freeing);
		}
		bzero(fStatSurfaces, sizeof(fStatSurfaces));
		fStatHeld = fStatLost = fStatOnBeat = 0;
		fStatWaiting = fStatBeatWait = 0;
		reportFrameTimes();
		if (fDiff) {
			IOLog("MiniIOMobileFramebuffer: %llu pixels of the panel changed a frame, all within %u,%u to %u,%u\n",
			    fDiffPixels / fStatFrames, fDiffLeft, fDiffTop, fDiffRight, fDiffBottom);
			fDiffPixels = 0;
			fDiffLeft = fDiffTop = ~0u;
			fDiffRight = fDiffBottom = 0;
		}
		fStatFrames = 0;
		fStatDrawing = 0;
		fStatSince = 0;
	}
	IOLockUnlock(fLock);
	return kIOReturnSuccess;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

class IOMobileFramebufferUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(IOMobileFramebufferUserClient);

	task_t                  fTask;
	IOMobileFramebuffer *   fOwner;
	IOLock *                fLock;
	mach_port_t             fPorts[kFBNotifyTypes];
	mach_vm_address_t       fCallbacks[kFBNotifyTypes];
	io_user_reference_t     fRefcons[kFBNotifyTypes];
	thread_call_t           fVSyncCall;
	uint64_t                fVSyncCount;
	uint64_t                fVSyncTime;             /* when the refresh being waited for is due */
	bool                    fVSyncRunning;
	bool                    fClosed;
	bool                    f27;                    /* this client made a request only 24C101 makes */

	static void vsyncFired(thread_call_param_t self, thread_call_param_t unused);
	void vsync(void);
	void armVSync(void);

public:
	virtual bool initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IOMobileFramebufferUserClient, IOUserClient);

bool
IOMobileFramebufferUserClient::initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) {
		return false;
	}
	fTask = owningTask;
	return true;
}

bool
IOMobileFramebufferUserClient::start(IOService * provider)
{
	fOwner = OSDynamicCast(IOMobileFramebuffer, provider);
	if (fOwner == NULL || !IOUserClient::start(provider)) {
		return false;
	}
	fLock = IOLockAlloc();
	fVSyncCall = thread_call_allocate(&IOMobileFramebufferUserClient::vsyncFired, this);
	return fLock != NULL && fVSyncCall != NULL;
}

IOReturn
IOMobileFramebufferUserClient::clientClose(void)
{
	if (fLock != NULL) {
		IOLockLock(fLock);
		fClosed = true;
		IOLockUnlock(fLock);
	}
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
	}
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::free(void)
{
	/* free can follow a failed start/termination without clientClose. Stop
	 * self-rearming callbacks before cancel_wait, or they can outlive us. */
	if (fLock != NULL) {
		IOLockLock(fLock);
		fClosed = true;
		IOLockUnlock(fLock);
	}
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
		thread_call_free(fVSyncCall);
		fVSyncCall = NULL;
	}
	for (unsigned i = 0; i < kFBNotifyTypes; i++) {
		if (fPorts[i] != NULL) {
			releaseNotificationPort(fPorts[i]);
			fPorts[i] = NULL;
		}
	}
	if (fLock != NULL) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	IOUserClient::free();
}

IOReturn
IOMobileFramebufferUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	mach_port_t old;

	IOLog("MiniIOMobileFramebuffer: notification port for type %u\n", (unsigned) type);
	if (type >= kFBNotifyTypes) {
		return kIOReturnBadArgument;
	}
	IOLockLock(fLock);
	if (fClosed) {
		IOLockUnlock(fLock);
		return kIOReturnNotOpen;
	}
	old = fPorts[type];
	fPorts[type] = port;
	/* Either registration order is valid. A callback installed before its
	 * port must not lose the refresh clock when the first timer fires. */
	if (type == kFBNotifyVSync && port != NULL && fCallbacks[type] != 0 &&
	    !fVSyncRunning && !fClosed) {
		fVSyncRunning = true;
		armVSync();
	}
	IOLockUnlock(fLock);
	if (old != NULL) {
		releaseNotificationPort(old);
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::vsyncFired(thread_call_param_t self, thread_call_param_t unused)
{
	((IOMobileFramebufferUserClient *) self)->vsync();
}

/* With the lock held. */
void
IOMobileFramebufferUserClient::armVSync(void)
{
	if (pong_mmio_quiet) {
		return;
	}
	uint64_t period, now = mach_absolute_time();

	/* one refresh after the last, not after whenever we got round to this: the rate does not drift */
	vsyncLockSample();
	period = vsyncPeriod();
	fVSyncTime += period;
	if (fVSyncTime <= now || fVSyncTime > now + 2 * period) {
		fVSyncTime = now + period;
	}
	thread_call_enter_delayed(fVSyncCall, fVSyncTime);
}

/*
 * One refresh: tell the client, which gets three 64-bit numbers as six 32-bit halves --
 * the time of this refresh, the same again (the time it was presented), and a counter.
 */
void
IOMobileFramebufferUserClient::vsync(void)
{
	OSAsyncReference64 ref = { 0 };
	io_user_reference_t args[6];
	uint64_t now, count = 0;
	mach_port_t port = IPC_PORT_NULL;
	bool send = false;

	IOLockLock(fLock);
	now = fVSyncTime;
	if (fClosed || fCallbacks[kFBNotifyVSync] == 0 || fPorts[kFBNotifyVSync] == NULL) {
		fVSyncRunning = false;
	} else {
		port = ipc_port_copy_send_mqueue(fPorts[kFBNotifyVSync]);
		if (!IPC_PORT_VALID(port)) {
			fVSyncRunning = false;
			IOLockUnlock(fLock);
			return;
		}
		count = ++fVSyncCount;
		/* Registration can replace/release fPorts after this lock drops.
		 * Keep our own send right until notification delivery finishes. */
		setAsyncReference64(ref, (mach_port_t) port, fCallbacks[kFBNotifyVSync], fRefcons[kFBNotifyVSync], fTask);
		args[0] = (uint32_t) now;
		args[1] = now >> 32;
		args[2] = (uint32_t) now;
		args[3] = now >> 32;
		args[4] = (uint32_t) fVSyncCount;
		args[5] = fVSyncCount >> 32;
		send = true;
		armVSync();
	}
	IOLockUnlock(fLock);
	if (send) {
		IOReturn result = sendAsyncResult64WithOptions(ref, kIOReturnSuccess, args, 6, kIOUserNotifyOptionCanDrop);
		ipc_port_release_send(port);
		if (count <= 2) {
			IOLog("MiniIOMobileFramebuffer: refresh notification %llu result=%x\n", count, result);
		}
	}
}

IOReturn
IOMobileFramebufferUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	const uint64_t * in = args->scalarInput;
	uint64_t * out = args->scalarOutput;
	MiniIOSurface * s;

	if (selector < 128 && gFBCalls[selector] < gFBTrace) {
		char procname[32] = "?";

		gFBCalls[selector]++;
		proc_selfname(procname, sizeof(procname));
		IOLog("MiniIOMobileFramebuffer: %s[%d] selector %u (scalars %u in [0x%llx 0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", procname, proc_selfpid(), selector, args->scalarInputCount,
		    args->scalarInputCount > 0 ? in[0] : 0, args->scalarInputCount > 1 ? in[1] : 0,
		    args->scalarInputCount > 2 ? in[2] : 0, args->scalarInputCount > 3 ? in[3] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}

	switch (selector) {
	case kFBMethodGetDisplaySize:                   /* out: width, height */
		if (args->scalarOutputCount < 2) {
			return kIOReturnBadArgument;
		}
		out[0] = fOwner->fWidth;
		out[1] = fOwner->fHeight;
		args->scalarOutputCount = 2;
		return kIOReturnSuccess;

	case kFBMethodGetID:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetDotPitch:                      /* out: pixels per inch */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		if (gFBDotsPerInch == 0) return kIOReturnUnsupported;
		out[0] = gFBDotsPerInch;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetColorRemapMode:
		if (args->scalarOutputCount < 1) return kIOReturnBadArgument;
		/* This software backend presents the source RGB without a remap (fb_color: what was asked last, kept, see below). */
		out[0] = gColor ? gColorRemap : 0;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;
	case kFBMethodEnableDisableVideoPowerSavings:
		/* (this selector was once taken for SetColorRemapMode and answered so: kept as it was) */
		if (args->scalarInputCount != 1) return kIOReturnBadArgument;
		return in[0] == 0 ? kIOReturnSuccess : kIOReturnUnsupported;

	case kFBMethodSetMatrix:                        /* fb_color: in: scope, 9 doubles */
		if (!gColor) {
			break;                          /* (refused, as before) */
		}
		if (args->scalarInputCount < 1 || args->structureInput == NULL || args->structureInputSize < 9 * sizeof(uint64_t)) {
			return kIOReturnBadArgument;
		}
		{
			uint64_t bits[9];
			uint32_t scope = (uint32_t) in[0];
			int32_t q[9], milli[9];

			memcpy(bits, args->structureInput, sizeof(bits));
			for (int i = 0; i < 9; i++) {
				q[i] = q16FromDouble(bits[i]);
				milli[i] = (int32_t) ((int64_t) q[i] * 1000 / Q16_ONE);
			}
			if (gColorCalls++ < 32) {
				IOLog("MiniIOMobileFramebuffer: fb_color: SetMatrix scope %u (thousandths): %d %d %d / %d %d %d / %d %d %d\n", scope,
				    milli[0], milli[1], milli[2], milli[3], milli[4], milli[5], milli[6], milli[7], milli[8]);
			}
			if (scope >= COLOR_SCOPES) {
				return kIOReturnBadArgument;
			}
			IOLockLock(fOwner->fLock);      /* (not in the middle of a frame) */
			memcpy(gColorBits[scope], bits, sizeof(bits));
			memcpy(gColorScope[scope], q, sizeof(q));
			gColorScopes |= 1u << scope;
			colorRecompute();
			IOLockUnlock(fOwner->fLock);
		}
		return kIOReturnSuccess;

	case kFBMethodGetMatrix:                        /* fb_color: in: scope; out: its 9 doubles (the identity if never set) */
		if (!gColor) {
			break;
		}
		if (args->scalarInputCount < 1 || args->structureOutput == NULL || args->structureOutputSize < 9 * sizeof(uint64_t)) {
			return kIOReturnBadArgument;
		}
		{
			static const uint64_t identity[9] = { 0x3ff0000000000000ull, 0, 0, 0, 0x3ff0000000000000ull, 0, 0, 0, 0x3ff0000000000000ull };
			uint32_t scope = (uint32_t) in[0];

			memcpy(args->structureOutput, scope < COLOR_SCOPES && (gColorScopes & (1u << scope)) ? gColorBits[scope] : identity,
			    sizeof(identity));
			args->structureOutputSize = sizeof(identity);
		}
		return kIOReturnSuccess;

	case kFBMethodSetWhiteOnBlackMode:              /* fb_color: in: on (inverted colours) */
		if (!gColor) {
			break;
		}
		if (args->scalarInputCount < 1) {
			return kIOReturnBadArgument;
		}
		IOLog("MiniIOMobileFramebuffer: fb_color: SetWhiteOnBlackMode %llu\n", in[0]);
		IOLockLock(fOwner->fLock);
		gColorInvert = in[0] != 0;
		colorRecompute();
		IOLockUnlock(fOwner->fLock);
		return kIOReturnSuccess;

	case kFBMethodSetColorRemapMode:                /* fb_color: in: mode -- kept and answered, not applied (what the modes are: the device test) */
		if (!gColor) {
			break;
		}
		if (args->scalarInputCount < 1) {
			return kIOReturnBadArgument;
		}
		IOLog("MiniIOMobileFramebuffer: fb_color: SetColorRemapMode %llu (kept, not applied)\n", in[0]);
		gColorRemap = in[0];
		return kIOReturnSuccess;

	case kFBMethodSetDisplayDevice:
		/* 22H374 _kern_SetDisplayDevice sends one device index. This
		 * service is permanently attached to the existing boot panel,
		 * device zero. No external/alternate panel can be selected. */
		if (args->scalarInputCount != 1) return kIOReturnBadArgument;
		return in[0] == 0 ? kIOReturnSuccess : kIOReturnUnsupported;

	case kFBMethodSetDigitalOutMode:
		/*
		 * 24C101 (IOMFBDisplay::update_framebuffer_locked) goes on as soon as this returns: no
		 * notification of a finished mode change is waited for. But an error here aborts the window
		 * server, for a built-in display in any hotplug state but 0. By its code it does not come
		 * here for a display with one timing, as this one is; if it does, the one mode there is, is
		 * set already. For 22H374 this stays what it was: not implemented. Whoever comes here with a
		 * mode has asked for the current one or swapped before, which is how f27 is known by now.
		 */
		if (!f27) {
			break;
		}
		if (args->scalarInputCount != 2) {
			return kIOReturnBadArgument;
		}
		return in[0] == kFBColorID && in[1] == kFBTimingID ? kIOReturnSuccess : kIOReturnUnsupported;

	case kFBMethodGetDisplayArea:
		/* 22H374 expects an eight-byte CGFloat, not width/height integers.
		 * No physical-area ABI is advertised by the boot framebuffer. Let
		 * IOMobileFramebuffer use its fallback instead of returning zero. */
		return kIOReturnUnsupported;

	case kFBMethodGetLayerDefaultSurface:           /* in: size wanted (or 0, 0); out: a send right for the surface */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		s = fOwner->defaultSurface();
		if (s == NULL) {
			return kIOReturnNoMemory;
		}
		out[0] = MiniIOSurfaceMakeSendRight(fTask, s);
		args->scalarOutputCount = 1;
		return out[0] != 0 ? kIOReturnSuccess : kIOReturnNoMemory;

	case kFBMethodSwapBegin:                        /* out: the number of the new swap */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = OSIncrementAtomic(&fOwner->fSwapID) + 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodSwapEnd:
		{
			const int shift = swapShift(args->structureInputSize);

			if (args->structureInput == NULL || shift < 0) {
				refusedSize(selector, args->structureInputSize);
				return kIOReturnBadArgument;
			}
			if (shift != 0) {
				f27 = true;
			}
			return fOwner->present((const uint8_t *) args->structureInput + shift);
		}

	case kFBMethodSwapWait:
        if(args->scalarInputCount!=3 || args->scalarInput[0]>UINT32_MAX)return kIOReturnBadArgument;
        return fOwner->waitSwap((uint32_t)in[0],(uint32_t)in[1],in[2]);
	case kFBMethodRequestPowerChange:
		if (args->scalarInputCount >= 1) {
			pong_panel_power_request(in[0]);
		}
		return kIOReturnSuccess;
	case kFBMethodSwapSignal:
	case kFBMethodSwapCancel:
	case kFBMethodSwapCancelAll:
	case kFBMethodChangeFrameInfo:
		return kIOReturnSuccess;

	case kFBMethodNotifications:                    /* in: callback (0 = off), its argument, type, 0 */
		if (args->scalarInputCount < 3 || in[2] >= kFBNotifyTypes) {
			return kIOReturnBadArgument;
		}
		IOLockLock(fLock);
		fCallbacks[in[2]] = in[0];
		fRefcons[in[2]] = in[1];
		if (in[2] == kFBNotifyVSync && in[0] != 0 && fPorts[in[2]] != NULL &&
		    !fVSyncRunning && !fClosed) {
			fVSyncRunning = true;
			armVSync();
		}
		IOLockUnlock(fLock);
		return kIOReturnSuccess;

	case kFBMethodSupportedFrameInfo:               /* in: type; out: how many, and their tags: none */
		if (args->scalarOutputCount >= 1) {
			out[0] = 0;
			args->scalarOutputCount = 1;
		}
		if (args->structureOutput != NULL) {
			bzero(args->structureOutput, args->structureOutputSize);
		}
		return kIOReturnSuccess;

	case kFBMethodGetBlock:                         /* in: which block; out: its bytes */
		if (args->scalarInputCount < 1 || args->structureOutput == NULL) {
			return kIOReturnBadArgument;
		}
		/* Only the actual current mode exists here. In 20G81, accepting
		 * block 0x4d advertises gamut-remap hardware even if its data are
		 * all zero. Leave unsupported color/other blocks unavailable. */
		if (in[0] == BLOCK_MODE_27) {
			if (args->structureOutputSize != BLOCK_MODE_SIZE) {
				refusedSize(selector, args->structureOutputSize);
				return kIOReturnUnsupported;
			}
			f27 = true;
		} else if (in[0] != BLOCK_MODE) {
			return kIOReturnUnsupported;
		}
		if (args->structureOutputSize < 12) return kIOReturnBadArgument;
		bzero(args->structureOutput, args->structureOutputSize);
		{
			/* the current mode: its colour and timing identifiers */
			uint32_t ids[2] = { kFBColorID, kFBTimingID };

			memcpy((uint8_t *) args->structureOutput + 4, ids, sizeof(ids));
		}
		return kIOReturnSuccess;

	case kFBMethodGetCurrentAbsoluteTime:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = mach_absolute_time();
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	default:
		break;
	}

	if (selector < 128 && !(gFBLogged[selector / 64] & (1ULL << (selector % 64)))) {
		gFBLogged[selector / 64] |= 1ULL << (selector % 64);
		IOLog("MiniIOMobileFramebuffer: selector %u not implemented (scalars %u in [0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", selector, args->scalarInputCount, args->scalarInputCount > 0 ? in[0] : 0,
		    args->scalarInputCount > 1 ? in[1] : 0, args->scalarInputCount > 2 ? in[2] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}
	/* In particular, GetGammaTable must not succeed with an all-zero LUT:
	 * that describes a black display. Unsupported hardware queries/setters
	 * must leave the framework's software/default path in charge. */
	return kIOReturnUnsupported;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

/*
 * IOMobileFramebuffer.framework counts the displays it should wait for by looking for
 * children of /arm-io in the device tree whose device_type is "display-subsystem".
 */
static IORegistryEntry *
createDisplayNode(void)
{
	IORegistryEntry * armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
	IORegistryEntry * node;
	IORegistryEntry * result = NULL;
	OSDictionary * props;
	OSData * data = NULL;

	if (armio == NULL) {
		IOLog("MiniIOMobileFramebuffer: no /arm-io in the device tree\n");
		return NULL;
	}
	node = OSTypeAlloc(IORegistryEntry);
	props = OSDictionary::withCapacity(4);
	if (node != NULL && props != NULL) {
		data = OSData::withBytes("display-subsystem", sizeof("display-subsystem"));
		if (data == NULL || !props->setObject("device_type", data)) goto out;
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("pong,boot-framebuffer", sizeof("pong,boot-framebuffer"));
		if (data == NULL || !props->setObject("compatible", data)) goto out;
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("disp0", sizeof("disp0"));
		if (data == NULL || !props->setObject("name", data)) goto out;
		OSSafeReleaseNULL(data);
		if (node->init(props)) {
			node->setName("disp0");
			if (node->attachToParent(armio, gIODTPlane)) {
				result = node;
				node = NULL;
			}
		}
	}
out:
	OSSafeReleaseNULL(data);
	OSSafeReleaseNULL(props);
	OSSafeReleaseNULL(node);
	armio->release();
	return result;
}

/*
 * A picture from inside the kernel (the GPU driver's first ones): rows of 32-bit pixels, put at
 * the top left corner of the panel as they are and cut to its size.
 */
extern "C" void
MiniIOMobileFramebufferShow(const uint8_t * pixels, uint32_t width, uint32_t height, uint32_t rowBytes)
{
	uint32_t columns = width < vinfo.v_width ? width : (uint32_t) vinfo.v_width;
	uint32_t rows = height < vinfo.v_height ? height : (uint32_t) vinfo.v_height;

	if (vinfo.v_baseaddr == 0 || vinfo.v_depth != 32) {
		return;
	}
	for (uint32_t y = 0; y < rows; y++) {
		memcpy((void *) (vinfo.v_baseaddr + (size_t) y * vinfo.v_rowbytes), pixels + (size_t) y * rowBytes,
		    (size_t) columns * 4);
	}
}

void
MiniIOMobileFramebufferStart(IOService * provider)
{
	IOMobileFramebuffer * fb = OSTypeAlloc(IOMobileFramebuffer);

	if (fb == NULL || !fb->init() || !fb->attach(provider)) {
		OSSafeReleaseNULL(fb);
		return;
	}
	if (!fb->start(provider)) {
		fb->detach(provider);
	}
	else {
		if (!pong_mmio_quiet) {
			pong_backlight_t970_start(fb);
		}
	}
	fb->release();
}

#endif /* Pong development software framebuffer */
