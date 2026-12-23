/* SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * SM-T970 (SM8250 / kona, Galaxy Tab S7+) panel backlight presented to iPadOS as
 * AppleARMBacklight, so the Settings / Control Center brightness slider drives the real panel.
 *
 * The transport is the DSI0 DCS three-packet write already in bsd/dev/pong_backlight_t970.c
 * (the same one the USB `bl` command uses): 68 19 20 00 14 -> 51 DBV[7:0] DBV[10:8] -> 53 20.
 * This file only adds the IOKit service on top of that entry point (pong_backlight_set_dbv);
 * it does not re-implement the transfer, does not do the DCS 0x52 read-back (a bus turnaround
 * halted this SoC in rui's v84-v86), and never touches DSI1, the PLL, the PHY or a DMA buffer.
 *
 * On by default since the owner confirmed the slider (11-11); the boot argument pong_backlight=0
 * turns it off, and then the kernel behaves exactly as before. The service publishes IODisplayParameters.brightness = {min=10, max=2047,
 * value=...} and accepts brightness / FadePeriod in setProperties. The value CoreBrightness
 * sends is the panel DBV directly (linear for now; a curve can replace brightness_to_dbv later).
 * The service never writes a level at boot: it publishes a placeholder and waits for the first
 * request, so the panel keeps whatever brightness the boot loader left until the user moves the
 * slider. A failed transfer leaves one pmsg line and the next request is still served.
 *
 * The AppleARMBacklight conformance is the source-level getMetaClass override (the same shape as
 * ref/UniXNU-pong/drivers/PongPower/PongBacklight.cpp:393-403): the class is registered under its
 * own name at static-init, and getMetaClass answers the real Apple metaclass only for the one
 * published instance. No vtable slot is guessed and no duplicate class name is registered.
 *
 * Ported from UniXNU-gts7xlwifi (https://github.com/rui12366B/UniXNU-gts7xlwifi, c2aa790)
 * package/BacklightProbe.cpp (the T970Backlight service :194-321) and from UniXNU-pong
 * PongBacklight.cpp (the getMetaClass override and the 22H374 property set). Both are
 * BSD-2-Clause-Patent. Copyright (c) 2026, UniXNU-gts7xlwifi contributors. All rights reserved.
 */
#include <pexpert/arm64/board_config.h>
#if defined(PONG) && (DEVELOPMENT || DEBUG) && !SECURE_KERNEL
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/OSKextLib.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>

extern "C" int pong_backlight_set_dbv(uint32_t dbv);
extern "C" void pong_backlight_svc_state(uint32_t state, uint32_t ms);   /* shown by the USB `bl` command */

class T970Backlight;

namespace {
const OSMetaClass *gAppleClass;
T970Backlight *gPublished;

/* The one place the service's brightness unit maps to a panel DBV. Linear for now: the unit IS
 * the DBV, clamped to the panel's 10..2047 range (0..9 are not a valid DBV; the panel is off via
 * a different command, not via DBV 0). A later curve replaces only this function. */
static uint32_t
brightness_to_dbv(uint32_t value)
{
	if (value < 10) {
		return 10;
	}
	if (value > 2047) {
		return 2047;
	}
	return value;
}

/* 27.3.1 CoreBrightness writes brightness-nits (16.16 fixed-point nits) instead of brightness. */
static uint32_t
nits_to_dbv(uint32_t nits_16_16)
{
	const uint32_t lo = 5u << 16;
	const uint32_t hi = 400u << 16;
	uint32_t n = nits_16_16 < lo ? lo : (nits_16_16 > hi ? hi : nits_16_16);
	return 10u + (uint32_t)((uint64_t)(n - lo) * 2037u / (hi - lo));
}
} // namespace

class T970Backlight : public IOService {
	OSDeclareDefaultStructors(T970Backlight)
	uint32_t level = 1029;   /* the last value CoreBrightness asked for; never written at boot */

	void publishLevel();
	void publishCalibration();
public:
	bool start(IOService *provider) override;
	IOReturn setProperties(OSObject *properties) override;
	void free() override;
};

void
T970Backlight::publishLevel()
{
	OSDictionary *item = OSDictionary::withCapacity(3);
	OSDictionary *parameters = OSDictionary::withCapacity(1);
	OSNumber *minimum = OSNumber::withNumber(10ULL, 32);
	OSNumber *maximum = OSNumber::withNumber(2047ULL, 32);
	OSNumber *value = OSNumber::withNumber((uint64_t)level, 32);

	if (item && parameters && minimum && maximum && value) {
		item->setObject("min", minimum);
		item->setObject("max", maximum);
		item->setObject("value", value);
		parameters->setObject("brightness", item);
		setProperty("IODisplayParameters", parameters);
	}
	OSSafeReleaseNULL(item);
	OSSafeReleaseNULL(parameters);
	OSSafeReleaseNULL(minimum);
	OSSafeReleaseNULL(maximum);
	OSSafeReleaseNULL(value);
}

/*
 * CoreBrightness of 27 reads curve[0] of a curve it does not have when the service has no
 * backlight-calibration-parameters, and gives the display up without backlight-marketing-table.
 * The numbers are the limits CoreBrightness itself falls back to (5, 140 and 400 nits, 16.16
 * fixed point), not a measurement of this panel.
 */
void
T970Backlight::publishCalibration()
{
	static const struct { const char *key; uint32_t nits; } limits[] = {
		{"lMinProduct", 5}, {"lMidProduct", 140}, {"lMaxProduct", 400},
		{"lMinPanel", 5}, {"lMidPanel", 140}, {"lMaxPanel", 400},
	};
	uint32_t curve[17];
	OSDictionary *calibration = OSDictionary::withCapacity(6);

	for (uint32_t i = 0; i < 17; i++) {
		curve[i] = (5u << 16) + (395u << 8) * i * i;   /* 5 to 400 nits */
	}
	OSData *marketing = OSData::withBytes(curve, sizeof(curve));

	for (unsigned i = 0; calibration && i < sizeof(limits) / sizeof(limits[0]); i++) {
		OSNumber *number = OSNumber::withNumber((uint64_t)limits[i].nits << 16, 32);

		if (number) {
			calibration->setObject(limits[i].key, number);
		}
		OSSafeReleaseNULL(number);
	}
	if (calibration && marketing) {
		setProperty("backlight-calibration-parameters", calibration);
		setProperty("backlight-marketing-table", marketing);
	}
	OSSafeReleaseNULL(calibration);
	OSSafeReleaseNULL(marketing);
}

bool
T970Backlight::start(IOService *provider)
{
	(void)provider;
	const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");

	gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
	OSSafeReleaseNULL(name);
	if (!gAppleClass) {
		IOLog("T970Backlight: native AppleARMBacklight class unavailable; keep current brightness\n");
		return false;
	}
	gPublished = this;
	setName("AppleARMBacklight");
	setProperty("NativeSandboxGrantProcess", "backboardd");
	setProperty("backlight-control", true);
	setProperty("built-in", true);
	/* Matching key for the 22H374 CoreBrightness adapter in userland/ui_compat18.c; not a panel
	 * description. The adapter only installs when this exact string is present. */
	setProperty("PongPanel", "NT37705 Visionox / SM8475 DSI0");
	publishLevel();
	publishCalibration();
	registerService();
	IOLog("T970Backlight: DCS service ready (pong_backlight=1), level=%u\n", level);
	return true;
}

IOReturn
T970Backlight::setProperties(OSObject *properties)
{
	OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);

	if (!dictionary) {
		return kIOReturnBadArgument;
	}
	OSNumber *brightness = OSDynamicCast(OSNumber, dictionary->getObject("brightness"));
	if (!brightness) {
		OSNumber *nits = OSDynamicCast(OSNumber, dictionary->getObject("brightness-nits"));
		if (!nits) {
			return kIOReturnSuccess;
		}
		const uint32_t dbv = nits_to_dbv(nits->unsigned32BitValue());
		/* Do not overwrite published IODisplayParameters.brightness.value: 27 reads it back
		 * through the quadratic marketing curve on display creation, which would dim on each
		 * backboardd restart. */
		(void)pong_backlight_set_dbv(dbv);
		return kIOReturnSuccess;
	}
	const uint32_t dbv = brightness_to_dbv(brightness->unsigned32BitValue());

	level = dbv;
	/* A failed transfer already left a pmsg line inside pong_backlight_set_dbv; keep serving. */
	(void)pong_backlight_set_dbv(dbv);
	publishLevel();
	return kIOReturnSuccess;
}

void
T970Backlight::free()
{
	if (gPublished == this) {
		gPublished = nullptr;
	}
	IOService::free();
}

/* Manual metaclass definition with a source-level getMetaClass override (PongBacklight.cpp:395-404).
 * gMetaClass is a global object, so its constructor registers "T970Backlight" at static-init; no
 * preModLoad/postModLoad and no late-init object rewrite are needed. */
T970Backlight::MetaClass T970Backlight::gMetaClass;
const OSMetaClass *const T970Backlight::metaClass = &T970Backlight::gMetaClass;
const OSMetaClass *const T970Backlight::superClass = &IOService::gMetaClass;
T970Backlight::T970Backlight(const OSMetaClass *meta) : IOService(meta) {}
T970Backlight::~T970Backlight() {}
const OSMetaClass *
T970Backlight::getMetaClass() const
{
	return __atomic_load_n(&gPublished, __ATOMIC_ACQUIRE) == this ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(T970Backlight, IOService, )
OSDefineDefaultStructors(T970Backlight, IOService)

/*
 * The native class comes from AppleARMPlatform, which initializes asynchronously after the framebuffer has
 * started (PongBacklight.cpp:222-233 polls for it every 100 ms until a deadline). So the service is brought up
 * from a thread of its own that waits for the class, up to two minutes, and then attaches as before.
 */
static void
t970_backlight_bringup(void *arg, wait_result_t)
{
	IOService *display = static_cast<IOService *>(arg);
	const OSMetaClass *native = nullptr;
	unsigned waited = 0;

	for (; waited < 1200 && !native; waited++) {
		const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");

		native = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
		OSSafeReleaseNULL(name);
		if (!native) {
			IOSleep(100);
		}
	}
	if (!native) {
		IOLog("T970Backlight: native AppleARMBacklight class still unavailable after %u ms; keep current brightness\n", waited * 100);
		pong_backlight_svc_state(2, waited * 100);
		display->release();
		return;
	}
	IOLog("T970Backlight: native AppleARMBacklight class ready after %u ms\n", waited * 100);
	pong_backlight_svc_state(3, waited * 100);
	T970Backlight *service = OSTypeAlloc(T970Backlight);
	if (service) {
		if (!service->init() || !service->attach(display) || !service->start(display)) {
			if (service->getProvider()) {
				service->detach(display);
			}
			service->release();
			pong_backlight_svc_state(4, waited * 100);
		} else {
			pong_backlight_svc_state(5, waited * 100);
		}
		/* on success the service and the DSI0 handoff persist until reboot */
	}
	display->release();
}

extern "C" void
pong_backlight_t970_start(IOService *display)
{
	static bool started;
	unsigned enabled = 1;      /* pong_backlight=0 turns the service off (the owner confirmed the slider 11-11) */
	thread_t thread;

	PE_parse_boot_argn("pong_backlight", &enabled, sizeof(enabled));
	if (!enabled || started || !display) {
		return;
	}
	started = true;
	pong_backlight_svc_state(1, 0);
	display->retain();
	if (kernel_thread_start(t970_backlight_bringup, display, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		display->release();
	}
}
#endif /* PONG && (DEVELOPMENT || DEBUG) && !SECURE_KERNEL */
