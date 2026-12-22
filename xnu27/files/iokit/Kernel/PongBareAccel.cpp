/*
 * SM-T970 (no GPU yet): a stand-in for an IOAcceleratorES with no Metal plugin properties.
 *
 * CoreAnimation's CAMetalContextCreate waits, once per process, up to 300 x 100 ms for an IOAcceleratorES service
 * before it looks for a GPU (QuartzCore 22H374 __CAMetalContextCreate_block_invoke: IOServiceMatching("IOAcceleratorES"),
 * IOServiceGetMatchingServices, usleep(100000), at most 300 times). With none (the Adreno backend publishes its own only
 * with pong_metal=1), WebKit's GPU process stalls there on its first drawing (CA::CG::Queue::render_callback ->
 * CA::CG::AccelRenderer::acquire -> CAMetalContextCreate), draws nothing and is terminated as unresponsive after about
 * 15 s: Safari's page stays blank. Found, the accelerator has no MetalPluginName, Metal finds no device and
 * CoreAnimation keeps its software renderer (ref/G986N-iOS MiniIOMobileFramebuffer.cpp, the same on iOS 16).
 *
 * The first try (11-15 03:15) published the Adreno platform's AGXAccelerator through its late-bound IOAcceleratorES
 * metaclass and hung the kernel. This one makes no class: a plain IOService is published, and IOService.cpp's
 * copyExistingServices() answers a lookup of the class name "IOAcceleratorES" that finds nothing with it.
 * USB `bareaccel` publishes it; boot argument pong_accel_standin=1 also does at boot (pong_wifi_tools.c).
 */
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>

extern "C" void pong_ramoops_diagnostic_write(const char *, int);
extern "C" int pong_publish_bare_accelerator(void);

IOService * pong_accel_standin;         /* read by IOService::copyExistingServices() */

extern "C" int
pong_publish_bare_accelerator(void)
{
	IOService * service;

	if (pong_accel_standin != NULL) {
		return 1;
	}
	service = new IOService;
	if (service == NULL) {
		return -1;
	}
	if (!service->init()) {
		service->release();
		return -2;
	}
	service->setName("PongSoftwareAccelerator");
	service->setProperty("PongAcceleratorStandIn", true);
	if (!service->attach(IOService::getPlatform())) {
		service->release();
		return -3;
	}
	service->registerService();
	pong_accel_standin = service;
	{
		static const char message[] = "PONG ACCEL: IOAcceleratorES stand-in without a Metal plugin (CoreAnimation software renderer)\n";

		IOLog("%s", message);
		pong_ramoops_diagnostic_write(message, sizeof(message) - 1);
	}
	return 0;
}
