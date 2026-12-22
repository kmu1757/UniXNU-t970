// iOSPort: rui12366B/UniXNU-gts7xlwifi 88b34f9 package/T970AudioService.cpp, unchanged except the include path, the PONG guard and
// the host clock selector (4), which is refused here: the 19.2 MHz clock is already corrected inside audiomxd by
// /pong/libpong-audio-codecs18.dylib (userland/audio_clock18.h), and doing both would fight (work/sound_scope/SCOPE.md 3.1-4).
#include <pexpert/arm64/board_config.h>
#if defined(PONG)
// SPDX-License-Identifier: BSD-2-Clause-Patent
// The audio service iOS's audio server plug-in opens (hal/T970AudioPlugIn.c, interface in T970AudioAbi.h). The service maps the
// control page and the playback ring that T970Audio.cpp owns and passes start and stop requests to its thread; the samples
// themselves never pass through here. T970Audio.cpp registers this file's classes (static initializer taken out of __mod_init_func
// by the build, as T970Battery.cpp) and starts the service once the amplifiers and the DSP answer (t970-audio bit 32).
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include "../../bsd/dev/qcom/T970AudioAbi.h"

extern "C" IOBufferMemoryDescriptor *t970_audio_memory(uint32_t type);   // retained; null when absent
extern "C" int t970_audio_request(uint32_t selector);                     // 0 accepted
// [0] service state (1 published; negative: the step that failed), [1] opens, [2] closes, [3] requests, [4] refused requests,
// [5] memory maps
extern "C" {volatile int32_t t970_audio_service[8];}
class T970Audio : public IOService {
    OSDeclareDefaultStructors(T970Audio)
public:
    bool startAudio() {
        // iOS's audio server is sandboxed against unknown user clients; the kernel lets these processes open this service.
        setProperty("NativeSandboxGrantProcess", "audiomxd,mediaserverd");
        setProperty("IOUserClientClass", "T970AudioUserClient");
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(T970Audio, IOService)

class T970AudioUserClient : public IOUserClient {
    OSDeclareDefaultStructors(T970AudioUserClient)
    task_t owner = nullptr;
public:
    bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(task, security, type, properties)) return false;
        owner = task;
        return true;
    }
    bool start(IOService *provider) override {
        if (!OSDynamicCast(T970Audio, provider) || !IOUserClient::start(provider)) return false;
        t970_audio_service[1] = t970_audio_service[1] + 1;
        return true;
    }
    IOReturn clientClose() override {
        // The plug-in's process went away or closed: nothing plays from its rings any more.
        t970_audio_request(T970AudioStopOutput);
        t970_audio_request(T970AudioStopInput);
        t970_audio_service[2] = t970_audio_service[2] + 1;
        terminate();
        return kIOReturnSuccess;
    }
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override {
        IOBufferMemoryDescriptor *m = t970_audio_memory(type);
        if (!m) return kIOReturnBadArgument;
        *options = 0;
        *memory = m;   // the caller consumes the reference
        t970_audio_service[5] = t970_audio_service[5] + 1;
        return kIOReturnSuccess;
    }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch, OSObject *target,
                            void *reference) override {
        if (selector == T970AudioSetHostClock) return kIOReturnUnsupported;   // audio_clock18.h does it in audiomxd
        if (selector > T970AudioStopInput || args->scalarInputCount || args->structureInputSize) return kIOReturnBadArgument;
        t970_audio_service[3] = t970_audio_service[3] + 1;
        if (t970_audio_request(selector)) {t970_audio_service[4] = t970_audio_service[4] + 1; return kIOReturnNotReady;}
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(T970AudioUserClient, IOUserClient)

// Called by T970Audio.cpp once the speaker path is ready and this file's classes are registered.
extern "C" void t970_audio_service_start(void) {
    T970Audio *audio = OSTypeAlloc(T970Audio);
    if (!audio || !audio->init() || !audio->attach(IOService::getPlatform())) {
        if (audio) audio->release();
        t970_audio_service[0] = -1;
        return;
    }
    if (!audio->start(IOService::getPlatform()) || !audio->startAudio()) {
        t970_audio_service[0] = -2;
        audio->detach(IOService::getPlatform());
        audio->release();
        return;
    }
    t970_audio_service[0] = 1;
    audio->release();   // the platform's attachment keeps it
}

#endif /* PONG */
