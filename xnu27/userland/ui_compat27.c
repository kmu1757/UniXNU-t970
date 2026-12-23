/* SPDX-License-Identifier: MIT
 * iPadOS 27.3.1 (24C101) runtime adapter for the SM-T970: userland/ui_compat18.c with the parts this tablet needs, moved to 27.3.1.
 *
 * Left out on purpose: every setup-assistant and activation hook of the 18.7 file, the iPhone identity and status bar, the keyboard and
 * wallpaper seeds, the phone panel's brightness curve, and the icon-scaler and Settings > About patches (their targets are gone in 27).
 * A patch that does not go in says so in one line, "Pong UI27: SKIPPED ...". Comments kept from the 18.7 file name 22H374, where the
 * behaviour was seen; the class, method and address facts were read again from the 24C101 shared cache. Nothing here has run on 27.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CoreGraphics.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <mach/mach.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/ucontext.h>
#include <unistd.h>
#include "touch.h"

static bool software_composition,scanout_format,renderer_installed,format_installed;
static bool springboard_process,personas_installed;
static bool launchservices_process,launchservices_installed;
static bool installd_process,installd_directory_installed;
static bool pluginkit_process,pluginkit_directory_attempted;
static bool own_directory(const char *path);
static void launchservices_directories(void);
static void installd_directory(void);
static void pluginkit_directory(void);
void pong_boot_snapshot_start(const char *name);
void pong_audio_volume27_start(void);

static char abi_type_kind(const char *type)
{
    /* Objective-C qualifiers describe ownership/direction, not the register
     * ABI. Darwin24 declares NSError ** as o^@; checking its first byte
     * against '^' silently disabled the PosterBoard storage adapter. */
    if(!type)return 0;
    while(*type && strchr("rnNoORV",*type))type++;
    return *type;
}
static bool method_abi(Method method,const char *result,unsigned argc,const char *arguments)
{
    if(!method || method_getNumberOfArguments(method)!=argc+2)return false;
    char *type=method_copyReturnType(method);
    char kind=abi_type_kind(type);
    bool valid=kind && strchr(result,kind);
    free(type);
    for(unsigned i=0;valid && i<argc;i++) {
        type=method_copyArgumentType(method,i+2);
        valid=abi_type_kind(type)==arguments[i];
        free(type);
    }
    return valid;
}

/* ---- what was installed, and one line for each patch that was not ---- */
enum patch {P_JETSAM,P_BATTERY,P_PERSONA,P_MANIFEST,P_RENDERER,P_FORMAT,P_WAKE,P_PLUGINKIT,P_INSTALLD,P_LS,P_POSTER_VOLUME,
    P_POSTER_STORE,P_POSTER_DB,P_MOTION,P_CI,P_POWERUI,P_CONTAINER,P_COUNT};
static struct {const char *what,*state;} patches[P_COUNT]={
    [P_JETSAM]={"PosterBoard memory policy (RBJetsamPropertyManager)",NULL},
    [P_BATTERY]={"absent internal battery (BCBatteryDeviceController)",NULL},
    [P_PERSONA]={"single-user containers (MCMUserIdentityCache)",NULL},
    [P_MANIFEST]={"initial persona registry (UMDPersonaManifest)",NULL},
    [P_RENDERER]={"software compositor (QuartzCore AccelServer::renderer)",NULL},
    [P_FORMAT]={"BGRA scanout (QuartzCore framebuffer_pixel_format)",NULL},
    [P_WAKE]={"screen wake (SBBacklightController)",NULL},
    [P_PLUGINKIT]={"annotation directory (PKDAnnotationStore)",NULL},
    [P_INSTALLD]={"installd directory (MIDaemonConfiguration)",NULL},
    [P_LS]={"LaunchServices directories (_LSDefaults)",NULL},
    [P_POSTER_VOLUME]={"unencrypted Data attributes (NSURL pbf_)",NULL},
    [P_POSTER_STORE]={"poster store directory (PBFPosterExtensionDataStoreXPCServiceGlue)",NULL},
    [P_POSTER_DB]={"absent poster database (PBFPosterExtensionDataStoreSQLiteDatabase)",NULL},
    [P_MOTION]={"no motion hardware (CMMotionActivityManager)",NULL},
    [P_CI]={"CPU CoreImage fallback (CIContext)",NULL},
    [P_POWERUI]={"external power state (PowerUISmartChargeManager)",NULL},
    [P_CONTAINER]={"backboardd directory (BSSystemContainerForCurrentProcessPathProvider)",NULL},
};
static const char in_place[]="installed",not_loaded[]="class or image never loaded, or its user, directory or IOKit symbols were not there";
static void want(enum patch id) {if(!patches[id].state)patches[id].state=not_loaded;}
static void installed(enum patch id)
{
    if(patches[id].state==in_place)return;
    patches[id].state=in_place;
    fprintf(stderr,"Pong UI27: %s installed\n",patches[id].what);
}
/* Image callbacks try again on every load: one line for each new reason. */
static void refused(enum patch id,const char *reason)
{
    if(patches[id].state==reason || patches[id].state==in_place)return;
    patches[id].state=reason;
    fprintf(stderr,"Pong UI27: SKIPPED %s: %s\n",patches[id].what,reason);
}
static Method hookable(enum patch id,Class cls,const char *name,bool of_class,const char *result,unsigned argc,const char *arguments)
{
    if(!cls)return NULL;   /* not loaded yet, reported by report_skipped */
    SEL selector=sel_registerName(name);
    Method method=of_class?class_getClassMethod(cls,selector):class_getInstanceMethod(cls,selector);
    if(method_abi(method,result,argc,arguments))return method;
    refused(id,method?"method type changed":"method missing");
    return NULL;
}
static void report_skipped(void *unused)
{
    (void)unused;
    for(unsigned i=0;i<P_COUNT;i++)if(patches[i].state==not_loaded)
        fprintf(stderr,"Pong UI27: SKIPPED %s: %s\n",patches[i].what,not_loaded);
}

/* ---- runningboardd ---- */
/* The adapted launch cache has one canonical LaunchDaemons directory. That
 * loses launchd's Angel classification for PosterBoard: RunningBoard chose
 * the SystemXPCService 6 MiB defaults instead of its stock Angel policy.
 * Use an identity view ONLY for this synchronous policy lookup. The original
 * identity, bundle, PID, entitlements and service registration stay native.
 * RunningBoard still constructs its own limits from the matching board plist.
 */
static IMP poster_jetsam_original;
static Class poster_jetsam_identity;
static char poster_jetsam_source_key;
static id poster_jetsam_source(id self)
{ return objc_getAssociatedObject(self,&poster_jetsam_source_key); }
static unsigned char poster_jetsam_service_type(id self,SEL selector)
{ (void)self;(void)selector;return 3; /* native osServiceType: Angel */ }
static BOOL poster_jetsam_is_application(id self,SEL selector)
{ (void)self;(void)selector;return NO; }
static id poster_jetsam_label(id self,SEL selector)
{ return ((id(*)(id,SEL))objc_msgSend)(poster_jetsam_source(self),selector); }
static id poster_jetsam_forward(id self,SEL selector,SEL query)
{ (void)selector;(void)query;return poster_jetsam_source(self); }
static BOOL poster_jetsam_responds(id self,SEL selector,SEL query)
{ (void)selector;return ((BOOL(*)(id,SEL,SEL))objc_msgSend)(poster_jetsam_source(self),sel_registerName("respondsToSelector:"),query); }
static id poster_jetsam_properties(id self,SEL selector,int pid,id identity,id bundle,BOOL platform)
{
    SEL label_query=sel_registerName("consistentLaunchdJobLabel");
    Method label=identity?class_getInstanceMethod(object_getClass(identity),label_query):NULL;
    if(method_abi(label,"@",0,"")) {
        id value=((id(*)(id,SEL))objc_msgSend)(identity,label_query);
        if(value && CFEqual((CFTypeRef)value,CFSTR("com.apple.PosterBoard"))) {
            id view=((id(*)(id,SEL))objc_msgSend)((id)poster_jetsam_identity,sel_registerName("new"));
            if(view) {
                objc_setAssociatedObject(view,&poster_jetsam_source_key,identity,OBJC_ASSOCIATION_RETAIN_NONATOMIC);
                id result=((id(*)(id,SEL,int,id,id,BOOL))poster_jetsam_original)(self,selector,pid,view,bundle,platform);
                ((void(*)(id,SEL))objc_msgSend)(view,sel_registerName("release"));
                static unsigned reported;
                if(__atomic_fetch_add(&reported,1,__ATOMIC_RELAXED)<3)
                    fprintf(stderr,"Pong UI27: native Angel memory policy selected for PosterBoard\n");
                return result;
            }
        }
    }
    return ((id(*)(id,SEL,int,id,id,BOOL))poster_jetsam_original)(self,selector,pid,identity,bundle,platform);
}

static void poster_jetsam_image(const struct mach_header *header,intptr_t slide)
{
    (void)header;(void)slide;
    if(poster_jetsam_original)return;
    Class manager=objc_lookUpClass("RBJetsamPropertyManager");
    Class identity=objc_lookUpClass("RBSProcessIdentity");
    SEL query=sel_registerName("jetsamPropertiesForProcess:identity:bundleProperties:isPlatformBinary:");
    Method method=hookable(P_JETSAM,manager,sel_getName(query),false,"@",4,"i@@B");
    Method type=hookable(P_JETSAM,identity,"osServiceType",false,"C",0,"");
    if(!method || !type)return;
    Class view=objc_allocateClassPair(objc_lookUpClass("NSObject"),"PongPosterJetsamIdentity27",0);
    if(!view)return;
    if(!class_addMethod(view,sel_registerName("osServiceType"),(IMP)poster_jetsam_service_type,method_getTypeEncoding(type)) ||
       !class_addMethod(view,sel_registerName("isApplication"),(IMP)poster_jetsam_is_application,"B16@0:8") ||
       !class_addMethod(view,sel_registerName("consistentLaunchdJobLabel"),(IMP)poster_jetsam_label,"@16@0:8") ||
       !class_addMethod(view,sel_registerName("forwardingTargetForSelector:"),(IMP)poster_jetsam_forward,"@24@0:8:16") ||
       !class_addMethod(view,sel_registerName("respondsToSelector:"),(IMP)poster_jetsam_responds,"B24@0:8:16")) {
        objc_disposeClassPair(view);return;
    }
    objc_registerClassPair(view);poster_jetsam_identity=view;
    poster_jetsam_original=method_setImplementation(method,(IMP)poster_jetsam_properties);
    installed(P_JETSAM);
}

/* ---- shared policies ---- */
/* Same single-user container policy as the working iOS16 port. Native
 * UID containers remain in use. Do not disable launchd's Darwin24 proxy
 * personas, which are separate from per-user MCM persona containers. */
static BOOL no_container_personas(id self,SEL selector)
{ (void)self;(void)selector;return NO; }

static IMP battery_original;
static CFMutableDictionaryRef (*service_matching)(const char *);
static uint32_t (*matching_service)(uint32_t,CFDictionaryRef);
static int (*release_service)(uint32_t);
static id internal_battery(id self,SEL selector)
{
    CFMutableDictionaryRef match=service_matching("IOPMPowerSource");
    if(!match)return ((id(*)(id,SEL))battery_original)(self,selector);
    uint32_t source=matching_service(0,match); /* consumes match */
    if(source) {
        release_service(source);
        return ((id(*)(id,SEL))battery_original)(self,selector);
    }
    static unsigned reported;
    if(__atomic_fetch_add(&reported,1,__ATOMIC_RELAXED)==0)
        fprintf(stderr,"Pong UI27: no physical power source; omit unavailable battery status\n");
    return nil;
}

static void springboard_platform_policy(void)
{
    if(!springboard_process || battery_original)return;
    Class cls=objc_lookUpClass("BCBatteryDeviceController");
    Method method=hookable(P_BATTERY,cls,"sb_deviceInternalBattery",false,"@",0,"");
    if(!method)return;
    service_matching=(__typeof__(service_matching))dlsym(RTLD_DEFAULT,"IOServiceMatching");
    matching_service=(__typeof__(matching_service))dlsym(RTLD_DEFAULT,"IOServiceGetMatchingService");
    release_service=(__typeof__(release_service))dlsym(RTLD_DEFAULT,"IOObjectRelease");
    if(!service_matching || !matching_service || !release_service)return;
    battery_original=method_setImplementation(method,(IMP)internal_battery);
    installed(P_BATTERY);
}

static void container_persona_policy(void)
{
    if(personas_installed)return;
    Class cls=objc_lookUpClass("MCMUserIdentityCache");
    Method method=hookable(P_PERSONA,cls,"personasAreSupported",true,"Bc",0,"");
    if(!method)return;
    method_setImplementation(method,(IMP)no_container_personas);
    personas_installed=true;
    installed(P_PERSONA);
}

/* ---- usermanagerd ---- */
/* A new unencrypted Data has no persona.kb. In 22H374 --init can finish
 * without creating it, but the daemon's disk loader then aborts on ENOENT.
 * Let the matching executable's own platform class create and serialize
 * its empty initial registry. No plist schema, users, key material or
 * persona IDs are fabricated; existing registries are never replaced.
 * True only when this call published the registry. */
static bool initialize_persona_manifest(void)
{
    const char *path="/private/var/keybags/persona.kb";
    struct stat st;
    if(geteuid()!=0 || lstat(path,&st)==0 || errno!=ENOENT)return false;
    if(lstat("/private/var/keybags",&st)!=0 || !S_ISDIR(st.st_mode) ||
       st.st_uid!=0 || (st.st_mode&0077)){refused(P_MANIFEST,"/private/var/keybags is not a root-only directory");return false;}
    Class cls=objc_lookUpClass("UMDPersonaManifest");
    SEL make=sel_registerName("manifest"),encode=sel_registerName("dataValue");
    if(!cls)refused(P_MANIFEST,"class not in this program");   /* at once: --init ends before report_skipped */
    if(!hookable(P_MANIFEST,cls,"manifest",true,"@",0,""))return false;
    id manifest=((id(*)(id,SEL))objc_msgSend)((id)cls,make);
    if(!manifest)refused(P_MANIFEST,"no manifest object");
    if(!manifest || !hookable(P_MANIFEST,object_getClass(manifest),"dataValue",false,"@",0,""))return false;
    id data=((id(*)(id,SEL))objc_msgSend)(manifest,encode);
    CFIndex length=data && CFGetTypeID((CFTypeRef)data)==CFDataGetTypeID()?CFDataGetLength((CFDataRef)data):0;
    if(length<=0 || length>4*1024*1024){refused(P_MANIFEST,"no usable registry data");return false;}
    /* Publish only a complete registry. A crash during the old direct
     * O_EXCL write left a truncated persona.kb that all later boots kept. */
    char temporary[]="/private/var/keybags/.persona.kb.pong.XXXXXX";
    int fd=mkstemp(temporary);
    if(fd<0){refused(P_MANIFEST,"registry file not created");return false;}
    (void)fcntl(fd,F_SETFD,FD_CLOEXEC);
    const UInt8 *bytes=CFDataGetBytePtr((CFDataRef)data);
    size_t written=0;
    while(written<(size_t)length) {
        ssize_t n=write(fd,bytes+written,(size_t)length-written);
        if(n<0 && errno==EINTR)continue;
        if(n<=0)break;
        written+=(size_t)n;
    }
    int saved=0;
    if(written!=(size_t)length || fsync(fd)!=0)saved=errno?errno:EIO;
    if(close(fd)!=0 && !saved)saved=errno;
    bool published=false;
    if(!saved) {
        if(link(temporary,path)==0)published=true;
        else if(errno!=EEXIST)saved=errno;
    }
    (void)unlink(temporary);
    if(saved) {
        refused(P_MANIFEST,"registry write failed");
        fprintf(stderr,"Pong UI27: native persona registry write failed errno=%d\n",saved);
    } else if(published) {
        installed(P_MANIFEST);
        int directory=open("/private/var/keybags",O_RDONLY|O_DIRECTORY|O_NOFOLLOW|O_CLOEXEC);
        if(directory>=0) {
            if(fsync(directory)!=0)
                fprintf(stderr,"Pong UI27: persona registry published; directory sync errno=%d\n",errno);
            (void)close(directory);
        }
        fprintf(stderr,"Pong UI27: serialized the initial persona registry (%ld bytes)\n",(long)length);
    }
    return published;
}

/* ---- code patches in the shared cache (backboardd) ---- */
static bool executable_image_range(const struct mach_header_64 *header,intptr_t slide,
                                   uintptr_t target,size_t bytes)
{
    if(!bytes || (uintptr_t)(header+1)>UINTPTR_MAX-header->sizeofcmds)return false;
    const struct load_command *lc=(const void *)(header+1);
    const char *end=(const char *)lc+header->sizeofcmds;
    for(uint32_t i=0;i<header->ncmds;i++) {
        if((const char *)lc+sizeof(*lc)>end || lc->cmdsize<sizeof(*lc) ||
           lc->cmdsize>(size_t)(end-(const char *)lc))return false;
        if(lc->cmd==LC_SEGMENT_64 && lc->cmdsize>=sizeof(struct segment_command_64)) {
            const struct segment_command_64 *segment=(const void *)lc;
            const vm_prot_t needed=VM_PROT_READ|VM_PROT_EXECUTE;
            uintptr_t start;
            if((segment->initprot&needed)==needed) {
                if(slide>=0) {
                    if(segment->vmaddr>UINTPTR_MAX-(uintptr_t)slide)return false;
                    start=(uintptr_t)segment->vmaddr+(uintptr_t)slide;
                } else {
                    uintptr_t amount=0-(uintptr_t)slide;
                    if(segment->vmaddr<amount)return false;
                    start=(uintptr_t)segment->vmaddr-amount;
                }
                if(segment->vmsize<=UINTPTR_MAX-start && target>=start &&
                   target-start<=segment->vmsize && bytes<=segment->vmsize-(target-start))return true;
            }
        }
        lc=(const void *)((const char *)lc+lc->cmdsize);
    }
    return false;
}

/* 27.3.1's sys_icache_invalidate is dsb + ic ivau only and its sys_dcache_flush a bare dsb (read from the 24C101 cache): Apple's cores
 * keep instruction fetch coherent with the data cache. The A55 and A77 may not, so the changed words are cleaned by address first. */
static void code_sync(uintptr_t start,size_t bytes)
{
    for(uintptr_t p=start&~(uintptr_t)63;p<start+bytes;p+=64)__asm__ volatile("dc cvau, %0"::"r"(p));
    __asm__ volatile("dsb ish");
    for(uintptr_t p=start&~(uintptr_t)63;p<start+bytes;p+=64)__asm__ volatile("ic ivau, %0"::"r"(p));
    __asm__ volatile("dsb ish\n\tisb");
}

static bool install_compositor_code(const struct mach_header *header,intptr_t slide,uintptr_t offset,
    enum patch id,const uint32_t *expected,const uint32_t *replacement,size_t bytes)
{
    if(offset>UINTPTR_MAX-(uintptr_t)header || !bytes || bytes>vm_page_size)return false;
    const char *const label=patches[id].what;
    uintptr_t target=(uintptr_t)header+offset;
    if(!executable_image_range((const void *)header,slide,target,bytes)) {
        refused(id,"outside the executable image range");return false;
    }
    if(memcmp((const void *)target,expected,bytes)) {
        refused(id,"entry instructions differ");return false;
    }
    const vm_address_t page=target&~((vm_address_t)vm_page_size-1);
    if(target-page>vm_page_size-bytes)return false;
    kern_return_t kr=vm_protect(mach_task_self(),page,vm_page_size,FALSE,
                               VM_PROT_READ|VM_PROT_WRITE|VM_PROT_COPY);
    if(kr!=KERN_SUCCESS) {
        fprintf(stderr,"Pong UI27: %s protection failed %d\n",label,kr);refused(id,"page not writable");return false;
    }
    memcpy((void *)target,replacement,bytes);
    code_sync(target,bytes);
    kr=vm_protect(mach_task_self(),page,vm_page_size,FALSE,VM_PROT_READ|VM_PROT_EXECUTE);
    if(kr!=KERN_SUCCESS) {
        memcpy((void *)target,expected,bytes);
        code_sync(target,bytes);
        (void)vm_protect(mach_task_self(),page,vm_page_size,FALSE,VM_PROT_READ|VM_PROT_EXECUTE);
        fprintf(stderr,"Pong UI27: %s RX restore failed %d; original restored\n",label,kr);
        refused(id,"page protection not restored");return false;
    }
    installed(id);return true;
}

static bool boot_option(const char *key)
{
    char args[2048];size_t size=sizeof(args)-1;
    if(sysctlbyname("kern.bootargs",args,&size,NULL,0))return false;
    args[size<sizeof(args)?size:sizeof(args)-1]='\0';
    const size_t length=strlen(key);
    for(const char *p=args;(p=strstr(p,key));p+=length) {
        if((p==args || p[-1]==' ' || p[-1]=='\t') &&
           (p[length]=='\0' || p[length]==' ' || p[length]=='\t'))return true;
    }
    return false;
}

/* 24C101 QuartzCore, UUID F490AD80-4416-30A1-B081-D7CD1386AC61, header at 0x18430f000 in the cache:
 *   CA::WindowServer::AccelServer::renderer()               +0x2ddc4
 *   CA::WindowServer::IOMFBDisplay::framebuffer_pixel_format() +0x79300
 * renderer() answering nullptr selects QuartzCore's own software compositor, as in 18.7 (pong_ui_software=1). The format function is held
 * at uncompressed BGRA: the display driver takes nothing else, and 27 answers half float or 10 bit for this display otherwise. Entry
 * words were read from the original cache and from the copy without PAC instructions; they are the same in both. */
static void compositor_image(const struct mach_header *header,intptr_t slide)
{
    container_persona_policy();
    springboard_platform_policy();
    launchservices_directories();
    installd_directory();
    pluginkit_directory();
    if((!software_composition || renderer_installed) && (!scanout_format || format_installed))return;
    if(header->magic!=MH_MAGIC_64)return;
    const struct mach_header_64 *h=(const struct mach_header_64 *)header;
    static const unsigned char expected_uuid[16]={
        0xf4,0x90,0xad,0x80,0x44,0x16,0x30,0xa1,0xb0,0x81,0xd7,0xcd,0x13,0x86,0xac,0x61};
    const struct load_command *lc=(const void *)(h+1);
    const char *end=(const char *)lc+h->sizeofcmds;
    bool matched=false,quartzcore=false;
    for(uint32_t i=0;i<h->ncmds;i++) {
        if((const char *)lc+sizeof(*lc)>end || lc->cmdsize<sizeof(*lc) ||
           lc->cmdsize>(size_t)(end-(const char *)lc))return;
        if(lc->cmd==LC_UUID && lc->cmdsize==sizeof(struct uuid_command))
            matched=memcmp(((const struct uuid_command *)lc)->uuid,expected_uuid,16)==0;
        if(lc->cmd==LC_ID_DYLIB && lc->cmdsize>=sizeof(struct dylib_command)) {
            const uint32_t at=((const struct dylib_command *)lc)->dylib.name.offset;
            quartzcore=at<lc->cmdsize && !strncmp((const char *)lc+at,"/System/Library/Frameworks/QuartzCore.framework/QuartzCore",lc->cmdsize-at);
        }
        lc=(const void *)((const char *)lc+lc->cmdsize);
    }
    if(!quartzcore)return;
    if(!matched) {
        if(software_composition)refused(P_RENDERER,"QuartzCore UUID is not 24C101's");
        if(scanout_format)refused(P_FORMAT,"QuartzCore UUID is not 24C101's");
        return;
    }
    static const uint32_t renderer_expected[]={0xd503237f,0xa9be4ff4,0xa9017bfd,0x910043fd,0xaa0003f3,0xf9431800};
    static const uint32_t cpu_renderer[]={0xd2800000,0xd65f03c0,0xd503201f,0xd503201f,0xd503201f,0xd503201f}; /* return nullptr */
    if(software_composition && !renderer_installed)renderer_installed=install_compositor_code(header,slide,0x2ddc4,P_RENDERER,
        renderer_expected,cpu_renderer,sizeof(renderer_expected));
    static const uint32_t format_expected[]={0xd503237f,0x6dbc23e9,0xa90157f6,0xa9024ff4,0xa9037bfd,0x9100c3fd};
    static const uint32_t bgra_format[]={0x528a4820,0x72a848e0,0xd65f03c0,0xd503201f,0xd503201f,0xd503201f}; /* return 'BGRA' */
    if(scanout_format && !format_installed)format_installed=install_compositor_code(header,slide,0x79300,P_FORMAT,
        format_expected,bgra_format,sizeof(format_expected));
}

/* ---- SpringBoard ---- */
static id singleton(const char *name,const char *accessor)
{
    Class cls=objc_lookUpClass(name);SEL selector=sel_registerName(accessor);
    return method_abi(cls?class_getClassMethod(cls,selector):NULL,"@",0,"")?
        ((id(*)(id,SEL))objc_msgSend)((id)cls,selector):nil;
}

static void wake_home(void *unused)
{
    (void)unused;
    id screen=((id(*)(id,SEL))objc_msgSend)((id)objc_lookUpClass("UIScreen"),sel_registerName("mainScreen"));
    if(screen) {
        CGRect native=((CGRect(*)(id,SEL))objc_msgSend)(screen,sel_registerName("nativeBounds"));
        CGRect logical=((CGRect(*)(id,SEL))objc_msgSend)(screen,sel_registerName("bounds"));
        double scale=((double(*)(id,SEL))objc_msgSend)(screen,sel_registerName("scale"));
        double nativeScale=((double(*)(id,SEL))objc_msgSend)(screen,sel_registerName("nativeScale"));
        fprintf(stderr,"Pong UI27: screen native=%.0fx%.0f logical=%.2fx%.2f scale=%.2f nativeScale=%.2f\n",
            native.size.width,native.size.height,logical.size.width,logical.size.height,scale,nativeScale);
    }
    /* 27: one controller a display, and preventIdleSleepForNumberOfSeconds: is gone (the 24C101 cache). SBDisableAutoDim below keeps the
     * screen on; its name is still in that cache, its effect is not tried. */
    id backlight=singleton("SBBacklightController","sharedInstanceForMainDisplay"),lock=singleton("SBLockScreenManager","sharedInstance");
    SEL wake=sel_registerName("turnOnScreenFullyWithBacklightSource:");
    if(backlight && hookable(P_WAKE,object_getClass(backlight),"turnOnScreenFullyWithBacklightSource:",false,"v",1,"q")) {
        ((void(*)(id,SEL,long long))objc_msgSend)(backlight,wake,0);installed(P_WAKE);
    } else if(!backlight)refused(P_WAKE,"SBBacklightController sharedInstanceForMainDisplay unavailable");
    SEL locked=sel_registerName("isUILocked"),unlock=sel_registerName("unlockUIFromSource:withOptions:");
    if(lock && method_abi(class_getInstanceMethod(object_getClass(lock),locked),"Bc",0,"") &&
       ((BOOL(*)(id,SEL))objc_msgSend)(lock,locked) &&
       method_abi(class_getInstanceMethod(object_getClass(lock),unlock),"Bc",2,"i@")) {
        BOOL accepted=((BOOL(*)(id,SEL,int,id))objc_msgSend)(lock,unlock,24,nil);
        fprintf(stderr,"Pong UI27: native home request accepted=%d\n",accepted);
    }
    fprintf(stderr,"Pong UI27: main queue wake completed backlight=%d lockscreen=%d\n",backlight!=nil,lock!=nil);
}

/* ---- writable directories: installd, pkd, lsd, backboardd ---- */
static bool own_directory(const char *path)
{
    if(mkdir(path,0700) && errno!=EEXIST)return false;
    struct stat st;
    return lstat(path,&st)==0 && S_ISDIR(st.st_mode) && st.st_uid==geteuid();
}

static CFURLRef installd_library,pluginkit_container;
static id installation_library(id self,SEL selector)
{ (void)self;(void)selector;return (id)installd_library; }
static id plugin_state_container(id self,SEL selector)
{ (void)self;(void)selector;return (id)pluginkit_container; }

/* The services20 exception stack ends at 22H374's
 * -[PKDAnnotationStore containerURL] + 0xd8: its class-10 com.apple.pkd
 * query fails with error 52. Give this daemon's annotation store a real
 * directory on Data. Keep the stock database filename, serialization,
 * extension discovery and app container/security providers unchanged.
 * A system or mobile instance uses its own UID-owned home, never another
 * user's container. An unavailable directory retains the native failure.
 */
static void pluginkit_directory(void)
{
    if(!pluginkit_process || pluginkit_directory_attempted)return;
    const uid_t uid=geteuid();
    if(uid!=0 && uid!=501)return;
    Class cls=objc_lookUpClass("PKDAnnotationStore");
    Method method=hookable(P_PLUGINKIT,cls,"containerURL",false,"@",0,"");
    if(!method)return;
    pluginkit_directory_attempted=true;
    const char *home=uid==0?"/private/var/root/Library":"/private/var/mobile/Library";
    char parent[128],path[160];
    snprintf(parent,sizeof(parent),"%s/Pong",home);
    snprintf(path,sizeof(path),"%s/PlugInKit",parent);
    if(!own_directory(home) || !own_directory(parent) || !own_directory(path)) {
        fprintf(stderr,"Pong UI27: annotation directory unavailable uid=%u errno=%d\n",uid,errno);
        refused(P_PLUGINKIT,"directory unavailable");return;
    }
    pluginkit_container=CFURLCreateFromFileSystemRepresentation(NULL,
        (const UInt8 *)path,strlen(path),true);
    if(!pluginkit_container)return;
    method_setImplementation(method,(IMP)plugin_state_container);
    installed(P_PLUGINKIT);
    fprintf(stderr,"Pong UI27: native annotations use %s uid=%u\n",path,uid);
}

/* 22H374 InstalledContentLibrary's daemonUserDataLibraryDirectory queries
 * class-10 com.apple.installd with a persona, and fatally terminates when
 * the query fails. Use the actual _installd home from this build's passwd
 * on our single-user Data. Its original currentUserDataDirectory and
 * currentUserCachesDirectory append MobileInstallation and Caches to this
 * NSURL. Keep all installation, signature and app-container operations.
 * Resolve the Objective-C method at runtime; never write private ivars or
 * reuse the iOS16 framework's addresses.
 */
static void installd_directory(void)
{
    if(!installd_process || installd_directory_installed || geteuid()!=33)return;
    Class cls=objc_lookUpClass("MIDaemonConfiguration");
    Method method=hookable(P_INSTALLD,cls,"daemonUserDataLibraryDirectory",false,"@",0,"");
    if(!method)return;
    const char *dirs[]={"/private/var/installd","/private/var/installd/Library",
        "/private/var/installd/Library/MobileInstallation",
        "/private/var/installd/Library/Caches"};
    for(unsigned i=0;i<sizeof(dirs)/sizeof(dirs[0]);i++) {
        if(!own_directory(dirs[i])) {
            fprintf(stderr,"Pong UI27: daemon directory unavailable %s errno=%d\n",dirs[i],errno);
            refused(P_INSTALLD,"directory unavailable");return;
        }
    }
    installd_library=CFURLCreateFromFileSystemRepresentation(NULL,
        (const UInt8 *)dirs[1],strlen(dirs[1]),true);
    if(!installd_library)return;
    method_setImplementation(method,(IMP)installation_library);
    installd_directory_installed=true;
    installed(P_INSTALLD);
}

static CFURLRef ls_base,ls_system,ls_user,ls_shared;
static id ls_directory(id self,SEL selector)
{
    (void)self;
    if(selector==sel_registerName("systemContainerBaseURL"))return (id)ls_base;
    if(selector==sel_registerName("systemContainerURL"))return (id)ls_system;
    if(selector==sel_registerName("systemGroupContainerURL"))return (id)ls_shared;
    return (id)ls_user;
}

/* 22H374 databaseContainerURL selects userContainerURL for an ordinary lsd.
 * LS_DATABASE_DIR covers only __LSDefaultsBaseSystemContainerURL, so it
 * cannot avoid userContainerURL's class-10 persona query -> abort path.
 * Apply the port's single-user storage policy to this server's own state,
 * preserving the original database/schema, app containers and XPC methods.
 * These are real directories, not successful replies from a fake MCM daemon.
 */
static void launchservices_directories(void)
{
    if(!launchservices_process || launchservices_installed || geteuid()!=501)return;
    Class cls=objc_lookUpClass("_LSDefaults");
    const char *names[]={"systemContainerBaseURL","systemContainerURL",
        "userContainerURL","systemGroupContainerURL"};
    Method methods[4];
    for(unsigned i=0;i<4;i++) {
        methods[i]=hookable(P_LS,cls,names[i],false,"@",0,"");
        if(!methods[i])return;
    }
    const char *dirs[]={
        "/private/var/mobile/Library/Pong",
        "/private/var/mobile/Library/Pong/LaunchServices",
        "/private/var/mobile/Library/Pong/LaunchServices/Library",
        "/private/var/mobile/Library/Pong/LaunchServices/Library/Caches",
        "/private/var/mobile/Library/Pong/LaunchServices/User",
        "/private/var/mobile/Library/Pong/LaunchServices/User/Library",
        "/private/var/mobile/Library/Pong/LaunchServices/User/Library/Caches",
        "/private/var/mobile/Library/Pong/LaunchServices/Shared",
        "/private/var/mobile/Library/Pong/LaunchServices/Shared/Library",
        "/private/var/mobile/Library/Pong/LaunchServices/Shared/Library/Caches"
    };
    for(unsigned i=0;i<sizeof(dirs)/sizeof(dirs[0]);i++) {
        if(!own_directory(dirs[i])) {
            fprintf(stderr,"Pong UI27: writable directory unavailable %s errno=%d\n",dirs[i],errno);
            refused(P_LS,"directory unavailable");return;
        }
    }
    const char *paths[]={dirs[1],dirs[3],dirs[6],dirs[9]};
    CFURLRef urls[4]={0};
    for(unsigned i=0;i<4;i++) {
        urls[i]=CFURLCreateFromFileSystemRepresentation(NULL,(const UInt8 *)paths[i],strlen(paths[i]),true);
        if(!urls[i]) {
            for(unsigned j=0;j<i;j++)CFRelease(urls[j]);
            return;
        }
    }
    ls_base=urls[0];ls_system=urls[1];ls_user=urls[2];ls_shared=urls[3];
    for(unsigned i=0;i<4;i++)method_setImplementation(methods[i],(IMP)ls_directory);
    launchservices_installed=true;
    installed(P_LS);
}

/* Keep the real fatal signal. Retain bounded frames because ReportCrash's
 * osanalytics backend is absent in this port; never resume after SIGABRT. */
static void lsd_abort(int number,siginfo_t *info,void *saved)
{
    (void)info;
    ucontext_t *context=saved;
    char line[160];uint64_t fp=0;
    if(context && context->uc_mcontext) {
        int n=snprintf(line,sizeof(line),"Pong UI27: fatal signal=%d pc=%llx lr=%llx\n",
            number,(unsigned long long)arm_thread_state64_get_pc(context->uc_mcontext->__ss),
            (unsigned long long)arm_thread_state64_get_lr(context->uc_mcontext->__ss));
        if(n>0)(void)write(2,line,(size_t)n<sizeof(line)?(size_t)n:sizeof(line)-1);
        fp=arm_thread_state64_get_fp(context->uc_mcontext->__ss);
    }
    for(unsigned i=0;i<12 && fp>=0x100000000ULL && !(fp&15);i++) {
        uint64_t frame[2];vm_size_t size=0;
        if(vm_read_overwrite(mach_task_self(),(vm_address_t)fp,sizeof(frame),
            (vm_address_t)frame,&size)!=KERN_SUCCESS || size!=sizeof(frame))break;
        int n=snprintf(line,sizeof(line),"Pong UI27: fatal frame[%u]=%llx\n",i,(unsigned long long)frame[1]);
        if(n>0)(void)write(2,line,(size_t)n<sizeof(line)?(size_t)n:sizeof(line)-1);
        if(frame[0]<=fp || frame[0]-fp>0x100000)break;
        fp=frame[0];
    }
    signal(number,SIG_DFL);raise(number);
}

/* ---- PosterBoard ---- */
/* Preserve the actual PosterBoard fatal signal and a small persistent stack.
 * The restored catalog and eligibility policy are the functional changes;
 * this retains a usable cause if the native 22H374 renderer still rejects it.
 */
static int poster_log=-1;
static bool poster_directory_installed;
static CFURLRef poster_data_root,poster_legacy_root;
static IMP poster_base_original,poster_store_original;
static IMP poster_database_original;
static IMP poster_resource_original,poster_resource_tree_original,poster_resource_update_original;

/* The Pong Data volume is ordinary unencrypted APFS. Its real inode class
 * is 0 and it does not advertise MNT_CPROTECT. It cannot persist a class-D
 * encryption policy. Adapt PosterBoard's expected attributes to that volume
 * capability instead of claiming a successful protection class transition.
 * Reachability, POSIX access, directory checks and SQLite validation still
 * run in the original 22H374 methods. Encrypted volumes are untouched. */
static bool poster_unprotected_data(id url)
{
    UInt8 path[1024];
    if(!url || !CFURLGetFileSystemRepresentation((CFURLRef)url,true,path,sizeof(path)))return false;
    const char *p=(const char *)path;
    const char *roots[]={"/private/var/mobile/Library/Application Support/PRBPosterExtensionDataStore",
        "/var/mobile/Library/Application Support/PRBPosterExtensionDataStore",
        "/private/var/mobile/Library/Pong/PosterBoard", "/var/mobile/Library/Pong/PosterBoard"};
    bool scoped=false;
    for(unsigned i=0;i<sizeof(roots)/sizeof(roots[0]);i++) {
        size_t n=strlen(roots[i]);
        if(!strncmp(p,roots[i],n) && (!p[n] || p[n]=='/'))scoped=true;
    }
    struct stat st;struct statfs fs;
    if(!scoped || lstat(p,&st) || S_ISLNK(st.st_mode) || st.st_uid!=geteuid() ||
       statfs(p,&fs) || strcmp(fs.f_fstypename,"apfs") ||
       (strcmp(fs.f_mntonname,"/private/var") && strcmp(fs.f_mntonname,"/var")))return false;
    // Darwin24 bsd/sys/mount.h: MNT_CPROTECT = 0x00000080.
    return !(fs.f_flags&0x00000080u);
}
static CFMutableDictionaryRef poster_volume_resources(id url,id resources)
{
    const CFStringRef *key=dlsym(RTLD_DEFAULT,"NSURLFileProtectionKey");
    if(!resources || CFGetTypeID((CFTypeRef)resources)!=CFDictionaryGetTypeID() ||
       !key || !*key || !CFDictionaryContainsKey((CFDictionaryRef)resources,*key) ||
       !poster_unprotected_data(url))return NULL;
    CFMutableDictionaryRef actual=CFDictionaryCreateMutableCopy(NULL,0,(CFDictionaryRef)resources);
    if(actual)CFDictionaryRemoveValue(actual,*key);
    static unsigned reported;
    if(actual && __atomic_fetch_add(&reported,1,__ATOMIC_RELAXED)<3)
        fprintf(stderr,"Pong UI27: native resource validation uses unencrypted Data capabilities\n");
    return actual;
}
static BOOL poster_resource_values(id self,SEL selector,id values,id *error)
{
    CFMutableDictionaryRef actual=poster_volume_resources(self,values);
    BOOL result=((BOOL(*)(id,SEL,id,id *))poster_resource_original)(self,selector,actual?(id)actual:values,error);
    if(actual)CFRelease(actual);
    return result;
}
static BOOL poster_resource_tree(id self,SEL selector,id values,id *nonconforming,id *error)
{
    CFMutableDictionaryRef actual=poster_volume_resources(self,values);
    BOOL result=((BOOL(*)(id,SEL,id,id *,id *))poster_resource_tree_original)(self,selector,actual?(id)actual:values,nonconforming,error);
    if(actual)CFRelease(actual);
    return result;
}
static BOOL poster_resource_update(id self,SEL selector,id values,id *error)
{
    CFMutableDictionaryRef actual=poster_volume_resources(self,values);
    BOOL result=((BOOL(*)(id,SEL,id,id *))poster_resource_update_original)(self,selector,actual?(id)actual:values,error);
    if(actual)CFRelease(actual);
    return result;
}
static void poster_volume_policy(void)
{
    if(poster_resource_original)return;
    Class cls=objc_lookUpClass("NSURL");
    Method single=cls?class_getInstanceMethod(cls,sel_registerName("pbf_URLIsReachableAndConformToResourceValues:error:")):NULL;
    Method tree=cls?class_getInstanceMethod(cls,sel_registerName("pbf_recursivelyValidateContentsAreReachableAndConformToResourceValues:URLsNotConformingToAttributes:error:")):NULL;
    Method update=cls?class_getInstanceMethod(cls,sel_registerName("pbf_recursivelyUpdateResourceValues:error:")):NULL;
    if(!method_abi(single,"Bc",2,"@^") || !method_abi(tree,"Bc",3,"@^^") || !method_abi(update,"Bc",2,"@^")) {
        if(single || tree || update)refused(P_POSTER_VOLUME,"method missing or type changed");
        return;
    }
    poster_resource_original=method_setImplementation(single,(IMP)poster_resource_values);
    poster_resource_tree_original=method_setImplementation(tree,(IMP)poster_resource_tree);
    poster_resource_update_original=method_setImplementation(update,(IMP)poster_resource_update);
    installed(P_POSTER_VOLUME);
}

/* The restore can leave a current-version directory without its database.
 * 22H374's option 1 validates/opens an existing database and does not create
 * it. Its native option 8 path opens SQLite read/write/create and runs the
 * matching schema setup. Use that path only for an absent Poster database
 * below a real mobile-owned Data directory; preserve every existing store.
 */
static id poster_database(id self,SEL selector,id url,unsigned long long options,id *error)
{
    UInt8 path[1024];
    if(options==1 && url && CFURLGetFileSystemRepresentation((CFURLRef)url,true,path,sizeof(path))) {
        const char *p=(const char *)path;
        const char *native="/private/var/mobile/Library/Application Support/PRBPosterExtensionDataStore/";
        const char *port="/private/var/mobile/Library/Pong/PosterBoard/";
        const char *native_alias="/var/mobile/Library/Application Support/PRBPosterExtensionDataStore/";
        const char *port_alias="/var/mobile/Library/Pong/PosterBoard/";
        bool own_path=!strncmp(p,native,strlen(native)) || !strncmp(p,port,strlen(port)) ||
            !strncmp(p,native_alias,strlen(native_alias)) || !strncmp(p,port_alias,strlen(port_alias));
        struct stat st;
        if(own_path && lstat(p,&st)!=0 && errno==ENOENT) {
            char parent[sizeof(path)];strlcpy(parent,p,sizeof(parent));
            char *slash=strrchr(parent,'/');if(slash)*slash=0;
            if(slash && lstat(parent,&st)==0 && S_ISDIR(st.st_mode) && st.st_uid==geteuid()) {
                options|=8;
                fprintf(stderr,"Pong UI27: initialize absent database with native schema %s\n",p);
            }
        }
    }
    id result=((id(*)(id,SEL,id,unsigned long long,id *))poster_database_original)(self,selector,url,options,error);
    if(!result) {
        id text=error && *error?((id(*)(id,SEL))objc_msgSend)(*error,sel_registerName("description")):nil;
        char detail[768]={0};if(text)CFStringGetCString((CFStringRef)text,detail,sizeof(detail),kCFStringEncodingUTF8);
        fprintf(stderr,"Pong UI27: native database initialization failed: %s errno=%d\n",detail,errno);
    }
    return result;
}

/* The 22H374 scene constructor requires the real PBF data store. Its
 * _baseDataStoreURL: can resolve an unavailable shared/container home on
 * this single-user port. Use a UID-owned directory on the mounted Data,
 * keeping PBF's database, migration, role configuration and renderer intact. */
static void poster_directory_protection(id url)
{
    if(poster_unprotected_data(url))return;
    UInt8 path[1024];
    if(!url || !CFURLGetFileSystemRepresentation((CFURLRef)url,true,path,sizeof(path)))return;
    const char *p=(const char *)path;
    const char *roots[]={"/private/var/mobile/Library/Application Support/PRBPosterExtensionDataStore",
        "/var/mobile/Library/Application Support/PRBPosterExtensionDataStore",
        "/private/var/mobile/Library/Pong/PosterBoard/", "/var/mobile/Library/Pong/PosterBoard/"};
    bool owned=false;for(unsigned i=0;i<sizeof(roots)/sizeof(roots[0]);i++) {
        size_t n=strlen(roots[i]);
        if(!strncmp(p,roots[i],n) && (roots[i][n-1]=='/' || !p[n] || p[n]=='/'))owned=true;
    }
    if(!owned)return;
    const CFStringRef *key=dlsym(RTLD_DEFAULT,"NSURLFileProtectionKey");
    const CFStringRef *value=dlsym(RTLD_DEFAULT,"NSURLFileProtectionNone");
    if(!key || !value || !*key || !*value)return;
    // PFPosterPathURLResourceValues requires IsReadable=YES and protection
    // None. A writable directory with inherited class C still fails this
    // native check. Set the actual filesystem attribute; do not bypass it.
    // 22H374's minimum version is 59 but its current version is 61.
    // Resolve both from the loaded framework. Never create or rename a
    // version directory here: the real migrator owns that transition.
    Class store=objc_lookUpClass("PBFPosterExtensionDataStore");
    SEL minimum=sel_registerName("minimumDataStoreVersion"),current=sel_registerName("dataStoreVersion");
    if(!method_abi(store?class_getClassMethod(store,minimum):NULL,"Qq",0,"") ||
       !method_abi(class_getClassMethod(store,current),"Qq",0,""))return;
    unsigned long long first=((unsigned long long(*)(id,SEL))objc_msgSend)((id)store,minimum);
    unsigned long long last=((unsigned long long(*)(id,SEL))objc_msgSend)((id)store,current);
    if(first>last || last-first>16)return;
    const char *suffixes[]={"","/Extensions","/GalleryCache"};
    unsigned count=1+(unsigned)(last-first+1)*3;
    for(unsigned i=0;i<count;i++) {
        char target[1200];
        if(!i)strlcpy(target,p,sizeof(target));
        else snprintf(target,sizeof(target),"%s/%llu%s",p,first+(i-1)/3,suffixes[(i-1)%3]);
        struct stat st;if(lstat(target,&st) || !S_ISDIR(st.st_mode) || st.st_uid!=geteuid())continue;
        CFURLRef directory=CFURLCreateFromFileSystemRepresentation(NULL,(const UInt8 *)target,strlen(target),true);
        if(!directory)continue;
        SEL get=sel_registerName("getResourceValue:forKey:error:"),set=sel_registerName("setResourceValue:forKey:error:");
        Class cls=object_getClass((id)directory);
        Method gm=class_getInstanceMethod(cls,get),sm=class_getInstanceMethod(cls,set);
        if(method_abi(gm,"Bc",3,"^@^") && method_abi(sm,"Bc",3,"@@^")) {
            id current=nil,error=nil;
            BOOL readable=((BOOL(*)(id,SEL,id *,id,id *))objc_msgSend)((id)directory,get,&current,(id)*key,&error);
            if(!readable || !current || !CFEqual((CFTypeRef)current,*value)) {
                error=nil;
                BOOL applied=((BOOL(*)(id,SEL,id,id,id *))objc_msgSend)((id)directory,set,(id)*value,(id)*key,&error);
                char detail[512]={0};id text=error?((id(*)(id,SEL))objc_msgSend)(error,sel_registerName("description")):nil;
                if(text)CFStringGetCString((CFStringRef)text,detail,sizeof(detail),kCFStringEncodingUTF8);
                static unsigned reported;
                if(!applied || __atomic_fetch_add(&reported,1,__ATOMIC_RELAXED)<8)
                    fprintf(stderr,"Pong UI27: native directory protection %s %s %s\n",applied?"set":"failed",target,detail);
            }
        }
        CFRelease(directory);
    }
}
static void poster_base_directory_protection(id base)
{
    // PBF's base is Application Support (or the distinct shared/legacy
    // fallback), not PRBPosterExtensionDataStore itself. Derive the same
    // store root as its native NSURL category before touching attributes.
    UInt8 path[1024];
    if(!base || !CFURLGetFileSystemRepresentation((CFURLRef)base,true,path,sizeof(path)))return;
    const char *p=(const char *)path;
    const char *allowed[]={"/private/var/mobile/Library/Application Support",
        "/var/mobile/Library/Application Support",
        "/private/var/mobile/Library/Pong/PosterBoard/Shared",
        "/private/var/mobile/Library/Pong/PosterBoard/Legacy",
        "/var/mobile/Library/Pong/PosterBoard/Shared",
        "/var/mobile/Library/Pong/PosterBoard/Legacy"};
    bool owned=false;
    for(unsigned i=0;i<sizeof(allowed)/sizeof(allowed[0]);i++)
        if(!strcmp(p,allowed[i]))owned=true;
    if(!owned)return;
    struct stat st;
    if(lstat(p,&st) || !S_ISDIR(st.st_mode) || st.st_uid!=geteuid() || access(p,W_OK|X_OK))return;
    CFURLRef root=CFURLCreateCopyAppendingPathComponent(NULL,(CFURLRef)base,
        CFSTR("PRBPosterExtensionDataStore"),true);
    if(root){poster_directory_protection((id)root);CFRelease(root);}
}
static id poster_base_url(id self,SEL selector,BOOL use_shared)
{
    id original=((id(*)(id,SEL,BOOL))poster_base_original)(self,selector,use_shared);
    UInt8 path[1024];
    if(original && CFURLGetFileSystemRepresentation((CFURLRef)original,true,path,sizeof(path)) &&
       access((const char *)path,W_OK|X_OK)==0) {
        poster_base_directory_protection(original);return original;
    }
    id selected=(id)(use_shared?poster_data_root:poster_legacy_root);
    poster_base_directory_protection(selected);return selected;
}
static id poster_store(id self,SEL selector)
{
    (void)selector;id error=nil;
    /* The stock dataStore accessor is a tail call to this exact method with
     * a null error pointer. Preserve the operation and retain its real error. */
    id store=((id(*)(id,SEL,id *))objc_msgSend)(self,sel_registerName("_dataStoreWithError:"),&error);
    if(!store) {
        id description=error?((id(*)(id,SEL))objc_msgSend)(error,sel_registerName("description")):nil;
        char detail[768]={0};
        if(description)CFStringGetCString((CFStringRef)description,detail,sizeof(detail),kCFStringEncodingUTF8);
        fprintf(stderr,"Pong UI27: native DataStore unavailable: %s\n",detail);
        if(poster_log>=0){(void)write(poster_log,detail,strlen(detail));(void)write(poster_log,"\n",1);}
    }
    return store;
}

static void poster_image(const struct mach_header *header,intptr_t slide)
{
    (void)header;(void)slide;
    // MCM may arrive after PosterFoundation. Keep applying its real
    // single-user policy on later image loads, even once PBF is adapted.
    container_persona_policy();
    poster_volume_policy();
    if(poster_directory_installed)return;
    if(geteuid()!=501)return;
    Class cls=objc_lookUpClass("PBFPosterExtensionDataStoreXPCServiceGlue");
    Method base=hookable(P_POSTER_STORE,cls,"_baseDataStoreURL:",false,"@",1,"B");
    Method store=hookable(P_POSTER_STORE,cls,"dataStore",false,"@",0,"");
    if(!base || !store || !hookable(P_POSTER_STORE,cls,"_dataStoreWithError:",false,"@",1,"^"))return;
    const char *parent="/private/var/mobile/Library/Pong";
    const char *path="/private/var/mobile/Library/Pong/PosterBoard";
    const char *shared="/private/var/mobile/Library/Pong/PosterBoard/Shared";
    const char *legacy="/private/var/mobile/Library/Pong/PosterBoard/Legacy";
    if(!own_directory(parent) || !own_directory(path) ||
       !own_directory(shared) || !own_directory(legacy)){refused(P_POSTER_STORE,"directory unavailable");return;}
    // Native migration compares the old per-user and new shared locations;
    // do not alias those two distinct roots to the same directory.
    poster_data_root=CFURLCreateFromFileSystemRepresentation(NULL,(const UInt8 *)shared,strlen(shared),true);
    poster_legacy_root=CFURLCreateFromFileSystemRepresentation(NULL,(const UInt8 *)legacy,strlen(legacy),true);
    if(!poster_data_root || !poster_legacy_root)return;
    poster_base_original=method_setImplementation(base,(IMP)poster_base_url);
    poster_store_original=method_setImplementation(store,(IMP)poster_store);
    Class database=objc_lookUpClass("PBFPosterExtensionDataStoreSQLiteDatabase");
    Method initializer=database?class_getInstanceMethod(database,sel_registerName("initWithURL:options:error:")):NULL;
    if(hookable(P_POSTER_DB,database,"initWithURL:options:error:",false,"@",3,"@Q^")) {
        poster_database_original=method_setImplementation(initializer,(IMP)poster_database);
        installed(P_POSTER_DB);
    }
    poster_directory_installed=true;
    container_persona_policy();
    installed(P_POSTER_STORE);
}

static void poster_fatal(int number,siginfo_t *info,void *saved)
{
    (void)info;ucontext_t *context=saved;
    char line[176];uint64_t fp=0;
    if(context && context->uc_mcontext) {
        int n=snprintf(line,sizeof(line),"Pong UI27: fatal=%d pc=%llx lr=%llx\n",number,
            (unsigned long long)arm_thread_state64_get_pc(context->uc_mcontext->__ss),
            (unsigned long long)arm_thread_state64_get_lr(context->uc_mcontext->__ss));
        if(n>0 && n<(int)sizeof(line)){(void)write(2,line,(size_t)n);if(poster_log>=0)(void)write(poster_log,line,(size_t)n);}
        fp=arm_thread_state64_get_fp(context->uc_mcontext->__ss);
    }
    for(unsigned i=0;i<12 && fp>=0x100000000ULL && !(fp&15);i++) {
        uint64_t frame[2];vm_size_t bytes=0;
        if(vm_read_overwrite(mach_task_self(),(vm_address_t)fp,sizeof(frame),(vm_address_t)frame,&bytes)!=KERN_SUCCESS || bytes!=sizeof(frame))break;
        int n=snprintf(line,sizeof(line),"Pong UI27: frame[%u]=%llx\n",i,(unsigned long long)frame[1]);
        if(n>0 && n<(int)sizeof(line)){(void)write(2,line,(size_t)n);if(poster_log>=0)(void)write(poster_log,line,(size_t)n);}
        if(frame[0]<=fp || frame[0]-fp>0x100000)break;
        fp=frame[0];
    }
    if(poster_log>=0)(void)fsync(poster_log);
    signal(number,SIG_DFL);raise(number);
}
static void poster_fatal_capture(void)
{
    poster_log=open("/private/var/mobile/Library/Logs/Pong-Poster27.log",O_WRONLY|O_CREAT|O_APPEND,0644);
    Dl_info image={0};
    if(dladdr((const void *)objc_msgSend,&image)) {
        char line[192];int n=snprintf(line,sizeof(line),"Pong UI27: pid=%d libobjc base=%p\n",getpid(),image.dli_fbase);
        if(n>0 && n<(int)sizeof(line) && poster_log>=0)(void)write(poster_log,line,(size_t)n);
    }
    struct sigaction action={0};action.sa_sigaction=poster_fatal;
    action.sa_flags=SA_SIGINFO|SA_RESETHAND;sigemptyset(&action.sa_mask);
    (void)sigaction(SIGTRAP,&action,NULL);(void)sigaction(SIGABRT,&action,NULL);
}

/* ---- contextstored, SBRendererService, PowerUIAgent ---- */
/* This board has no CoreMotion activity provider yet. The iPhone identity
 * must not make contextstored synchronously query a nonexistent motion
 * service during CDMonitorManager construction. On 22H374 that blocks its
 * complete context endpoint, then PowerUIAgent and the Battery pane. Use
 * CoreMotion's own unavailable branch, scoped to contextstored; preserve
 * all battery, power, location and other contextual monitors. */
static bool context_motion_installed;
static BOOL context_activity_unavailable(id self,SEL selector)
{ (void)self;(void)selector;return NO; }
static void context_motion_image(const struct mach_header *header,intptr_t slide)
{
    (void)header;(void)slide;
    if(context_motion_installed)return;
    Class cls=objc_lookUpClass("CMMotionActivityManager");
    Method method=hookable(P_MOTION,cls,"isActivityAvailable",true,"Bc",0,"");
    if(!method)return;
    method_setImplementation(method,(IMP)context_activity_unavailable);
    context_motion_installed=true;
    installed(P_MOTION);
}

/* The 22H374 SBRendererService aborts in NUDevice_iOS when CoreImage
 * cannot construct its Metal context. Keep a real CPU CoreImage context
 * as a failure-only path for this image service, never a fake renderer or
 * a global switch away from the board's working Metal compositor. */
static IMP poster_ci_original;
static id poster_ci_context(id self,SEL selector,id device,id options)
{
    id context=((id(*)(id,SEL,id,id))poster_ci_original)(self,selector,device,options);
    if(context)return context;
    const CFStringRef *software=dlsym(RTLD_DEFAULT,"kCIContextUseSoftwareRenderer");
    if(!software || !*software)return nil;
    CFMutableDictionaryRef fallback=options?CFDictionaryCreateMutableCopy(NULL,0,(CFDictionaryRef)options):
        CFDictionaryCreateMutable(NULL,0,&kCFTypeDictionaryKeyCallBacks,&kCFTypeDictionaryValueCallBacks);
    if(!fallback)return nil;
    CFDictionarySetValue(fallback,*software,kCFBooleanTrue);
    context=((id(*)(id,SEL,id))objc_msgSend)(self,sel_registerName("contextWithOptions:"),(id)fallback);
    CFRelease(fallback);
    return context;
}
static void poster_ci_image(const struct mach_header *header,intptr_t slide)
{
    (void)header;(void)slide;if(poster_ci_original)return;
    Class cls=objc_lookUpClass("CIContext");
    Method method=hookable(P_CI,cls,"contextWithMTLDevice:options:",true,"@",2,"@@");
    if(!method || !hookable(P_CI,cls,"contextWithOptions:",true,"@",1,"@"))return;
    poster_ci_original=method_setImplementation(method,(IMP)poster_ci_context);
    installed(P_CI);
}

/* PowerUI's 22H374 startup asks CoreDuet synchronously for external power.
 * The board publishes that measurement on its real IOPMPowerSource. Read
 * it directly rather than making battery discovery depend on optional
 * contextual monitors. Absence of a valid measurement retains native code. */
static IMP powerui_external_original;
static CFTypeRef (*powerui_property)(uint32_t,CFStringRef,CFAllocatorRef,uint32_t);
static BOOL powerui_external(id self,SEL selector)
{
    uint32_t source=matching_service(0,service_matching("IOPMPowerSource"));
    if(source) {
        CFTypeRef value=powerui_property(source,CFSTR("ExternalConnected"),NULL,0);
        release_service(source);
        if(value) {
            bool valid=CFGetTypeID(value)==CFBooleanGetTypeID();
            BOOL connected=valid?CFBooleanGetValue(value):NO;
            CFRelease(value);if(valid)return connected;
        }
    }
    return ((BOOL(*)(id,SEL))powerui_external_original)(self,selector);
}
static void powerui_image(const struct mach_header *header,intptr_t slide)
{
    (void)header;(void)slide;if(powerui_external_original)return;
    Class cls=objc_lookUpClass("PowerUISmartChargeManager");
    Method method=hookable(P_POWERUI,cls,"isExternalConnected",false,"Bc",0,"");
    if(!method)return;
    // Image callbacks also run while dyld installs dependencies. Resolve
    // existing exports only; never recursively dlopen from this callback.
    void *kit=RTLD_DEFAULT;
    service_matching=(__typeof__(service_matching))dlsym(kit,"IOServiceMatching");
    matching_service=(__typeof__(matching_service))dlsym(kit,"IOServiceGetMatchingService");
    release_service=(__typeof__(release_service))dlsym(kit,"IOObjectRelease");
    powerui_property=(__typeof__(powerui_property))dlsym(kit,"IORegistryEntryCreateCFProperty");
    if(!service_matching||!matching_service||!release_service||!powerui_property)return;
    powerui_external_original=method_setImplementation(method,(IMP)powerui_external);
    installed(P_POWERUI);
}

/* ---- backboardd ---- */
static CFURLRef container_root,container_library;
static id process_root(id self,SEL selector)
{ (void)self;(void)selector;return (id)container_root; }
static id process_library(id self,SEL selector)
{ (void)self;(void)selector;return (id)container_library; }

/* The 22H374 backboardd trace enters this provider with a nil system
 * container Library string. Supply the port's actual, process-owned Data
 * directories. Its original cachesPath appends Caches to libraryPath.
 * This is confined to backboardd, with no global NSURL/exception overrides
 * and no changes to launchd's native system-proxy personas.
 */
static void backboard_container(void)
{
    Class cls=objc_lookUpClass("BSSystemContainerForCurrentProcessPathProvider");
    SEL root_sel=sel_registerName("defaultPath"),lib_sel=sel_registerName("libraryPath");
    want(P_CONTAINER);
    Method root=hookable(P_CONTAINER,cls,"defaultPath",false,"@",0,"");
    Method lib=hookable(P_CONTAINER,cls,"libraryPath",false,"@",0,"");
    if(!root || !lib)return;
    const char *base="/private/var/mobile/Library/Pong";
    const char *path="/private/var/mobile/Library/Pong/backboardd";
    const char *library="/private/var/mobile/Library/Pong/backboardd/Library";
    if(!own_directory(base) || !own_directory(path) || !own_directory(library) ||
       !own_directory("/private/var/mobile/Library/Pong/backboardd/Library/Caches")) {
        fprintf(stderr,"Pong UI27: backboardd Data directories unavailable errno=%d\n",errno);refused(P_CONTAINER,"directory unavailable");return;
    }
    container_root=CFURLCreateFromFileSystemRepresentation(NULL,(const UInt8 *)path,strlen(path),true);
    container_library=CFURLCreateFromFileSystemRepresentation(NULL,(const UInt8 *)library,strlen(library),true);
    if(!container_root || !container_library)return;
    class_replaceMethod(cls,root_sel,(IMP)process_root,method_getTypeEncoding(root));
    class_replaceMethod(cls,lib_sel,(IMP)process_library,method_getTypeEncoding(lib));
    installed(P_CONTAINER);
}

__attribute__((constructor)) static void pong_ui27_start(int argc,char **argv,char **envp)
{
    (void)argc;
    const char *name=getprogname();
    if(!name)return;
    (void)dup2(2,1);setvbuf(stdout,NULL,_IONBF,0);setvbuf(stderr,NULL,_IONBF,0);
    const bool snapshot=boot_option("pong_boot_snapshot=1");
    char build[32]={0};size_t length=sizeof(build)-1;
    (void)sysctlbyname("kern.osversion",build,&length,NULL,0);
    fprintf(stderr,"Pong iPadOS27 adapter: %s (made for 24C101, running %s)\n",name,build);
    /* usermanagerd's main calls os_log_set_client_type, which traps once the process has made a thread or
     * logged: no dispatch here, and a clean start after the classes that wrote the registry may have done either.
     * Only one restart: the registry exists then. */
    if(!strcmp(name,"usermanagerd")) {
        char self[PATH_MAX];uint32_t size=sizeof(self);
        if(initialize_persona_manifest() && _NSGetExecutablePath(self,&size)==0) {
            execve(self,argv,envp);
            fprintf(stderr,"Pong UI27: usermanagerd restart failed errno=%d\n",errno);
        }
        return;
    }
    dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW,20*NSEC_PER_SEC),dispatch_get_global_queue(QOS_CLASS_UTILITY,0),NULL,report_skipped);
    if(!strcmp(name,"wifid")) {
        if(snapshot)pong_boot_snapshot_start(name);
        return;
    }
    if(!strcmp(name,"PowerUIAgent")){want(P_POWERUI);_dyld_register_func_for_add_image(powerui_image);return;}
    if(!strcmp(name,"SBRendererService")){want(P_CI);_dyld_register_func_for_add_image(poster_ci_image);return;}
    if(!strcmp(name,"contextstored")){want(P_MOTION);_dyld_register_func_for_add_image(context_motion_image);return;}
    // Keep SpringBoard/compositor adapters out of the poster renderer.
    // Only its native storage path and single-user identity are adapted.
    if(!strcmp(name,"PosterBoard")) {
        want(P_CI);want(P_PERSONA);want(P_POSTER_VOLUME);want(P_POSTER_STORE);want(P_POSTER_DB);
        _dyld_register_func_for_add_image(poster_ci_image);
        poster_fatal_capture();_dyld_register_func_for_add_image(poster_image);
        if(boot_option("pong_poster_snapshot=1"))pong_boot_snapshot_start(name);
        return;
    }
    if(!strcmp(name,"runningboardd")) {
        want(P_JETSAM);_dyld_register_func_for_add_image(poster_jetsam_image);
        if(snapshot)pong_boot_snapshot_start(name);
        return;
    }
    want(P_PERSONA);
    if((installd_process=!strcmp(name,"installd")))want(P_INSTALLD);
    if((pluginkit_process=!strcmp(name,"pkd")))want(P_PLUGINKIT);
    if((launchservices_process=!strcmp(name,"lsd"))) {
        want(P_LS);
        struct sigaction action={0};
        action.sa_sigaction=lsd_abort;action.sa_flags=SA_SIGINFO|SA_RESETHAND;
        sigemptyset(&action.sa_mask);
        (void)sigaction(SIGABRT,&action,NULL);
    }
    if((springboard_process=!strcmp(name,"SpringBoard"))) {
        want(P_BATTERY);want(P_WAKE);
        pong_audio_volume27_start();
        CFPreferencesSetAppValue(CFSTR("SBDisableAutoDim"),kCFBooleanTrue,kCFPreferencesCurrentApplication);
        dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW,10*NSEC_PER_SEC),dispatch_get_main_queue(),NULL,wake_home);
    }
    if(!strcmp(name,"backboardd")) {
        if((software_composition=boot_option("pong_ui_software=1")))want(P_RENDERER);
        scanout_format=true;want(P_FORMAT);
        backboard_container();
        pong_touch_start();
    }
    _dyld_register_func_for_add_image(compositor_image);
    if(snapshot)pong_boot_snapshot_start(name);
}
