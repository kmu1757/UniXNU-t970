/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * iPadOS 27.3.1 (24C101) replacement for resolveEmbeddedSetter() of userland/PongAudioRoute.h; build27.py puts it in that file's place.
 * MediaExperience exports none of the three functions, so they are taken at their offsets in the 24C101 image: its UUID and the first
 * instructions must match, and each one left out is logged. The words were read from the original cache; the one instruction that the
 * copy without PAC instructions changes (braaz x6 -> br x6) is accepted in both forms. Not run on 27.
 */
#include <mach-o/loader.h>
#if __has_include(<ptrauth.h>)
#include <ptrauth.h>
#endif
#if __has_feature(ptrauth_calls)
#define PONG_FUNCTION(address) ptrauth_sign_unauthenticated((void *)(address),ptrauth_key_function_pointer,0)
#else
#define PONG_FUNCTION(address) ((void *)(address))
#endif

static int routeImageMatches(const struct mach_header_64 *header) {
    static const unsigned char uuid[16]={0x81,0x18,0x15,0x82,0x79,0x40,0x30,0x29,0xb4,0x3e,0xfe,0xf4,0xb9,0x1e,0x59,0x26};
    const struct load_command *command=(const void *)(header+1);
    const char *end=(const char *)command+header->sizeofcmds;
    if(header->magic!=MH_MAGIC_64)return 0;
    for(uint32_t i=0;i<header->ncmds;i++) {
        if((const char *)(command+1)>end || command->cmdsize<sizeof(*command) || command->cmdsize>(size_t)(end-(const char *)command))return 0;
        if(command->cmd==LC_UUID && command->cmdsize==sizeof(struct uuid_command))
            return !memcmp(((const struct uuid_command *)command)->uuid,uuid,sizeof(uuid));
        command=(const void *)((const char *)command+command->cmdsize);
    }
    return 0;
}
static void *routeFunction(const struct mach_header_64 *header,uintptr_t offset,const uint32_t *words,unsigned count,uint32_t either,
                           const char *name) {
    const uint32_t *code=(const uint32_t *)((uintptr_t)header+offset);
    for(unsigned i=0;i<count;i++)if(code[i]!=words[i] && (!either || code[i]!=either || words[i]!=0xd61f08dfu)) {
        PONG_ROUTE_LOG("Pong audio route: SKIPPED %s: instruction %u is %08x\n",name,i,code[i]);
        return NULL;
    }
    return PONG_FUNCTION(code);
}
static void resolveEmbeddedSetter(void) {
    static int attempted;
    if(attempted)return;
    attempted=1;
    static const char path[]="/System/Library/PrivateFrameworks/MediaExperience.framework/MediaExperience";
    if(!dlopen(path,RTLD_NOW|RTLD_LOCAL)){PONG_ROUTE_LOG("Pong audio route: SKIPPED all: MediaExperience not loaded\n");return;}
    char version[32]={0};size_t size=sizeof(version)-1;
    if(sysctlbyname("kern.osversion",version,&size,NULL,0) || strcmp(version,"24C101")) {
        PONG_ROUTE_LOG("Pong audio route: SKIPPED all: build %s is not 24C101\n",version);return;
    }
    const struct mach_header_64 *header=NULL;
    for(uint32_t i=0;i<_dyld_image_count() && !header;i++) {
        const char *name=_dyld_get_image_name(i);
        if(name && !strcmp(name,path))header=(const struct mach_header_64 *)_dyld_get_image_header(i);
    }
    if(!header || !routeImageMatches(header)) {
        PONG_ROUTE_LOG("Pong audio route: SKIPPED all: MediaExperience %s\n",header?"UUID differs":"image not found");return;
    }
    static const uint32_t setter[]={0xf01e47e8,0x91194108,0xf9401506,0xb4000046,0xd61f08df,0x52800000,0xd65f03c0};
    static const uint32_t routable[]={0xd503237f,0xa9be4ff4,0xa9017bfd,0x910043fd,0xaa0003f4,0xd01e3b28,0x91194108,0xf940b103};
    static const uint32_t route[]={0xd503237f,0xd10203ff,0xa9045ff8,0xa90557f6,0xa9064ff4,0xa9077bfd,0x9101c3fd,0xaa0303f6};
    embeddedSetData=(__typeof__(embeddedSetData))routeFunction(header,0x11dfc,setter,7,0xd61f00c0u,"CMSMVAUtility_AudioObjectSetPropertyData");
    makeConnectedPortRoutable=(__typeof__(makeConnectedPortRoutable))routeFunction(header,0x1aa300,routable,8,0,
        "CMSMVAUtility_MakeConnectedPortRoutable");
    configureNativeRoute=(__typeof__(configureNativeRoute))routeFunction(header,0x8bdc0,route,8,0,"vaemSetRouteConfigurationDictionaryOnVAD");
    PONG_ROUTE_LOG("Pong audio route: 24C101 MediaExperience setter=%d routable=%d route=%d\n",embeddedSetData!=NULL,
        makeConnectedPortRoutable!=NULL,configureNativeRoute!=NULL);
}
