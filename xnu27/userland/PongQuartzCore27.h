/* SPDX-License-Identifier: MIT */
/* The render server's 8-bit display policy on iPadOS 27.3.1 (24C101): PongMetal's PongQuartzCore18.h with that cache's facts.
 * QuartzCore F490AD80-4416-30A1-B081-D7CD1386AC61: _ca_debug_options 0x1ede96e74 (one byte an option), debug_values 0x1ede96cc8 (floats).
 * IOMFBDisplay::framebuffer_pixel_format reads bytes 129, 130 and 159 and the float 83. Written after init_debug and also set in the
 * environment, for a read before or after this. Only the option storage is written, no code. Not run on 27. */
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
static void pongQuartzCore27DisplayPolicy()
{
    if(strcmp(getprogname(),"backboardd"))return;
    setenv("CA_ALLOW_EDR_MIRRORING","0",1);
    setenv("CA_FORCE_FP16_FRAMEBUFFER","0",1);
    setenv("CA_FORCE_CIF10_FRAMEBUFFER","0",1);
    setenv("CA_DISPLAY_EDR_HEADROOM","1",1);
    setenv("CA_FP16_MIN_HEADROOM","1e30",1);
    const uint8_t uuid[16]={0xf4,0x90,0xad,0x80,0x44,0x16,0x30,0xa1,0xb0,0x81,0xd7,0xcd,0x13,0x86,0xac,0x61};
    constexpr uint64_t options=UINT64_C(0x1ede96e74),values=UINT64_C(0x1ede96cc8);
    for(uint32_t i=0;i<_dyld_image_count();++i) {
        const char *path=_dyld_get_image_name(i);
        if(!path || !strstr(path,"/QuartzCore.framework/QuartzCore"))continue;
        const mach_header_64 *h=(const mach_header_64 *)_dyld_get_image_header(i);
        if(!h || h->magic!=MH_MAGIC_64 || h->sizeofcmds>1024*1024){report("SKIPPED QuartzCore options: header",-1);return;}
        const uint8_t *p=(const uint8_t *)(h+1),*end=p+h->sizeofcmds;
        bool matches=false,writable=false;
        const intptr_t slide=_dyld_get_image_vmaddr_slide(i);
        for(uint32_t n=0;n<h->ncmds && p+sizeof(load_command)<=end;++n) {
            const load_command *c=(const load_command *)p;
            if(c->cmdsize<sizeof(*c) || (size_t)(end-p)<c->cmdsize){report("SKIPPED QuartzCore options: load commands",-1);return;}
            if(c->cmd==LC_UUID && c->cmdsize>=sizeof(uuid_command))
                matches=!memcmp(((const uuid_command *)c)->uuid,uuid,sizeof(uuid));
            if(c->cmd==LC_SEGMENT_64 && c->cmdsize>=sizeof(segment_command_64)) {
                const segment_command_64 *s=(const segment_command_64 *)c;
                if(!strcmp(s->segname,"__DATA_DIRTY") && (s->initprot&VM_PROT_WRITE) &&
                   values>=s->vmaddr && options+160<=s->vmaddr+s->vmsize)writable=true;
            }
            p+=c->cmdsize;
        }
        if(!matches || !writable) {
            report(matches?"SKIPPED QuartzCore options: not in __DATA_DIRTY":"SKIPPED QuartzCore options: UUID is not 24C101's",-1);return;
        }
        const uintptr_t flag=options+slide,value=values+slide;
        *(volatile uint8_t *)(flag+129)=0;             // CA_FORCE_FP16_FRAMEBUFFER
        *(volatile uint8_t *)(flag+130)=0;             // CA_FORCE_CIF10_FRAMEBUFFER
        *(volatile uint8_t *)(flag+159)=0;             // CA_ALLOW_EDR_MIRRORING
        *(volatile float *)(value+21*4)=1.0f;          // CA_DISPLAY_EDR_HEADROOM
        *(volatile float *)(value+83*4)=1e30f;         // CA_FP16_MIN_HEADROOM
        report("24C101 8-bit compositor options installed",0);
        return;
    }
    report("SKIPPED QuartzCore options: image not loaded",-1);
}
