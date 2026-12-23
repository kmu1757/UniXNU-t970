// SPDX-License-Identifier: MIT
// Included by NativeBridgeMetalFrontend.mm before NBObject (patch_metal27.py). iPadOS 27.3.1 frameworks send selectors that 18.7 never
// did, some without asking respondsToSelector: first. Such a call is answered with nil or zeroes and reported once a class and selector,
// instead of the NSInvalidArgumentException that ends the render server. respondsToSelector: still answers NO.
// After UniXNU-pong's drivers/AdrenoMetal/NativeBridgeMetalFrontend.mm (MIT License, Copyright (c) 2026 NativeMetal contributors).
#include <unordered_set>
static NSMethodSignature *missingSignature(id self,SEL selector) {
 static std::mutex lock;static std::unordered_set<std::string> seen;
 std::string key=std::string(class_getName(object_getClass(self)))+" "+sel_getName(selector);
 {std::lock_guard<std::mutex> hold(lock);if(!seen.insert(key).second)return [NSMethodSignature signatureWithObjCTypes:"@@:"];}
 if(gMissing)gMissing(class_getName(object_getClass(self)),sel_getName(selector));
 noteProblem([NSString stringWithFormat:@"missing %s (answered nil)",key.c_str()]);
 return [NSMethodSignature signatureWithObjCTypes:"@@:"];
}
// A selector of a declared protocol comes with that protocol's signature: nothing is set for void, and a struct gets its own size of zeroes.
static void answerMissing(NSInvocation *invocation) {
 const NSUInteger length=invocation.methodSignature.methodReturnLength;
 alignas(16) unsigned char zero[256]={};
 if(length && length<=sizeof zero)[invocation setReturnValue:zero];
}
// 27.3.1's sys_dcache_flush is one DSB (Apple's GPU is coherent with the CPU caches). This GPU is not, so the lines are cleaned by address;
// the kernel leaves these instructions open to user space. 64 bytes is the line of the A55 and the A77.
static void cleanDataCache(uintptr_t start,size_t bytes) {
 for(uintptr_t line=start&~uintptr_t(63);line<start+bytes;line+=64)__asm__ volatile("dc civac, %0"::"r"(line));
 __asm__ volatile("dsb ish");
}
// The TYPE 5 (external linkage) entries of a metallib's function list: _MTLLibrary's externFunctionNames, which 27's Core Image reads to
// find its precompiled kernels. A universal file (system metallibs are: AIR beside GPU code) is read at its first AIR64 member, the one the
// bridge's air_slice takes. A file that is not well formed gives the entries read so far.
static NSArray<NSString *> *externNames(const void *bytes,size_t length) {
 NSMutableArray<NSString *> *names=[NSMutableArray array];
 const uint8_t *file=(const uint8_t *)bytes;
 if(file && length>=8 && !memcmp(file,"\xca\xfe\xba\xbe",4)) {
  const auto word=[&](size_t at){uint32_t v;memcpy(&v,file+at,4);return (size_t)__builtin_bswap32(v);};
  size_t at=8;const size_t members=word(4);size_t i=0;
  while(i<members && at+20<=length && word(at)!=0x01000017){i++;at+=20;}
  if(i==members || at+20>length)return names;
  const size_t offset=word(at+8),size=word(at+12);
  if(offset>length || size>length-offset)return names;
  file+=offset;length=size;
 }
 if(!file || length<88 || memcmp(file,"MTLB",4))return names;
 uint64_t list;memcpy(&list,file+24,8);
 if(list>length-4)return names;
 uint32_t count;memcpy(&count,file+list,4);
 size_t at=list+4;
 for(uint32_t i=0;i<count;i++) {
  uint32_t size;if(at>length-4)return names;memcpy(&size,file+at,4);
  if(size<8 || size>length-at)return names;
  const size_t end=at+size;std::string name;int type=-1;
  for(size_t tag=at+4;tag+4<=end && memcmp(file+tag,"ENDT",4);) {
   if(tag+6>end)return names;
   uint16_t n;memcpy(&n,file+tag+4,2);const uint8_t *value=file+tag+6;
   if(n>end-(tag+6))return names;
   if(!memcmp(file+tag,"NAME",4))name.assign((const char *)value,strnlen((const char *)value,n));
   else if(!memcmp(file+tag,"TYPE",4) && n)type=value[0];
   tag+=6+n;
  }
  if(type==5 && !name.empty())if(NSString *text=@(name.c_str()))[names addObject:text];
  at=end;
 }
 return names;
}
