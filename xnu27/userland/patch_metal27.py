#!/usr/bin/env python3
"""iPadOS 27.3.1 (24C101) changes to PongMetal, applied to the checked-out submodule after scripts/patch_pong_metal_t970.py.

  patch_metal27.py ROOT        edit ROOT/drivers/PongMetal and add this folder's three include files there
  patch_metal27.py ROOT --check   count the places only, write nothing

The pinned submodule itself is not changed. Every place must be there exactly as often as written below; otherwise nothing is written.
PONG_GUEST_22H374 stays the build switch and PongMetal22H374Enabled the kernel property: 27 is the 22H374 variant with these edits.
"""
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FRONTEND = 'NativeBridgeMetalFrontend.mm'
SIGNATURE = ('- (NSMethodSignature *)methodSignatureForSelector:(SEL)selector {\n'
             ' NSMethodSignature *signature=[super methodSignatureForSelector:selector];\n'
             ' return signature?signature:missingSignature(self,selector);\n}\n'
             '- (void)forwardInvocation:(NSInvocation *)invocation {answerMissing(invocation);}\n')
EDITS = (  # file, times, old, new
    ('PongMetalPlugin.mm', 1, '        "22H374"\n', '        "24C101"\n'),
    ('PongMetalPlugin.mm', 1, '#include "PongQuartzCore18.h"\n', '#include "PongQuartzCore27.h"\n'),
    ('PongMetalPlugin.mm', 1, 'pongQuartzCore18DisplayPolicy();', 'pongQuartzCore27DisplayPolicy();'),
    ('PongMetalAbi.h', 1, 'extent=600; // actual 22H374 _MTLDevice metadata', 'extent=640; // actual 24C101 _MTLDevice metadata'),
    ('PrimeShaders.h', 1, '"Pong22H374-"', '"Pong24C101-"'),
    (FRONTEND, 1, 'extern "C" void sys_dcache_flush(void *start, size_t length);\n', ''),
    (FRONTEND, 1, 'sys_dcache_flush(reinterpret_cast<void *>(range.first),range.second);', 'cleanDataCache(range.first,range.second);'),
    (FRONTEND, 1, '@interface NBObject : NSObject\n', '#include "PongMetalMissing27.inc"\n@interface NBObject : NSObject\n'),
    (FRONTEND, 1, '''- (void)doesNotRecognizeSelector:(SEL)selector {
 if(gMissing)gMissing(class_getName(object_getClass(self)),sel_getName(selector));
 noteProblem([NSString stringWithFormat:@"missing %s %s",class_getName(object_getClass(self)),sel_getName(selector)]);
 [super doesNotRecognizeSelector:selector];
}
''', SIGNATURE + '// Attributes a resource\'s memory to another process; there is nothing to attribute here.\n'
     '- (void)setResponsibleProcess:(int)pid {(void)pid;}\n'),
    (FRONTEND, 1, '''- (void)doesNotRecognizeSelector:(SEL)selector {
 if(gMissing)gMissing("NativeBridgeMetalDevice",sel_getName(selector));
 noteProblem([NSString stringWithFormat:@"missing device %s",sel_getName(selector)]);
 [super doesNotRecognizeSelector:selector];
}
''', SIGNATURE),
    (FRONTEND, 1, '@interface NBLibrary : NBObject\n@property(nonatomic) NmbLibrary *handle;\n',
     '@interface NBLibrary : NBObject\n@property(nonatomic) NmbLibrary *handle;\n@property(nonatomic,copy) NSArray<NSString *> *externNames;\n'),
    # externNames reads the mapped bytes after the last use ARC sees
    (FRONTEND, 1, 'dispatch_data_t mapped=dispatch_data_create_map(data,&bytes,&size);',
     'NS_VALID_UNTIL_END_OF_SCOPE dispatch_data_t mapped=dispatch_data_create_map(data,&bytes,&size);'),
    (FRONTEND, 1, 'nmb_library_new(gDevice,bytes,size,false);(void)mapped;gTimeLibrary.add(libraryBegan);\n'
     ' if(!handle)return failWith<id<MTLLibrary>>(error,@"library",nil);\n NBLibrary *library=[NBLibrary new];library.handle=handle;',
     'nmb_library_new(gDevice,bytes,size,false);gTimeLibrary.add(libraryBegan);\n'
     ' if(!handle)return failWith<id<MTLLibrary>>(error,@"library",nil);\n NBLibrary *library=[NBLibrary new];library.handle=handle;'
     'library.externNames=externNames(bytes,size);(void)mapped;'),
    (FRONTEND, 1, 'nmb_library_new(gDevice,bytes.bytes,bytes.length,false);gTimeLibrary.add(libraryBegan);\n'
     ' if(!handle)return failWith<id<MTLLibrary>>(error,@"library",nil);\n NBLibrary *library=[NBLibrary new];library.handle=handle;',
     'nmb_library_new(gDevice,bytes.bytes,bytes.length,false);gTimeLibrary.add(libraryBegan);\n'
     ' if(!handle)return failWith<id<MTLLibrary>>(error,@"library",nil);\n NBLibrary *library=[NBLibrary new];library.handle=handle;'
     'library.externNames=externNames(bytes.bytes,bytes.length);'),
    (FRONTEND, 1, '// The device queries the runtime answers (nmb_device_answer_selector), as methods of the device class.',
     '#include "PongMetalFrontend27.inc"\n\n'
     '// The device queries the runtime answers (nmb_device_answer_selector), as methods of the device class.'),
)

if __name__ == '__main__':
    tree = Path(sys.argv[1]) / 'drivers/PongMetal'
    texts, bad = {}, 0
    for name, times, old, new in EDITS:
        text = texts.get(name) or (tree / name).read_bytes().decode()
        if text.count(old) != times:
            print(f'{name}: {text.count(old)} places, expected {times}: {old[:80]!r}')
            bad += 1
        texts[name] = text.replace(old, new)
    if bad:
        raise SystemExit('PongMetal is not the version these edits were made for; nothing written')
    if '--check' not in sys.argv:
        for name, text in texts.items():
            (tree / name).write_bytes(text.encode())
        for name in ('PongQuartzCore27.h', 'PongMetalMissing27.inc', 'PongMetalFrontend27.inc'):
            shutil.copyfile(HERE / name, tree / name)
    print(f'{len(EDITS)} PongMetal edits for 24C101', 'checked' if '--check' in sys.argv else 'applied')
