// SPDX-License-Identifier: MIT
// Included by NativeBridgeMetalFrontend.mm after its classes (patch_metal27.py): the methods iPadOS 27.3.1's QuartzCore, CoreImage,
// RenderBox, VideoToolbox and MPSCore send that the 18.7 frontend does not answer, with the types of the 24C101 protocols.
// Compiled against the iOS 18 SDK, so the new descriptors are read through these informal protocols. Not run on 27.
@protocol PongTextureViewDescriptor27
- (MTLPixelFormat)pixelFormat;
- (MTLTextureType)textureType;
- (NSRange)levelRange;
- (NSRange)sliceRange;
- (MTLTextureSwizzleChannels)swizzle;
@end
@protocol PongBufferDescriptor27
- (IOSurfaceRef)iosurface;
- (void *)contents;
- (NSUInteger)length;
- (NSUInteger)resourceOptions;
- (BOOL)noCopy;
- (void (^)(void *,NSUInteger))deallocator;
@end
// ponytail: an identity (the runtime's handle), not an address a shader can follow. Nothing here writes it into an argument buffer; give
// the runtime a real resource id if 27 does.
#define PONG_RESOURCE_ID - (MTLResourceID)gpuResourceID {MTLResourceID answer;const uint64_t value=(uint64_t)(uintptr_t)self.handle; \
 static_assert(sizeof answer==sizeof value,"MTLResourceID");memcpy(&answer,&value,sizeof answer);return answer;}

@implementation NBTexture (Pong27)
PONG_RESOURCE_ID
- (float)minLOD {return 0;}
- (NSInteger)sparseTextureTier {return 0;}   // not sparse
- (id<MTLTexture>)newTextureViewWithDescriptor:(id<PongTextureViewDescriptor27>)d {
 if(!d)return nil;
 return [self newTextureViewWithPixelFormat:d.pixelFormat textureType:d.textureType levels:d.levelRange slices:d.sliceRange swizzle:d.swizzle];
}
@end
@implementation NBBuffer (Pong27)
- (NSInteger)sparseBufferTier {return 0;}
@end
@implementation NBHeap (Pong27)
- (NSUInteger)allocatedSize {return self.currentAllocatedSize;}
@end
@implementation NBLibrary (Pong27)
- (NSArray<NSString *> *)externFunctionNames {return self.externNames?:@[];}
- (id)reflectionForFunctionWithName:(NSString *)name {(void)name;return nil;}
@end
@implementation NBComputePipeline (Pong27)
PONG_RESOURCE_ID
- (NSUInteger)allocatedSize {return 0;}   // the runtime keeps no size of a pipeline
- (id)reflection {return nil;}
- (MTLSize)requiredThreadsPerThreadgroup {return MTLSizeMake(0,0,0);}   // none required
- (NSUInteger)imageblockMemoryLengthForDimensions:(MTLSize)size {(void)size;return 0;}
@end
@implementation NBRenderPipeline (Pong27)
PONG_RESOURCE_ID
- (NSUInteger)allocatedSize {return 0;}
- (id)reflection {return nil;}
@end
@implementation NBSampler (Pong27)
PONG_RESOURCE_ID
@end
@implementation NBDepthStencil (Pong27)
PONG_RESOURCE_ID
@end
@implementation NBCommandBuffer (Pong27)
- (void)encodeSignalEvent:(id<MTLEvent>)event value:(uint64_t)value agentMask:(uint64_t)mask {(void)mask;[self encodeSignalEvent:event value:value];}
@end
@implementation NBComputeEncoder (Pong27)
// The translator makes no pipeline that uses an imageblock, so there is no size to keep.
- (void)setImageblockWidth:(NSUInteger)width height:(NSUInteger)height {(void)width;(void)height;}
- (void)setVisibleFunctionTable:(id)table atBufferIndex:(NSUInteger)index {
 (void)index;if(table)[self.commandBuffer refuse:@"visible function table"];
}
@end
@implementation NBRenderEncoder (Pong27)
// The defaults change nothing; anything else is not drawn wrong but refused.
- (void)setColorAttachmentMap:(id)map {if(map)[self.commandBuffer refuse:@"color attachment map"];}
- (void)setDepthTestMinBound:(float)low maxBound:(float)high {if(low!=0 || high!=1)[self.commandBuffer refuse:@"depth bounds"];}
@end
@implementation NBDeviceMethods (Pong27)
- (id<MTLBuffer>)newBufferWithIOSurface:(IOSurfaceRef)surface {
 void *base=surface?IOSurfaceGetBaseAddress(surface):nullptr;
 if(!base){NBLOG(@"native-metal: buffer over an IOSurface without a mapping refused");return nil;}
 CFRetain(surface);
 // A refused import does not call its deallocator.
 id<MTLBuffer> buffer=[(id<MTLDevice>)self newBufferWithBytesNoCopy:base length:IOSurfaceGetAllocSize(surface) options:MTLResourceStorageModeShared
  deallocator:^(void *,NSUInteger){CFRelease(surface);}];
 if(!buffer)CFRelease(surface);
 return buffer;
}
- (id<MTLBuffer>)newBufferWithDescriptor:(id<PongBufferDescriptor27>)d {
 if(!d)return nil;
 if(d.iosurface)return [self newBufferWithIOSurface:d.iosurface];
 id<MTLDevice> device=(id<MTLDevice>)self;const MTLResourceOptions options=(MTLResourceOptions)d.resourceOptions;
 if(d.contents && d.noCopy)return [device newBufferWithBytesNoCopy:d.contents length:d.length options:options deallocator:d.deallocator];
 return d.contents?[device newBufferWithBytes:d.contents length:d.length options:options]:[device newBufferWithLength:d.length options:options];
}
@end
#undef PONG_RESOURCE_ID
