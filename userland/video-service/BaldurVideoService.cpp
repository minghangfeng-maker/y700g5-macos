// SPDX-License-Identifier: BSD-2-Clause-Patent
// VideoToolbox decoder plug-in selectable by VTDecoderXPCService for sandboxed clients:
// VTDecoderXPCService skips in-process-only paravirtualized decoders unless a specification
// explicitly names one by DecoderID ("paravirtualized:<vtId>"), as this factory does.
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CMFormatDescription.h>
#include <VideoToolbox/VTErrors.h>
#include "BaldurVideoCaps.h"

typedef CFTypeRef VTVideoDecoderRef;

extern "C" {
#pragma GCC visibility push(default)
extern const CFStringRef kVTVideoDecoderSpecification_DecoderID;
OSStatus VTSelectAndCreateVideoDecoderInstance(CMVideoCodecType codecType, CFAllocatorRef allocator,
                                               CFDictionaryRef specification, VTVideoDecoderRef *decoderOut);
#pragma GCC visibility pop

// The CMFactoryFunction of every entry in Info.plist.
__attribute__((visibility("default")))
OSStatus BaldurVideoServiceCreateInstance(CMVideoCodecType codecType, CFAllocatorRef allocator, VTVideoDecoderRef *decoderOut)
{
    const baldurvideo::caps::CodecCaps *codec = baldurvideo::caps::findByFourcc(codecType);
    if (!codec)
        return kVTCouldNotFindVideoDecoderErr;
    // Registry ID VideoToolbox assigns to a decoder listed by the paravirtualization host.
    CFStringRef id = CFStringCreateWithFormat(allocator, nullptr, CFSTR("paravirtualized:%s"), codec->vtId);
    if (!id)
        return kVTAllocationFailedErr;
    const void *key = kVTVideoDecoderSpecification_DecoderID, *value = id;
    CFDictionaryRef specification = CFDictionaryCreate(allocator, &key, &value, 1, &kCFTypeDictionaryKeyCallBacks,
                                                       &kCFTypeDictionaryValueCallBacks);
    CFRelease(id);
    if (!specification)
        return kVTAllocationFailedErr;
    OSStatus status = VTSelectAndCreateVideoDecoderInstance(codecType, allocator, specification, decoderOut);
    CFRelease(specification);
    return status;
}
}
