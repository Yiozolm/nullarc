// Does the plugin let go of an IOSurface once the app has dropped the surface and every texture of it (B-71)? Every line
// must end with "still alive: 0". Uses only this process's GPU memory: about 90 MB per frame when they leak, 20 frames.
// Build: clang -fobjc-arc -framework Foundation -framework IOSurface -framework Metal -o mtlprobe planeleak.m
// (mtlprobe is on the plugin's built-in allow list), run: ./mtlprobe [frames, at most 64]
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurface.h>
#import <Metal/Metal.h>
#include <unistd.h>
#include <objc/runtime.h>
static IOSurfaceRef make(int planar, size_t w, size_t h) {
    NSDictionary *p;
    if (planar) {
        size_t r0 = IOSurfaceAlignProperty(kIOSurfaceBytesPerRow, w * 2), r1 = r0, s0 = r0 * h, s1 = r1 * (h / 2);
        p = @{ (id)kIOSurfaceWidth:@(w), (id)kIOSurfaceHeight:@(h), (id)kIOSurfacePixelFormat:@((uint32_t)'x420'), (id)kIOSurfaceAllocSize:@(s0 + s1),
               (id)kIOSurfacePlaneInfo:@[
                 @{ (id)kIOSurfacePlaneWidth:@(w), (id)kIOSurfacePlaneHeight:@(h), (id)kIOSurfacePlaneBytesPerRow:@(r0), (id)kIOSurfacePlaneOffset:@0, (id)kIOSurfacePlaneSize:@(s0), (id)kIOSurfacePlaneBytesPerElement:@2 },
                 @{ (id)kIOSurfacePlaneWidth:@(w/2), (id)kIOSurfacePlaneHeight:@(h/2), (id)kIOSurfacePlaneBytesPerRow:@(r1), (id)kIOSurfacePlaneOffset:@(s0), (id)kIOSurfacePlaneSize:@(s1), (id)kIOSurfacePlaneBytesPerElement:@4 } ] };
    } else {
        size_t r = IOSurfaceAlignProperty(kIOSurfaceBytesPerRow, w * 4);
        p = @{ (id)kIOSurfaceWidth:@(w), (id)kIOSurfaceHeight:@(h), (id)kIOSurfacePixelFormat:@((uint32_t)'BGRA'), (id)kIOSurfaceBytesPerElement:@4, (id)kIOSurfaceBytesPerRow:@(r), (id)kIOSurfaceAllocSize:@(r * h) };
    }
    return IOSurfaceCreate((__bridge CFDictionaryRef)p);
}
static id<MTLTexture> tex(id<MTLDevice> d, IOSurfaceRef s, MTLPixelFormat f, size_t w, size_t h, int plane) {
    MTLTextureDescriptor *t = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:f width:w height:h mipmapped:NO];
    t.usage = MTLTextureUsageShaderRead; t.storageMode = MTLStorageModeManaged;
    return [d newTextureWithDescriptor:t iosurface:s plane:plane];
}
static void run(id<MTLDevice> d, const char *name, int planar, int formats, int n) {
    const size_t W = 3840, H = 2160; IOSurfaceID ids[64]; int failed = 0;
    for (int i = 0; i < n; i++) @autoreleasepool {
        IOSurfaceRef s = make(planar, W, H); ids[i] = IOSurfaceGetID(s);
        id<MTLTexture> a, b = nil;
        if (planar) { a = tex(d, s, MTLPixelFormatR16Unorm, W, H, 0); b = tex(d, s, MTLPixelFormatRG16Unorm, W/2, H/2, 1); if (!b) failed++; }
        else { a = tex(d, s, MTLPixelFormatBGRA8Unorm, W, H, 0); if (formats > 1) { b = tex(d, s, MTLPixelFormatBGRA8Unorm_sRGB, W, H, 0); if (!b) failed++; } }
        if (!a) failed++;
        a = b = nil; CFRelease(s);
    }
    @autoreleasepool { IOSurfaceRef s = make(0, 64, 64); id<MTLTexture> t = tex(d, s, MTLPixelFormatBGRA8Unorm, 64, 64, 0); (void)t; t = nil; CFRelease(s); } // the next insert sweeps
    usleep(300000);
    int alive = 0, unique = 0;   // the system hands a dropped surface's ID to the next one
    for (int i = 0; i < n; i++) { int seen = 0; for (int k = 0; k < i; k++) seen |= ids[k] == ids[i]; if (seen) continue; unique++;
        IOSurfaceRef s = IOSurfaceLookup(ids[i]);
        if (s) { if (IOSurfaceGetWidth(s) == W) alive++; CFRelease(s); } }
    printf("%d distinct IDs, ", unique);
    printf("%-34s %d surfaces dropped, still alive: %d, textures refused: %d, device allocated %lu MB\n", name, n, alive, failed, (unsigned long)(d.currentAllocatedSize >> 20)); fflush(stdout);
}
int main(int c, char **v) { @autoreleasepool {
    id<MTLDevice> d = MTLCreateSystemDefaultDevice(); if (!d) { puts("no device"); return 1; }
    int n = c > 1 ? atoi(v[1]) : 20; if (n < 1 || n > 64) n = 20;
    printf("%s, %s\n", d.name.UTF8String, class_getName(object_getClass(d)));
    run(d, "BGRA, one format (control)", 0, 1, n);
    run(d, "BGRA, two formats", 0, 2, n);
    run(d, "4:2:0 video, two planes", 1, 1, n);
} return 0; }
