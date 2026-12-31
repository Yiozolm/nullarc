"""Run the plugin's surface backing cache on real IOSurfaces: dropped ones must be let go, held ones kept (B-71)."""
from pathlib import Path
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / 'src/nmplugin/NVMTLDevice.m').read_text()


class SurfaceKeep(unittest.TestCase):
    def test_backings_live_exactly_as_long_as_the_application_holds_the_surface(self):
        code = r'''
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurface.h>
#import <objc/runtime.h>
static int live;
@interface NVMTLTexture : NSObject { @public IOSurfaceRef _surf; } @end
@implementation NVMTLTexture
- (void)dealloc { live--; if (_surf) CFRelease(_surf); }
@end
static char nvmtl_surface_keep_key;
'''
        code += method(SOURCE, 'static void nvmtl_surface_keep(')
        code += method(SOURCE, 'static void nvmtl_surface_sweep(')
        code += r'''
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s (live %d)\n", __LINE__, #x, live); exit(1); } } while (0)
static IOSurfaceRef surface(void) {
    return IOSurfaceCreate((__bridge CFDictionaryRef)@{ (id)kIOSurfaceWidth:@16, (id)kIOSurfaceHeight:@16, (id)kIOSurfaceBytesPerElement:@4 });
}
static void backing(id dev, IOSurfaceRef s, NSString *key) {
    NVMTLTexture *t = [NVMTLTexture new]; live++;
    t->_surf = (IOSurfaceRef)CFRetain(s);
    nvmtl_surface_keep(dev, key, t);
}
static void sweep(id dev) { @autoreleasepool { nvmtl_surface_sweep(dev); } }
int main(void) {
    NSObject *dev = [NSObject new];
    sweep(dev);                                             // nothing kept yet
    for (int backings = 1; backings <= 3; backings++) {     // one plane; two planes; two planes and a second format
        IOSurfaceRef s = surface(), other = surface();
        CHECK(s && other);
        @autoreleasepool {
            for (int i = 0; i < backings; i++) backing(dev, s, [NSString stringWithFormat:@"s/%d", i]);
            backing(dev, other, @"other/0");
        }
        sweep(dev); CHECK(live == backings + 1);            // the application holds both
        CFRetain(s); CFRelease(s);
        sweep(dev); CHECK(live == backings + 1);
        CFRelease(s);
        sweep(dev); CHECK(live == 1);                       // only the dropped surface goes, with all its backings
        CFRelease(other);
        sweep(dev); CHECK(live == 0);
    }
    @autoreleasepool {                                      // a run of dropped video frames leaves nothing behind
        for (int f = 0; f < 200; f++) {
            sweep(dev);
            CHECK(live <= 2);
            IOSurfaceRef s = surface();
            for (int p = 0; p < 2; p++) backing(dev, s, [NSString stringWithFormat:@"%d/%d", f, p]);
            CFRelease(s);
        }
    }
    sweep(dev); CHECK(live == 0);
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            (path / 'test.m').write_text(code)
            subprocess.run(['clang', '-fobjc-arc', '-Wall', '-Wextra', '-Werror', str(path / 'test.m'), '-framework',
                            'Foundation', '-framework', 'IOSurface', '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)

    def test_sweep_comes_before_the_allocation(self):
        body = method(SOURCE, '- (id<MTLTexture>)nvmtlNewSurfaceTexture:')
        self.assertLess(body.index('nvmtl_surface_sweep(self)'), body.index('nvmtl_surface_image_create('))


if __name__ == '__main__':
    unittest.main()
