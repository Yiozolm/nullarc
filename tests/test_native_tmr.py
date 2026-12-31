"""Run the production SETUP_TMR path: the size LOAD_TOC asks for is passed on whole or refused, never cut short."""
import pathlib
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]


class NativeTmrTest(unittest.TestCase):
    def test_tmr_size_is_whole_or_refused(self):
        source = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()
        code = r'''
#include <cassert>
#include <cstdint>
#include <initializer_list>
#include "phxbringup/PhxNativeABI.h"
#include "phxbringup/PhxRange.h"
using IOReturn=int;
constexpr int kIOReturnSuccess=0,kIOReturnNotReady=1,kIOReturnBadArgument=2;
void IOLockLock(int *l) { assert(!*l); *l=1; }
void IOLockUnlock(int *l) { assert(*l); *l=0; }
template<class... T> void IOLog(const char *, T...) {}
struct PhxBringup {
    int mutex=0; int *smuLock=&mutex;
    void *mmio=this, *fbAper=this;
    uint64_t ringMc=1, fbSize=0x20000000, fbPhys=0x480000000ull, tmrOff=PHX_VRAM_TMR_OFF, tmrMc=0x8008000000ull, tmrSize=0;
    bool tmrSetUp=false;
    unsigned commands=0; uint32_t sent[6]{};
    IOReturn pspRunCmd(uint32_t, const uint32_t *w, uint32_t n, uint64_t *) {
        commands++;
        for (uint32_t i=0;i<n;i++) sent[i]=w[i];
        return 0;
    }
    IOReturn pspCtl(uint32_t op, uint32_t arg, uint64_t out[4]);
};
''' + method(source, 'IOReturn PhxBringup::pspCtl(uint32_t op, uint32_t arg, uint64_t out[4])') + r'''
int main() {
    uint64_t out[4]{};
    for (uint32_t size : {0x4000000u, 0x4A00000u, 0x8000000u}) {
        PhxBringup p;
        assert(!p.pspCtl(1,size,out) && p.commands==1 && p.sent[2]==size && p.tmrSize==size && p.tmrSetUp && !p.mutex);
        assert(p.sent[4]==0x88000000u && p.sent[5]==4u);
    }
    for (uint32_t size : {0x4A00001u, 0x8001000u, 0xFFFFF000u}) {
        PhxBringup p;
        assert(p.pspCtl(1,size,out)==kIOReturnBadArgument && !p.commands && !p.tmrSize && !p.tmrSetUp && !p.mutex);
    }
    PhxBringup small; small.fbSize=0xC000000;   // 192 MiB of VRAM: 64 MiB fits at +128 MiB, 74 MiB does not
    assert(!small.pspCtl(1,0x4000000,out) && small.pspCtl(1,0x4A00000,out)==kIOReturnBadArgument && small.commands==1);
    PhxBringup p; p.ringMc=0;
    assert(p.pspCtl(1,0x4A00000,out)==kIOReturnNotReady && p.pspCtl(2,0,out)==kIOReturnNotReady && !p.commands);
    p.ringMc=1;
    assert(!p.pspCtl(2,0,out) && p.pspCtl(3,0,out)==kIOReturnBadArgument && p.commands==1);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-I' + str(ROOT / 'src'), str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
