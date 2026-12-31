"""Run the production DCN power gating over fake registers: a DSC the panel runs on must keep its power."""
import pathlib
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]


class DcnUnusedPgTest(unittest.TestCase):
    def test_only_unused_blocks_are_gated(self):
        source = (ROOT / 'src/phxaccel/accel/phxfb.cpp').read_text()
        code = r'''
#include <cassert>
#include <cstdint>
#include <set>
#include <vector>
using IOReturn=int;
constexpr int kIOReturnSuccess=0,kIOReturnNotReady=1;
int gDrrDcnPg=0;
template<class... T> void PFBLOG(const char *, T...) {}
void IOLockLock(int *l) { assert(!*l); *l=1; }
void IOLockUnlock(int *l) { assert(*l); *l=0; }
std::vector<uint32_t> regs(0x5000);
struct Map { uint64_t getLength() { return regs.size()*4; } uintptr_t getVirtualAddress() { return (uintptr_t)regs.data(); } };
constexpr uint32_t kDomains[]={0x3544u,0x3546u,0x3549u,0x354bu,0x354du,0x354fu};
void IODelay(unsigned) {   // the power FSM follows the config, and only while IP_REQUEST_EN is set
    if (regs[0x3555]&1) for (uint32_t d : kDomains) regs[d+1]=(regs[d]&0x100u) ? 2u<<30 : 0u;
}
struct Panel {
    int mutex=0; int *fDrrLock=&mutex; Map map; Map *fMmio=&map;
''' + method(source, 'IOReturn setDcnUnusedPg(bool enable)') + r'''
};
std::set<uint32_t> gated() { std::set<uint32_t> s; for (uint32_t d : kDomains) if (regs[d+1]>>30==2) s.insert(d); return s; }
void mode(bool odm, uint32_t dscs) {
    regs.assign(regs.size(),0);
    regs[0x4f8b]=odm ? 1 : 0;
    for (unsigned d=0;d<4;d++) regs[0x4f24+d]=(dscs>>d&1) | d<<4;
}
int main() {
    using S=std::set<uint32_t>;
    struct { bool odm; uint32_t dscs; S off; } cases[]={
        {true, 0x3, S{0x354d,0x354f}},                                 // 120 Hz ODM 2:1 on DSC0+1, as before
        {false,0x0, S{0x3544,0x3546,0x3549,0x354b,0x354d,0x354f}},     // one uncompressed pipe, as before
        {false,0x1, S{0x3544,0x3546,0x354b,0x354d,0x354f}},            // --mode single: DSC0 feeds the panel
        {true, 0x7, S{0x354f}},
    };
    for (auto &c : cases) {
        mode(c.odm,c.dscs);
        Panel p;
        assert(!p.setDcnUnusedPg(true) && gated()==c.off && gDrrDcnPg==1 && !p.mutex && !(regs[0x3555]&1));
        assert(!p.setDcnUnusedPg(true) && gated()==c.off);
        regs[0x4f24]|=1;   // a DSC taken into use while gated is still powered by the way back
        assert(!p.setDcnUnusedPg(false) && gated().empty() && gDrrDcnPg==0);
    }
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
