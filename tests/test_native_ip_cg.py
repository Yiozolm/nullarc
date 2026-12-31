"""Clock gating outside GC: the production code must leave the writes Linux made on the same GPU, and undo them."""
import lzma
import pathlib
import re
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()
TRACE = ROOT / 'hardware/dumps/firebat_u6c/linux_amdgpu_trace/regtrace_init.txt.xz'
# dword offsets: ATHUB_MISC_CNTL, HDP_MEM_POWER_CTRL, HDP_CLK_CNTL, IH_CLK_CTRL; BIF0 CPM_CONTROL, PCIE_CNTL2, TX_POWER_CTRL_1
IPS = {1: (0xcd7,), 2: (0xff4, 0xff8), 4: (0x4460118, 0x446001c, 0x4460187), 8: (0x117b,)}


def linux_accesses():
    """{ip: ([(register, value)] first reads, [(register, value)] writes)} from the ftrace of a working Linux."""
    found = {ip: ({}, []) for ip in IPS}
    with lzma.open(TRACE, 'rt', errors='replace') as trace:
        for line in trace:
            m = re.search(r'amdgpu_device_([rw])reg: 0x\w+, 0x(\w+), 0x(\w+)', line)
            if not m:
                continue
            reg, value = int(m[2], 16), int(m[3], 16)
            for ip, regs in IPS.items():
                if reg in regs:
                    if m[1] == 'r':
                        found[ip][0].setdefault(reg, value)
                    else:
                        found[ip][1].append((reg, value))
    return found


class NativeIpCgTest(unittest.TestCase):
    def test_same_writes_as_linux_and_back(self):
        linux = linux_accesses()
        for before, writes in linux.values():
            self.assertTrue(before and writes)
        self.assertEqual([w[1] & 0xc0 for w in linux[1][1]], [0x40, 0xc0])
        linux[1][1][:] = linux[1][1][-1:]   # Linux sets ATHUB's two bits one after the other, the driver both at once
        consts = ''.join(re.findall(r'^static constexpr uint32_t k(?:Reg(?:Athub|Hdp|IhClk|Pcie)|Smn|AthubCg|Hdp|IhClk|Bif)\w+ .*\n',
                                    SOURCE, re.M))
        consts += re.search(r'^enum : uint32_t \{ kIpCg.*\n', SOURCE, re.M)[0]
        code = r'''
#include <cassert>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>
using IOReturn=int;
constexpr int kIOReturnSuccess=0,kIOReturnNotReady=1,kIOReturnBadArgument=2,kIOReturnUnsupported=3,kIOReturnIOError=4;
struct Lock { bool held=false; };
void IOLockLock(Lock *l) { assert(!l->held); l->held=true; }
void IOLockUnlock(Lock *l) { assert(l->held); l->held=false; }
template<class... T> void IOLog(const char *, T...) {}
int gIpCg=0;
using Writes=std::vector<std::pair<uint32_t,uint32_t>>;
''' + consts + r'''
struct PhxBringup {
    Lock gpuMutex; Lock *gpuLock=&gpuMutex;
    void *mmio=this;
    bool isSleeping=false, ready=true, ipCgSaved=false;
    int gfxRef=0;
    uint32_t origAthub=0, origHdpClk=0, origHdpMem=0, origIhClk=0, origBifCpm=0, origBifCntl2=0, origBifTx=0;
    mutable std::map<uint32_t,uint32_t> regs;   // dword offset; NBIO's are reached through INDEX2/DATA2 only
    mutable Writes writes;
    mutable uint32_t index=0;
    std::map<uint32_t,uint32_t> stuck;          // bits of a register that ignore writes
    bool gpuReady() const { return ready; }
    void gfxOffDisallow() { gfxRef++; }
    void gfxOffAllow() { assert(gfxRef>0); gfxRef--; }
    uint32_t *at(uint32_t r) const {
        if (r==kRegPcieData2) { assert(index%4==0); r=index/4; assert(r>0x4000000); } else assert(r<0x1260);
        assert(regs.count(r)); return &regs[r];
    }
    uint32_t rreg(uint32_t r) const { assert(gpuLock->held && gfxRef); return r==kRegPcieIndex2 ? index : *at(r); }
    void wreg(uint32_t r, uint32_t v) const {
        assert(gpuLock->held && gfxRef);
        if (r==kRegPcieIndex2) { index=v; return; }
        uint32_t *p=at(r); const uint32_t reg = r==kRegPcieData2 ? index/4 : r;
        const auto s=stuck.find(reg); const uint32_t keep = s==stuck.end() ? 0 : s->second;
        *p=(*p & keep)|(v & ~keep); writes.push_back({reg,v});
    }
    IOReturn setIpCg(uint32_t want);
    uint32_t smnRead(uint32_t addr) const;
    void smnWrite(uint32_t addr, uint32_t value) const;
    bool ipCgApply(uint32_t ip, bool on);
    void ipCgOffLocked();
};
'''
        for signature in ('uint32_t PhxBringup::smnRead(uint32_t addr) const',
                          'void PhxBringup::smnWrite(uint32_t addr, uint32_t value) const',
                          'bool PhxBringup::ipCgApply(uint32_t ip, bool on)', 'void PhxBringup::ipCgOffLocked()',
                          'IOReturn PhxBringup::setIpCg(uint32_t want)'):
            code += method(SOURCE, signature)

        def pairs(items):
            return '{' + ','.join('{0x%xu,0x%xu}' % i for i in items) + '}'
        before = {r: v for regs, _ in linux.values() for r, v in regs.items()}
        code += 'const std::map<uint32_t,uint32_t> found=%s;\n' % pairs(before.items())
        code += 'const std::map<uint32_t,Writes> linuxWrites={%s};\n' % ','.join(
            '{%uu,%s}' % (ip, pairs(w)) for ip, (_, w) in linux.items())
        code += r'''
void idle(const PhxBringup &p) { assert(!p.gpuMutex.held && !p.gfxRef); }
int main() {
    for (const auto &ip : linuxWrites) {
        PhxBringup p; p.regs=found; gIpCg=0;
        assert(p.setIpCg(ip.first)==kIOReturnSuccess && gIpCg==(int)ip.first); idle(p);
        assert(p.writes==ip.second);
        auto after=found; for (const auto &w : ip.second) after[w.first]=w.second;
        assert(p.regs==after);
        p.writes.clear();
        assert(p.setIpCg(ip.first)==kIOReturnSuccess && p.writes.empty());   // already so
        assert(p.setIpCg(0)==kIOReturnSuccess && gIpCg==0 && p.regs==found); idle(p);
    }
    {   // all of them, one off while the others stay, and live status bits that moved in between are kept
        PhxBringup p; p.regs=found; gIpCg=0;
        assert(p.setIpCg(15)==kIOReturnSuccess && gIpCg==15);
        p.regs[0xcd7]^=0x00010000; p.regs[0x4460118]^=0x08000000;
        assert(p.setIpCg(13)==kIOReturnSuccess && gIpCg==13);
        assert(p.regs[0xff4]==found.at(0xff4) && p.regs[0xff8]==found.at(0xff8) && p.regs[0x117b]==0);
        p.gpuLock->held=true; p.gfxRef=1; p.ipCgOffLocked(); p.gpuLock->held=false; p.gfxRef=0;   // stop()
        auto want=found; want[0xcd7]^=0x00010000; want[0x4460118]^=0x08000000;
        assert(gIpCg==0 && p.regs==want);
    }
    {   // gates the firmware had already opened stay open after "off"
        PhxBringup p; p.regs=found; p.regs[0xcd7]|=0x40; p.regs[0x4460118]|=1; p.regs[0xff4]|=0x00030003; p.regs[0xff8]&=~0x80000000u; p.regs[0x117b]=0x08000000;
        const auto start=p.regs; gIpCg=0;
        assert(p.setIpCg(15)==kIOReturnSuccess && p.setIpCg(0)==kIOReturnSuccess && p.regs==start);
    }
    {   // only the gating's own bits change, whatever else a register holds (masks from Linux's asic_reg headers)
        const std::map<uint32_t,uint32_t> own={{0xcd7,0xc0},{0xff4,0x000f000f},{0xff8,0xfc000000},{0x117b,0xf8000000},
                                               {0x4460118,0x1e3},{0x446001c,0x10000},{0x4460187,0x9}};
        for (const uint32_t fill : {0x5a5a5a5au,0xa5a5a5a5u,0x01010101u}) {
            PhxBringup p; gIpCg=0;
            for (const auto &o : own) p.regs[o.first]=fill;
            const auto start=p.regs;
            assert(p.setIpCg(15)==kIOReturnSuccess);
            for (const auto &o : own) assert(!((p.regs[o.first]^fill) & ~o.second));
            assert((p.regs[0xcd7]&0xc0)==0xc0 && (p.regs[0xff4]&0x000f000f)==0x00030003 && !(p.regs[0xff8]&0xfc000000));
            assert(!(p.regs[0x117b]&0xf8000000) && (p.regs[0x4460118]&0x1e3)==0x1e3 && (p.regs[0x446001c]&0x10000) && (p.regs[0x4460187]&9)==9);
            // HDP's memory clocks are forced on at every write of its memory power mode, both ways
            assert(p.setIpCg(0)==kIOReturnSuccess && p.regs==start);
            bool forced=false; unsigned modes=0;
            for (const auto &w : p.writes) {
                if (w.first==0xff8) forced=(w.second&0x0c000000)==0x0c000000;
                if (w.first==0xff4) { assert(forced); modes++; }
            }
            assert(modes==4 || (modes==3 && !(fill&0x000f000f)));
        }
    }
    for (const uint32_t reg : {0xcd7u,0xff4u,0xff8u,0x4460118u,0x446001cu,0x4460187u,0x117bu}) {
        PhxBringup p; p.regs=found; gIpCg=0; p.stuck[reg]=0xFFFFFFFFu;   // does not take the write: undone and reported
        assert(p.setIpCg(15)==kIOReturnIOError); idle(p);
        assert(p.setIpCg(0)==kIOReturnSuccess && gIpCg==0 && p.regs==found);
        PhxBringup gone; gone.regs=found; gone.regs[reg]=0xFFFFFFFFu;    // not there: nothing is written
        assert(gone.setIpCg(1)==kIOReturnUnsupported && gone.writes.empty() && !gone.ipCgSaved && !gIpCg); idle(gone);
    }
    PhxBringup p; p.regs=found; gIpCg=0;
    assert(p.setIpCg(16)==kIOReturnBadArgument && p.setIpCg(0xFFFFFFFFu)==kIOReturnBadArgument);
    p.isSleeping=true; assert(p.setIpCg(1)==kIOReturnNotReady); idle(p); p.isSleeping=false;
    p.ready=false; assert(p.setIpCg(1)==kIOReturnNotReady); idle(p);
    assert(p.writes.empty() && !gIpCg);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=all', str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([path / 'test'], check=True)


if __name__ == '__main__':
    unittest.main()
