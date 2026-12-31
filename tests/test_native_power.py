"""Run the production sleep/wake methods against fake registers and check what they leave behind."""
import pathlib
import re
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()


class NativePowerTest(unittest.TestCase):
    def test_driver_joins_the_plane_through_its_nub_once_it_can_take_power_calls(self):
        start = method(SOURCE, 'bool PhxBringup::start(IOService *provider)')
        self.assertNotIn('this->joinPMtree', start)
        order = [start.index(s) for s in ('pmLock = IOLockAlloc()', 'hangCall = thread_call_allocate', 'PMinit();',
                                          'provider->joinPMtree(this);', 'registerPowerDriver(this, pmStates, 2);',
                                          'makeUsable();', 'registerService();')]
        self.assertEqual(order, sorted(order))

    def test_sleep_and_wake(self):
        code = r'''
#include <cassert>
#include <cstdint>
#include <map>
#include <vector>
using IOReturn=int; using SInt32=int32_t;
constexpr int kIOReturnSuccess=0,kIOReturnNotReady=1,kIOReturnBusy=2,IOPMAckImplied=0;
struct IOService {};
struct Lock { bool held=false; };
void IOLockLock(Lock *l) { assert(!l->held); l->held=true; }
void IOLockUnlock(Lock *l) { assert(l->held); l->held=false; }
unsigned wakeups=0;
void IOLockWakeup(Lock *l, void *, bool) { assert(l->held); wakeups++; }
void IOSleep(unsigned);
void OSIncrementAtomic(volatile SInt32 *v) { *v=*v+1; }
unsigned cancels=0;
void thread_call_cancel(void *) { cancels++; }
template<class... T> void IOLog(const char *, T...) {}
volatile int gFenceIrq=0;
int gIrqState=0, gPmState=1, gCgPgState=1, gIpCg=15;
volatile SInt32 gPmCycles=0;
struct IrqSrc { bool on=false; void disable() { on=false; } };
'''
        for name in ('kRegCpIntCntl', 'kRegCpIntCntlRing0', 'kRegCpMe1Pipe0IntCntl', 'kRegIhRbCntl', 'kCpEopIntMask',
                     'kRegDoorbellAperEn'):
            code += re.search(r'^static constexpr uint32_t %s\b.*$' % name, SOURCE, re.M)[0] + '\n'
        code += r'''
struct PhxBringup;
PhxBringup *current=nullptr;
struct PhxBringup {
    Lock pmMutex, gpuMutex, gfxMutex, waitMutex;
    Lock *pmLock=&pmMutex, *gpuLock=&gpuMutex, *gfxOffLock=&gfxMutex, *waitLock=&waitMutex;
    mutable std::map<uint32_t,uint32_t> regs{{0x0de0,1}};
    void *mmio=this, *hangCall=this;
    IrqSrc src; IrqSrc *irqSrc=&src;
    bool isSleeping=false, fenceIrqOnWake=false, gpuAdopted=true, gpuLost=false, vmFaulted=false;
    bool hangArmed=false, irqCpSaved=false, ready=true, pending=false;
    uint32_t sleepDoorbellAper=0, origMe1Pipe0Int=0, ihRbCntlActive=0, waitGen=0;
    uint64_t sleepRetired=0, retired=0;
    int gfxRef=0, irqEnables=0, irqResult=0, arms=0;
    bool gpuReady() const { return !gpuLost && ready; }
    uint64_t gpuRetiredLocked() const { assert(gpuLock->held); return gpuLost ? sleepRetired : retired; }
    bool hasPendingHangWorkLocked() const { return pending; }
    void armHangLocked() { assert(gpuLock->held && !isSleeping); hangArmed=true; arms++; }
    void gfxOffDisallow() { gfxRef++; }
    void gfxOffAllow() { assert(gfxRef>0); gfxRef--; }
    // GC registers may be touched only with GFXOFF disallowed, and never once the GPU has lost its state
    void gc(uint32_t r) const { if (r>=0x1260) assert(gfxRef>0 && !gpuLost); }
    uint32_t rreg(uint32_t r) const { gc(r); return regs[r]; }
    void wreg(uint32_t r, uint32_t v) const { gc(r); regs[r]=v; }
    void rlcEnterSafeMode() const {}
    void rlcExitSafeMode() const {}
    IOReturn setFenceIrqEnabled(bool on) {
        assert(on && !isSleeping && !gpuLock->held && gfxRef>0);
        if (irqResult) return irqResult;
        irqEnables++; irqOn(); return 0;
    }
    void irqOn() {
        for (uint32_t r : {kRegCpIntCntl,kRegCpIntCntlRing0,kRegCpMe1Pipe0IntCntl}) regs[r]|=kCpEopIntMask;
        regs[kRegIhRbCntl]=0x00020001u; gFenceIrq=1; gIrqState=1; src.on=true;
    }
    bool quiet() const {
        return !gFenceIrq && !src.on && !(regs[kRegIhRbCntl]&0x00020001u) && !(regs[kRegCpIntCntl]&kCpEopIntMask) &&
               !(regs[kRegCpIntCntlRing0]&kCpEopIntMask) && !(regs[kRegCpMe1Pipe0IntCntl]&kCpEopIntMask);
    }
    void ihDisableLocked();
    void pmSleepLocked();
    void pmWakeLocked();
    bool gpuStateLost() const;
    IOReturn setPowerState(unsigned long, IOService *);
    IOReturn cyclePower();
};
bool sleptQuiet=false;
void IOSleep(unsigned) { sleptQuiet=current->isSleeping && current->quiet() && !gPmState; }
'''
        for signature in ('void PhxBringup::ihDisableLocked()',
                          'IOReturn PhxBringup::setPowerState(unsigned long ordinal, IOService *)',
                          'void PhxBringup::pmSleepLocked()', 'bool PhxBringup::gpuStateLost() const',
                          'void PhxBringup::pmWakeLocked()', 'IOReturn PhxBringup::cyclePower()'):
            code += method(SOURCE, signature) + '\n'
        code += r'''
int main() {
    {   // interrupts on at sleep come back on at the wake; a repeated call changes nothing
        PhxBringup p; p.irqOn(); p.hangArmed=true; p.pending=true; p.retired=7;
        p.setPowerState(0,nullptr);
        assert(p.isSleeping && p.quiet() && p.gfxRef==1 && !p.hangArmed && cancels==1 && wakeups==1 && !gPmState);
        p.setPowerState(0,nullptr);
        assert(p.gfxRef==1 && p.fenceIrqOnWake);
        p.setPowerState(1,nullptr);
        assert(!p.isSleeping && gFenceIrq && p.src.on && p.irqEnables==1 && !p.gfxRef && p.arms==1);
        assert(gPmState==1 && gPmCycles==1 && !p.vmFaulted && !p.fenceIrqOnWake);
        p.setPowerState(1,nullptr);
        assert(p.irqEnables==1 && gPmCycles==1 && !p.gfxRef);
        assert(!p.pmLock->held && !p.gpuLock->held && !p.waitLock->held);
    }
    gFenceIrq=0;
    {   // interrupts off at sleep, or turned off while asleep, stay off
        PhxBringup p; p.setPowerState(0,nullptr); p.setPowerState(1,nullptr);
        assert(!gFenceIrq && !p.irqEnables && !p.gfxRef);
        p.irqOn(); p.setPowerState(0,nullptr); p.fenceIrqOnWake=false; p.setPowerState(1,nullptr);
        assert(!gFenceIrq && !p.irqEnables && !p.gfxRef);
    }
    {   // interrupts that cannot be turned on again leave a working, polling driver
        PhxBringup p; p.irqOn(); p.irqResult=5; p.setPowerState(0,nullptr); p.setPowerState(1,nullptr);
        assert(!gFenceIrq && gPmState==1 && !p.gfxRef && !p.vmFaulted);
    }
    for (uint32_t aper : {0u,0xFFFFFFFFu}) {   // power was cut: no GC access, nothing retires, for good
        PhxBringup p; p.irqOn(); p.pending=true; p.retired=41;
        p.setPowerState(0,nullptr); p.regs[kRegDoorbellAperEn]=aper; p.retired=~0ull;
        p.setPowerState(1,nullptr);
        assert(p.gpuLost && p.vmFaulted && !p.gpuReady() && !p.irqEnables && !p.arms && gPmState==-1 && !p.gfxRef);
        p.gpuLock->held=true; assert(p.gpuRetiredLocked()==41); p.gpuLock->held=false;
        p.regs[kRegDoorbellAperEn]=1;
        p.setPowerState(0,nullptr); p.setPowerState(1,nullptr);
        assert(p.gpuLost && gPmState==-1 && !p.gfxRef && p.cyclePower()==kIOReturnNotReady);
        gFenceIrq=0;
    }
    for (uint32_t aper : {0u,0xFFFFFFFFu}) {   // no usable sample at sleep, or no GPU driven yet: not called a loss
        PhxBringup p; p.regs[kRegDoorbellAperEn]=aper;
        p.setPowerState(0,nullptr); p.regs[kRegDoorbellAperEn]=0; p.setPowerState(1,nullptr);
        assert(!p.gpuLost && !p.vmFaulted && gPmState==1);
        PhxBringup idle; idle.gpuAdopted=idle.ready=false;
        idle.setPowerState(0,nullptr); idle.regs[kRegDoorbellAperEn]=0; idle.setPowerState(1,nullptr);
        assert(!idle.gpuLost && gPmState==1 && idle.cyclePower()==kIOReturnNotReady);
    }
    {   // the debug entry runs both halves, and stays out of a real sleep
        PhxBringup p; current=&p; p.irqOn(); const int before=gPmCycles;
        assert(!p.cyclePower() && sleptQuiet && gFenceIrq && p.irqEnables==1 && gPmCycles==before+1 && !p.gfxRef);
        p.setPowerState(0,nullptr);
        assert(p.cyclePower()==kIOReturnBusy && p.isSleeping && !p.pmLock->held);
        p.setPowerState(1,nullptr);
    }
    {   // a start() that ran out of locks still answers
        PhxBringup p; p.pmLock=nullptr;
        assert(p.setPowerState(0,nullptr)==IOPMAckImplied && !p.isSleeping && p.cyclePower()==kIOReturnNotReady);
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
