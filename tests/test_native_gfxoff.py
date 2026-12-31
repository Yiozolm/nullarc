"""Run the production GFXOFF methods against a fake SMU and clock: when the GPU may sleep, and what the counters say."""
import pathlib
import re
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]
SOURCE = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()


class NativeGfxOffTest(unittest.TestCase):
    def test_interrupt_arms_after_the_waiters_and_stop_keeps_the_gpu_awake(self):
        action = method(SOURCE, 'void PhxBringup::ihAction(OSObject *owner, IOInterruptEventSource *, int)')
        self.assertLess(action.index('IOLockUnlock(me->waitLock)'), action.index('me->gfxOffArmDrained()'))
        stop = method(SOURCE, 'void PhxBringup::stop(IOService *provider)')
        self.assertLess(stop.index('gfxOffDisallow();'), stop.index('ihDisableLocked();'))
        self.assertNotIn('gfxOffAllow();', stop)

    def test_drained_queues_shorten_the_wait(self):
        code = r'''
#include <cassert>
#include <cstdint>
#include <map>
using IOReturn=int; using SInt64=int64_t; using thread_call_param_t=void*;
constexpr int kIOReturnSuccess=0,kIOReturnTimeout=1;
constexpr uint32_t PHX_PPSMC_AllowGfxOff=1,PHX_PPSMC_DisallowGfxOff=2;
constexpr unsigned kMillisecondScale=1000000,kMicrosecondScale=1000;
struct Lock { bool held=false; };
void IOLockLock(Lock *l) { assert(!l->held); l->held=true; }
void IOLockUnlock(Lock *l) { assert(l->held); l->held=false; }
bool IOLockTryLock(Lock *l) { if (l->held) return false; l->held=true; return true; }
uint64_t now=0, timer=0;   // ns; timer 0 = not armed
uint64_t mach_absolute_time() { return now; }
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns=t; }
void clock_interval_to_deadline(uint32_t n, unsigned scale, uint64_t *d) { *d=now+(uint64_t)n*scale; }
void thread_call_enter_delayed(void *, uint64_t d) { timer=d; }
void thread_call_cancel(void *) { timer=0; }
void OSAddAtomic64(SInt64 n, SInt64 *v) { *v+=n; }
void IODelay(unsigned us) { now+=us*1000ull; }
template<class... T> void IOLog(const char *, T...) {}
int gGfxOffEnable=1, gGfxOffDelayMs=80, gGfxOffActive=0, gGfxOffDrainUs=0, gGfxOffExitUsMax=0;
SInt64 gGfxOffEntries=0, gGfxOffExits=0, gGfxOffDrainArms=0, gGfxOffUs=0, gGfxOffExitUs=0, gIrqEopLost=0;
volatile int gFenceIrq=1;
'''
        for name in ('kRegCpIntCntl', 'kRegCpIntCntlRing0', 'kRegCpMe1Pipe0IntCntl', 'kCpEopIntMask'):
            code += re.search(r'^static constexpr uint32_t %s\b.*$' % name, SOURCE, re.M)[0] + '\n'
        code += r'''
struct PhxBringup {
    Lock gpuMutex, gfxMutex; Lock *gpuLock=&gpuMutex, *gfxOffLock=&gfxMutex;
    void *mmio=this, *gfxOffCall=this;
    bool isSleeping=false, stopped=false, ready=true, gfxOffAllowed=false, off=false;
    int32_t gfxOffRef=0; uint64_t gfxOffSince=0, gSeq=0, retired=0;
    unsigned refuse=0;
    std::map<uint32_t,uint32_t> regs;
    bool isStopped() const { return stopped; }
    bool gpuReady() const { return ready; }
    uint64_t gpuRetiredLocked() const { assert(gpuLock->held); return retired; }
    uint32_t rreg(uint32_t r) { assert(!off); return regs[r]; }
    void wreg(uint32_t r, uint32_t v) { assert(!off); regs[r]=v; }
    IOReturn smuMessage(uint32_t msg, uint32_t, uint32_t *resp, uint32_t *) {
        assert(gfxOffLock->held);
        now+=msg==PHX_PPSMC_DisallowGfxOff ? 200000 : 50000;
        if (refuse) { refuse--; return kIOReturnTimeout; }
        off = msg==PHX_PPSMC_AllowGfxOff; *resp=1; return kIOReturnSuccess;
    }
    void gfxOffDisallow(); void gfxOffAllow(); void gfxOffArmDrained(); void gfxOffIdleWork();
    void submit() { IOLockLock(gpuLock); gfxOffDisallow(); assert(!off); gSeq++; gfxOffAllow(); IOLockUnlock(gpuLock); }
    void interrupt(uint64_t done) { retired=done; gfxOffArmDrained(); assert(!gpuLock->held && !gfxOffLock->held); }
    void run(uint64_t ns) {   // time passes, the timer fires when due
        const uint64_t end=now+ns;
        while (timer && timer<=end) { if (timer>now) now=timer; timer=0; gfxOffIdleWork(); }
        if (now<end) now=end;
    }
};
'''
        for signature in ('void PhxBringup::gfxOffDisallow()', 'void PhxBringup::gfxOffAllow()',
                          'void PhxBringup::gfxOffArmDrained()', 'void PhxBringup::gfxOffIdleWork()'):
            code += method(SOURCE, signature)
        code += r'''
constexpr uint64_t ms=1000000;
// 60 Hz drawing, 4 ms of GPU work a frame; how long the GPU was allowed to sleep, in ms, over a second
uint64_t second(int drainUs) {
    PhxBringup p; now=ms; timer=0; gGfxOffDrainUs=drainUs; gGfxOffUs=0; gGfxOffEntries=gGfxOffExits=gGfxOffDrainArms=0;
    p.regs[kRegCpIntCntlRing0]=kCpEopIntMask;
    for (int f=0; f<60; f++) { const uint64_t t=now; p.submit(); p.run(4*ms); p.interrupt(p.gSeq); p.run(t+16*ms-now); }
    return gGfxOffUs/1000;
}
int main() {
    assert(second(0)==0 && gGfxOffEntries==0 && gGfxOffDrainArms==0);   // as before: the 80 ms never run out
    const uint64_t slept=second(3000);
    assert(gGfxOffEntries==60 && gGfxOffExits==59 && gGfxOffDrainArms==60 && slept>450 && slept<16*60);
    assert(gGfxOffExitUs==59*200 && gGfxOffExitUsMax==200);

    PhxBringup p; now=ms; timer=0; gGfxOffDrainUs=3000; gIrqEopLost=0;
    p.regs[kRegCpIntCntlRing0]=kCpEopIntMask;
    // two submissions, one still running: the long timer stays, and an early tick does not let the GPU sleep
    p.submit(); p.submit(); const uint64_t armed=timer;
    p.interrupt(1); assert(timer==armed);
    p.gfxOffIdleWork(); assert(!p.off && timer==now+80*ms);
    p.interrupt(2); assert(timer==now+3*ms);
    // new work inside the short wait: the timer goes back to the long one, and firing meanwhile is harmless
    p.run(ms); p.submit(); assert(timer==now+80*ms);
    p.gfxOffIdleWork(); assert(!p.off);
    p.interrupt(3); p.run(3*ms); assert(p.off && gGfxOffActive==1);
    p.interrupt(3); assert(!timer);                                    // already off
    // the exit finds the interrupt enables gone, counts it and sets them again
    p.regs[kRegCpIntCntlRing0]=0; p.submit();
    assert(gIrqEopLost==1 && (p.regs[kRegCpIntCntlRing0]&kCpEopIntMask)==kCpEopIntMask);
    // never waits for a lock, never arms while asleep, stopped, switched off or without a GPU
    timer=0; p.retired=p.gSeq;
    p.gpuMutex.held=true; p.gfxOffArmDrained(); p.gpuMutex.held=false; assert(!timer);
    p.gfxMutex.held=true; p.gfxOffArmDrained(); assert(!timer && !p.gpuMutex.held); p.gfxMutex.held=false;
    p.gfxOffRef=1; p.interrupt(p.gSeq); assert(!timer); p.gfxOffRef=0;
    p.isSleeping=true; p.interrupt(p.gSeq); assert(!timer); p.isSleeping=false;
    p.stopped=true; p.interrupt(p.gSeq); assert(!timer); p.stopped=false;
    p.ready=false; p.interrupt(p.gSeq); assert(!timer); p.ready=true;
    gGfxOffEnable=0; p.interrupt(p.gSeq); assert(!timer); gGfxOffEnable=1;
    // out-of-range values are clamped
    gGfxOffDrainUs=1; p.interrupt(p.gSeq); assert(timer==now+500000);
    gGfxOffDrainUs=1000000; p.interrupt(p.gSeq); assert(timer==now+20*ms);
    gGfxOffDrainUs=-5; timer=0; p.interrupt(p.gSeq); assert(!timer);
    // an exit the SMU refuses twice leaves the state as it was
    gGfxOffDrainUs=3000; p.interrupt(p.gSeq); p.run(3*ms); assert(p.off);
    const SInt64 exits=gGfxOffExits; p.refuse=2; p.gfxOffDisallow();
    assert(p.gfxOffAllowed && gGfxOffExits==exits); p.gfxOffAllow(); p.gfxOffDisallow(); assert(!p.gfxOffAllowed && gGfxOffExits==exits+1);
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
