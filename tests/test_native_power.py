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
    def run_code(self, code, sanitizer='address,undefined'):
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=' + sanitizer,
                            '-I', str(ROOT / 'src'), str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True, timeout=60)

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
int gIrqState=0, gPmState=1, gCgPgState=1, gIpCg=15, gGpuRebuilds=0;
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
    struct VmCtx { uint32_t hw=9; } vm[2];
    struct HwVmid { uint32_t ctx=1; uint64_t lastSeq=5; } hwv[2];
    uint64_t gSeq=7;
    bool sleepDrained=false, gateIsShut=false, gateEmpty=true, idle=true, canRebuild=false;
    int cgPgOnWake=0, ipCgOnWake=0, gateTries=0, rebuilds=0;
    static constexpr uint32_t kSmuKept[5]={0x30,0x25,0x1B,0x1E,0x1D};
    uint32_t smuKeptArg[5]={0,9,400,0,0}; bool smuKeptSet[5]={true,true,true,false,false};
    std::vector<uint32_t> sent;
    bool shutGate(uint32_t) { gateTries++; gateIsShut=true; return gateEmpty; }
    void openGate() { assert(!isSleeping && !gpuLock->held); gateIsShut=false; }
    bool drainQueues() { assert(gateIsShut && !gpuLock->held && !isSleeping); return idle; }
    bool rebuildGpu() {
        assert(isSleeping && gateIsShut && gfxRef>0 && !gpuLost); rebuilds++;
        if (!sleepDrained || !canRebuild) return false;
        regs[kRegDoorbellAperEn]=1; gCgPgState=gIpCg=0; return true;
    }
    // power savings return before the interrupts, with the gate still shut
    IOReturn setCgPgEnabled(bool on) { assert(on && !isSleeping && gateIsShut && !gFenceIrq); gCgPgState=1; return 0; }
    IOReturn setIpCg(uint32_t v) { assert(!isSleeping && gateIsShut); gIpCg=(int)v; return 0; }
    IOReturn smuMessage(uint32_t m, uint32_t a, uint32_t *r, uint32_t *) { assert(gateIsShut); sent.push_back(m); sent.push_back(a); *r=1; return 0; }
    bool gpuReady() const { return !gpuLost && ready; }
    uint64_t gpuRetiredLocked() const { assert(gpuLock->held); return gpuLost||isSleeping ? sleepRetired : retired; }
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
    {   // power was cut with nothing left to do: the GPU comes back with its settings, and only then do calls go on
        PhxBringup p; p.irqOn(); p.retired=7; p.canRebuild=true; gCgPgState=1; gIpCg=15;
        p.setPowerState(0,nullptr);
        assert(p.sleepDrained && p.gateIsShut && p.gateTries==1 && !p.vm[0].hw && !p.vm[1].hw && !p.hwv[0].ctx && !p.hwv[1].lastSeq);
        p.regs[kRegDoorbellAperEn]=0; p.setPowerState(1,nullptr);
        assert(!p.gpuLost && !p.vmFaulted && !p.gateIsShut && gPmState==1 && gGpuRebuilds==1 && gCgPgState==1 && gIpCg==15);
        assert(gFenceIrq && p.irqEnables==1 && !p.gfxRef);
        assert((p.sent==std::vector<uint32_t>{0x30,0,0x25,9,0x1B,400}));
        gFenceIrq=0; gPmCycles=0;
    }
    for (int left : {1,2,3}) {   // work or calls left over: contexts keep their VMIDs, and a power cut is final
        PhxBringup p; p.canRebuild=true; p.retired=left==1 ? 6 : 7; p.idle=left!=2; p.gateEmpty=left!=3;
        p.setPowerState(0,nullptr);
        assert(!p.sleepDrained && p.vm[0].hw==9 && p.hwv[0].ctx==1 && p.gateTries==(left==3 ? 2 : 1));
        p.regs[kRegDoorbellAperEn]=0; p.setPowerState(1,nullptr);
        assert(p.gpuLost && p.vmFaulted && gPmState==-1 && !p.gateIsShut && gGpuRebuilds==1);
        gFenceIrq=0;
    }
    gPmCycles=0; gPmState=1; cancels=wakeups=0;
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
        self.run_code(code)

    def test_client_calls_wait_out_a_sleep(self):
        code = r'''
#include <cassert>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>
using namespace std::chrono;
struct IOLock { std::mutex m; std::condition_variable cv; };
constexpr int THREAD_AWAKENED=0, THREAD_TIMED_OUT=1, THREAD_UNINT=0; constexpr uint32_t kMillisecondScale=1000000;
void IOLockLock(IOLock *l) { l->m.lock(); }
void IOLockUnlock(IOLock *l) { l->m.unlock(); }
void IOLockWakeup(IOLock *l, void *, bool) { l->cv.notify_all(); }
uint64_t now() { return (uint64_t)duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count(); }
void clock_interval_to_deadline(uint32_t n, uint32_t scale, uint64_t *d) { *d=now()+(uint64_t)n*scale; }
int IOLockSleep(IOLock *l, void *, int) { std::unique_lock<std::mutex> g(l->m,std::adopt_lock); l->cv.wait(g); g.release(); return 0; }
int IOLockSleepDeadline(IOLock *l, void *, uint64_t d, int) {
    std::unique_lock<std::mutex> g(l->m,std::adopt_lock);
    const bool woken=l->cv.wait_until(g,steady_clock::time_point(nanoseconds(d)))==std::cv_status::no_timeout; g.release();
    return woken ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
struct PhxBringup {
    IOLock mutex; IOLock *gateLock=&mutex; bool gateShut=false; uint32_t gateUsers=0; std::atomic<bool> stopped{false};
    bool isStopped() const { return stopped; }
    bool gateEnter(); void gateLeave(); bool shutGate(uint32_t); void openGate();
};
'''
        for signature in ('bool PhxBringup::gateEnter()', 'void PhxBringup::gateLeave()',
                          'bool PhxBringup::shutGate(uint32_t timeoutMs)', 'void PhxBringup::openGate()'):
            code += method(SOURCE, signature) + '\n'
        code += r'''
int main() {
    PhxBringup p; std::atomic<bool> asleep{false}, quit{false}; std::atomic<unsigned> calls{0};
    std::vector<std::thread> clients;
    for (int i=0;i<6;i++) clients.emplace_back([&] {
        while (!quit) { assert(p.gateEnter()); assert(!asleep); std::this_thread::yield(); assert(!asleep); calls++; p.gateLeave(); }
    });
    for (int i=0;i<50;i++) {
        assert(p.shutGate(5000)); asleep=true;
        const unsigned before=calls; std::this_thread::sleep_for(milliseconds(1)); assert(calls==before);
        asleep=false; p.openGate();
        while (calls==before) std::this_thread::yield();
    }
    quit=true; for (auto &t : clients) t.join();
    // a call that does not come out: the sleep goes on without it, and does not wait again at the wake
    assert(p.gateEnter()); const uint64_t t0=now(); assert(!p.shutGate(50) && now()-t0>=45000000ull);
    p.gateLeave(); assert(p.shutGate(50));
    // stop() with calls waiting
    std::thread late([&] { assert(p.gateEnter() && p.isStopped()); p.gateLeave(); });
    std::this_thread::sleep_for(milliseconds(20)); p.stopped=true; p.openGate(); late.join();
    assert(!p.gateUsers);
    PhxBringup none; none.gateLock=nullptr; assert(!none.gateEnter());
}
'''
        self.run_code(code, 'thread')
        entry = method(SOURCE, 'IOReturn IOAccelPhxNativeClient::externalMethod(uint32_t selector')
        order = [entry.index(s) for s in ('gateEnter()', 'beginAccess()', 'dispatchMethod(', 'endAccess()', 'gateLeave()')]
        self.assertEqual(order, sorted(order))

    def test_firmware_copy_rebuild_and_cold_boot(self):
        code = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include "phxbringup/PhxGpuBoot.h"
#include "phxbringup/PhxRange.h"
using IOReturn=int;
constexpr int kIOReturnSuccess=0,kIOReturnNotReady=1,kIOReturnBusy=2,kIOReturnBadArgument=3,kIOReturnNoMemory=4,
    kIOReturnExclusiveAccess=5,kIODirectionOut=2;
constexpr uint8_t kIOPCIConfigBaseAddress0=0x10,kIOPCIConfigBaseAddress2=0x18,kIOPCIConfigBaseAddress5=0x24;
struct Lock { bool held=false; };
void IOLockLock(Lock *l) { assert(!l->held); l->held=true; }
bool IOLockTryLock(Lock *l) { if (l->held) return false; l->held=true; return true; }
void IOLockUnlock(Lock *l) { assert(l->held); l->held=false; }
template<class... T> void IOLog(const char *, T...) {}
int gFwSnapshot=0,gGpuBootMs=600,gCgPgState=1,gIpCg=15;
struct IOBufferMemoryDescriptor {
    std::vector<uint8_t> b;
    static IOBufferMemoryDescriptor *withCapacity(uint32_t n, int) { auto *d=new IOBufferMemoryDescriptor; d->b.resize(n); return d; }
    uint64_t getLength() const { return b.size(); } void *getBytesNoCopy() { return b.data(); } void release() { delete this; }
};
struct Map { uint64_t phys; uint64_t getPhysicalAddress() const { return phys; } };
struct Pci {
    std::map<uint8_t,uint32_t> cfg{{0x10,0x0000000C},{0x14,0x7C},{0x18,0x1000000C},{0x1C,0x7C},{0x24,0xDC500000}}; bool master=false,memory=false;
    uint32_t configRead32(uint8_t r) { return cfg[r]; } void setBusMasterEnable(bool v) { master=v; } void setMemoryEnable(bool v) { memory=v; }
};
struct PhxBringup {
    Lock pmMutex,gpuMutex,smuMutex; Lock *pmLock=&pmMutex,*gpuLock=&gpuMutex,*smuLock=&smuMutex;
    IOBufferMemoryDescriptor *fwSnapBuf=nullptr;
    PhxFwImage fwImages[kPhxFwImages]{}; uint32_t fwImageAt[kPhxFwImages]{};
    uint32_t fwSnapCount=0,fwSnapUsed=0,fwSnapFlags=0; bool fwSnapReady=false,coldBootTried=false;
    Pci bus; Pci *pci=&bus; Map m0{0x7C00000000},m2{0x7C10000000},m5{0xDC500000}; Map *fbAper=&m0,*doorbellMap=&m2,*mmio=&m5;
    uint64_t fbAperPhys=0x7C00000000,fbMcBase=0x8000000000,fbPhys=0x480000000,fbSize=0x20000000;
    uint32_t hdpFlushDword=0x1fc00; std::map<uint32_t,uint32_t> regs{{PHX_MMMC_VM_FB_LOCATION_BASE,0x8000},{PHX_MMMC_VM_FB_LOCATION_TOP,0x801F},
        {PHX_MMMC_VM_FB_OFFSET,0x480},{PHX_NBIO_REMAP_HDP_MEM_FLUSH_CNTL,0x7f000}};
    uint32_t rreg(uint32_t r) { assert(bus.memory); return regs[r]; }
    struct GpuQueue { bool ready=true; } gq[2];
    bool cgPgSaved=true,ipCgSaved=true,irqCpSaved=true,smuUsed=true,sleepDrained=true,gpuAdopted=false,gpuLost=false,isSleeping=false,vmFaulted=false;
    uint64_t ringMc=0,gSeq=9,sleepRetired=0; int gfxRef=0,boots=0,clears=0; PhxBootStep result=PhxBootStep::Done; bool adopts=true;
    void clearRing() { assert(smuLock->held); clears++; ringMc=0; }
    void gfxOffDisallow() { gfxRef++; } void gfxOffAllow() { gfxRef--; }
    PhxBootStep bootGpu() { assert(!gpuLock->held && !smuLock->held); boots++; gpuAdopted|=adopts; return result; }
    bool hardwareUnmoved(); bool rebuildGpu(); IOReturn coldBoot(uint64_t out[2]);
    IOReturn fwSnap(uint32_t,uint32_t,uint32_t,uint32_t,const void *,uint32_t);
    void fill() {
        uint8_t data[64]; assert(!fwSnap(1,kPhxFwImages*64,0,0,nullptr,0));
        for (uint32_t i=0;i<kPhxFwImages;i++) {
            memset(data,(int)i+1,64);
            assert(!fwSnap(2,i ? i : kPhxFwToc,i*0x1000,64,nullptr,0));
            assert(!fwSnap(3,0,0,0,data,40) && fwSnap(4,0,0,0,nullptr,0)==kIOReturnBadArgument);
            if (i+1<kPhxFwImages) assert(fwSnap(2,5,0,64,nullptr,0)==kIOReturnBadArgument);   // the image before is not complete
            assert(fwSnap(3,0,0,0,data,25)==kIOReturnBadArgument && !fwSnap(3,0,0,0,data,24));
        }
        assert(!fwSnapReady && !fwSnap(4,PHX_BOOT_NO_SDMA,0,0,nullptr,0));
    }
};
'''
        for signature in ('bool PhxBringup::hardwareUnmoved()', 'bool PhxBringup::rebuildGpu()',
                          'IOReturn PhxBringup::fwSnap(uint32_t op', 'IOReturn PhxBringup::coldBoot(uint64_t out[2])'):
            code += method(SOURCE, signature) + '\n'
        code += r'''
int main() {
    {   // the copy: images in order, nothing out of bounds, usable only when complete
        PhxBringup p;
        assert(p.fwSnap(2,kPhxFwToc,0,64,nullptr,0)==kIOReturnNotReady && p.fwSnap(1,0,0,0,nullptr,0)==kIOReturnBadArgument);
        assert(p.fwSnap(1,PHX_FWSNAP_MAX+1,0,0,nullptr,0)==kIOReturnBadArgument);
        assert(!p.fwSnap(1,128,0,0,nullptr,0));
        assert(p.fwSnap(2,1,0,64,nullptr,0)==kIOReturnBadArgument && p.fwSnap(2,kPhxFwToc,4,64,nullptr,0)==kIOReturnBadArgument);
        assert(p.fwSnap(2,kPhxFwToc,0,132,nullptr,0)==kIOReturnBadArgument && p.fwSnap(2,kPhxFwToc,0,62,nullptr,0)==kIOReturnBadArgument);
        assert(p.fwSnap(4,0,0,0,nullptr,0)==kIOReturnBadArgument && p.fwSnap(9,0,0,0,nullptr,0)==kIOReturnBadArgument && !gFwSnapshot);
        p.fill();
        assert(p.fwSnapReady && gFwSnapshot && p.fwSnapFlags==PHX_BOOT_NO_SDMA && p.fwImageAt[17]==17*64 && p.fwImages[17].stageOff==0x11000);
        for (uint32_t i=0;i<kPhxFwImages*64;i++) assert(p.fwSnapBuf->b[i]==i/64+1);
        assert(p.fwSnap(2,1,0,64,nullptr,0)==kIOReturnNotReady);
        p.pmLock->held=true; assert(p.fwSnap(1,64,0,0,nullptr,0)==kIOReturnBusy && p.fwSnapReady); p.pmLock->held=false;
        assert(!p.fwSnap(1,64,0,0,nullptr,0) && !p.fwSnapReady && !gFwSnapshot);   // starting over makes the old one unusable
        p.fwSnapBuf->release();
    }
    {   // after a power loss
        PhxBringup p; p.fill(); assert(p.rebuildGpu() && p.boots==1 && p.clears==1);
        assert(!p.gq[0].ready && !p.gq[1].ready && !p.cgPgSaved && !p.ipCgSaved && !p.irqCpSaved && !p.smuUsed && !gCgPgState && !gIpCg);
        assert(p.bus.master && p.bus.memory && !p.gpuLock->held && !p.smuLock->held);
        for (int s=1;s<17;s++) { p.result=(PhxBootStep)s; assert(!p.rebuildGpu()); }
        p.boots=0; p.result=PhxBootStep::Done;
        p.sleepDrained=false; assert(!p.rebuildGpu()); p.sleepDrained=true;
        p.fwSnapReady=false; assert(!p.rebuildGpu()); p.fwSnapReady=true;
        // anything at another address: the GPU is not touched
        for (uint8_t r : {0x10,0x14,0x18,0x1C,0x24}) { p.bus.cfg[r]^=0x1000000; assert(!p.rebuildGpu()); p.bus.cfg[r]^=0x1000000; }
        for (uint32_t r : {PHX_MMMC_VM_FB_LOCATION_BASE,PHX_MMMC_VM_FB_LOCATION_TOP,PHX_MMMC_VM_FB_OFFSET,PHX_NBIO_REMAP_HDP_MEM_FLUSH_CNTL}) {
            p.regs[r]^=0x10; assert(!p.rebuildGpu()); p.regs[r]=~p.regs[r]; assert(!p.rebuildGpu()); p.regs[r]=~p.regs[r]^0x10; }
        assert(!p.boots && p.rebuildGpu() && p.boots==1);
        p.fwSnapBuf->release();
    }
    uint64_t out[2];
    {   // at an ordinary boot: once, and only on a GPU nobody has touched
        PhxBringup p; p.bus.memory=true; assert(p.coldBoot(out)==kIOReturnNotReady); p.fill();
        p.ringMc=1; assert(p.coldBoot(out)==kIOReturnExclusiveAccess); p.ringMc=0;
        p.gpuAdopted=true; assert(p.coldBoot(out)==kIOReturnExclusiveAccess); p.gpuAdopted=false;
        p.pmLock->held=true; assert(p.coldBoot(out)==kIOReturnBusy); p.pmLock->held=false;
        assert(!p.boots && !p.coldBoot(out) && out[0]==17 && out[1]==600 && p.boots==1 && !p.gpuLost && !p.gfxRef);
        assert(p.coldBoot(out)==kIOReturnExclusiveAccess && p.boots==1);
        p.fwSnapBuf->release();
    }
    for (bool half : {false,true}) {   // failed: with one queue adopted already, neither is used
        PhxBringup p; p.fill(); p.adopts=half; p.result=half ? PhxBootStep::GfxWork : PhxBootStep::LoadFirmware;
        assert(!p.coldBoot(out) && out[0]==(uint64_t)p.result && p.gpuLost==half && p.vmFaulted==half && !p.pmLock->held && !p.gfxRef);
        p.fwSnapBuf->release();
    }
}
'''
        self.run_code(code)

    def test_debug_entries_are_for_root_with_phxdebug(self):
        for name in ('doDbgFwSnap', 'doDbgGpuBoot'):
            body = method(SOURCE, 'IOReturn IOAccelPhxNativeClient::%s(' % name)
            order = [body.index(s) for s in ('debugEnabled()', '!privileged', 'kIOReturnBadArgument', 'return owner->')]
            self.assertEqual(order, sorted(order))


if __name__ == '__main__':
    unittest.main()
