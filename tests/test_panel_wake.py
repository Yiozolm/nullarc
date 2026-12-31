"""Runs PhxFB's own display power and wake code on a fake display engine: after a sleep that cut the power the panel must
get its 120 Hz back before it lights up, and any other sleep must leave it alone."""
import pathlib
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]

FAKE = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
using IOReturn=int; using SInt32=int32_t;
constexpr int kIOReturnSuccess=0,kIOReturnNotReady=1,kIOReturnBusy=2,kIOReturnUnsupported=3,kIOReturnIOError=4,kIOPMAckImplied=0;
constexpr int kIOFBNotifyDidPowerOn=1,kIOFBNotifyWillPowerOff=2;
std::vector<std::string> events;
void say(const std::string &s) { events.push_back(s); }
std::string all() { std::string s; for (auto &e : events) s+=(s.empty() ? "" : " ")+e; events.clear(); return s; }
template<class... T> void PFBLOG(const char *, T...) {}
struct Lock { int rank; bool held=false; };
int deepest=0;   // power (1) -> zero-copy (2) -> DRR (3), never the other way round
void IOLockLock(Lock *l) { assert(!l->held && l->rank>deepest); l->held=true; deepest=l->rank; }
void IOLockUnlock(Lock *l, int under) { assert(l->held); l->held=false; deepest=under; }
uint64_t now=0;
uint64_t mach_absolute_time() { return now; }
void absolutetime_to_nanoseconds(uint64_t a, uint64_t *n) { *n=a; }
void IOSleep(unsigned ms) { now+=ms*1000000ull; }
void OSIncrementAtomic(volatile SInt32 *p) { ++*p; }
void thread_call_cancel(void *) {}
int gPhxZcMode=0,gZcState=0,gPhxBacklightDark=0,gDrrEnable=1,gDrrDcnPg=1,gDrrBoostHz=0,gPanelStep=0,gPanelMs=0,gPanelRestores=0;
constexpr uint32_t kBlMax=65535;

// the display engine: what the mode switch, the power gating and the panel leave behind
std::vector<uint32_t> regs(0x16300);
bool dead=false, failEnter=false; uint8_t sink107=0; uint64_t shown=0; uint32_t lamp=0;
constexpr uint64_t kHome=0x8000000000;
void firmware() {
    regs.assign(regs.size(),0);
    regs[0x4f8b]=0xFFFFFF00; regs[0x141]=338688000; sink107=0x10; shown=kHome; lamp=40000;
}
namespace phx {
enum class EdpStep : int32_t { Done, NotFirmwareMode, Aux, Dispclk, SinkDsc, PpsPacket, NoFrames };
struct EdpDsc120 {
    static constexpr uint32_t kRegs=0x16300;
    bool can=false;
    template<class Io> static bool isOn(Io &io) { return io.rd(0x4f8b)==0xFF100001 && io.rd(0x141)==423360000; }
    bool canLeave() const { return can; }
    template<class Io> EdpStep enter(Io &io) {
        assert(deepest==3 && !gPhxZcMode);
        if (isOn(io)) { say("enter-refused"); return EdpStep::NotFirmwareMode; }
        say("enter"); can=!failEnter;
        if (failEnter) return EdpStep::NoFrames;
        regs[0x4f8b]=0xFF100001; regs[0x141]=423360000; regs[0x3550]=0;
        return EdpStep::Done;
    }
    template<class Io> void leave(Io &) { assert(can && deepest==3); say("leave"); can=false; firmware(); }
};
}
struct IOMemoryMap { uint64_t getLength() { return regs.size()*4; } uintptr_t getVirtualAddress() {
    static std::vector<uint32_t> off(0x16300,0xFFFFFFFF); return (uintptr_t)(dead ? off : regs).data(); } };
using IOSelect=uint32_t; constexpr IOSelect kIOWindowServerActiveAttribute=1,kIOPowerAttribute=2;
struct IOService {}; struct IOFramebuffer { static IOReturn setAttribute(IOSelect, uintptr_t) { return 0; } }; struct Nub { template<class T> void setProperty(const char *, T) {} };
struct Panel {
    Lock power{1}, zc{2}, drr{3}; Lock *fPowerLock=&power, *fZcLock=&zc, *fDrrLock=&drr;
    void IOLockUnlock(Lock *l) { ::IOLockUnlock(l, l==&zc && power.held ? 1 : l==&drr ? (zc.held ? 2 : power.held ? 1 : 0) : 0); }
    IOMemoryMap map; IOMemoryMap *fMmio=&map; Nub nub; Nub *fBacklight=&nub; void *fZcRevertCall=nullptr;
    phx::EdpDsc120 fEdp;
    @MODE@
    bool fPmSlept=false, fBlDark=false, fZcFlipped=false, fZcHwReady=false, fZcSavedOrig=false, fZcResumeOnWake=false, fBoostSaved=false;
    bool fZcPipeAptInit[2]{}, fMsaIgnoreSet=false, fSysSlept=false; int pagingState=1; uint8_t fOrigDpcd107=0;
    uint32_t fBlSaved=kBlMax; uint64_t fVblNext=0, fZcFbMcBase=0;
    struct EdpIo { Panel &fb; volatile uint32_t *r; uint32_t rd(uint32_t a) { return r[a]; } };
    int auxXfer(int cmd, uint32_t a, uint8_t *b, unsigned) {
        assert(drr.held && a==0x107);
        if (cmd==9) { *b=sink107; return 1; }
        say("msa"); sink107=*b; return 0;
    }
    void waitForGpu() { assert(deepest==1); say("gpu"); }
    void zcReleaseAllSlotsLocked() { assert(zc.held); }
    bool zcReadBringupLayoutLocked() { fZcFbMcBase=kHome; return true; }
    uint64_t zcReadEarliestInuse(volatile uint32_t *, int) { return shown; }
    void zcReturnHomeLocked(bool) { assert(zc.held); if (fZcFlipped) { say("home"); shown=kHome; } fZcFlipped=false; }
    IOReturn recalibrateBase() { assert(deepest==1); say("measure"); return 0; }
    IOReturn setDcnUnusedPg(bool on) { assert(deepest==1); say(on ? "gate" : "ungate"); regs[0x3550]=on ? 2u<<30 : 0; gDrrDcnPg=on; return 0; }
    void drrApplyTargetLocked(uint32_t, bool) { assert(drr.held); }
    uint32_t drrIdleTargetMilliHz() { return 48000; } uint32_t drrActiveTargetMilliHz() { return 120000; }
    bool backlightRead(uint32_t *l) { *l=lamp; return true; }
    bool backlightWrite(uint32_t l) { if (dead) return false; if (l!=lamp) say(l ? "lit" : "dark"); lamp=l; return true; }
    void trace(const char *, uint32_t, uint64_t) {} void kickVblTimer(bool) {} void familyDidWake() {} void handleEvent(int) {}
    @METHODS@
};
Panel *boot(bool on120) {   // as the boot script leaves it
    firmware(); events.clear(); dead=failEnter=false; gDrrDcnPg=1; gDrrEnable=1; gPhxZcMode=0; gPanelRestores=0; deepest=0;
    auto *p=new Panel;
    if (on120) assert(!p->setDsc120(true) && all()=="enter gate measure msa" && gPanelStep==0);
    else { p->fPmSlept=false; IOLockLock(p->fPowerLock); p->setDcnUnusedPg(true); p->IOLockUnlock(p->fPowerLock);
           IOLockLock(p->fDrrLock); p->msaIgnoreLocked(); p->IOLockUnlock(p->fDrrLock); all(); }
    gPhxZcMode=3; lamp=30000;
    return p;
}
int main() {
    // S4 on 120 Hz: dark until the mode is back, then zero-copy and the brightness from before
    Panel *p=boot(true);
    p->displayPower(false); assert(all()=="dark" && p->fBlDark && !gPhxZcMode);
    p->setPowerState(0,nullptr); assert(all().empty() && p->fSleepMode.dsc120);
    firmware(); p->setPowerState(1,nullptr);
    assert(all()=="gpu dark enter gate msa lit" && gPanelRestores==1 && !p->fPmSlept && !p->fBlDark && gPhxZcMode==3 && lamp==30000);
    assert(p->panelIsDsc120() && (sink107&0x80));
    // and once more in the same boot
    p->setPowerState(0,nullptr); assert(all()=="dark");
    firmware(); p->setPowerState(1,nullptr); assert(all()=="gpu dark enter gate msa lit" && gPanelRestores==2);
    // a sleep that was given up
    p->setPowerState(0,nullptr); all(); p->setPowerState(1,nullptr); assert(all()=="lit" && gPanelRestores==2 && lamp==30000);
    // display sleep alone never looks at the mode
    p->displayPower(false); firmware(); all(); p->displayPower(true); all(); assert(!gPhxBacklightDark && gPanelRestores==2); delete p;

    // the display turned on before the display engine answers: put right when the power is really back
    p=boot(true); p->setPowerState(0,nullptr); all(); dead=true; p->displayPower(true); assert(!p->fBlDark && all().empty());
    dead=false; firmware(); p->setPowerState(1,nullptr);
    assert(all()=="dark gpu enter gate msa lit" && gPanelRestores==1 && lamp==30000 && gPhxZcMode==3); delete p;
    // and turned on early when it does
    p=boot(true); p->setPowerState(0,nullptr); all(); firmware(); p->displayPower(true);
    assert(all()=="gpu dark enter gate msa lit"); p->setPowerState(1,nullptr); assert(all().empty() && gPanelRestores==1); delete p;

    // the family's attribute instead of, or next to, the power state; the second call finds the engine off or everything done
    p=boot(true); p->setAttribute(kIOPowerAttribute,0); assert(all()=="dark"); dead=true; p->setPowerState(0,nullptr);
    assert(p->fSleepMode.dsc120); p->setAttribute(kIOPowerAttribute,1); assert(all().empty() && p->fPmSlept);
    dead=false; firmware(); p->setPowerState(1,nullptr); assert(all()=="dark gpu enter gate msa lit" && gPanelRestores==1 && !p->fPmSlept);
    p->setAttribute(kIOPowerAttribute,1); assert(all().empty());
    p->setAttribute(kIOPowerAttribute,0); firmware(); all(); p->setAttribute(kIOPowerAttribute,1);
    assert(all()=="gpu dark enter gate msa lit" && gPanelRestores==2); delete p;

    // the switch fails: a picture at 48 Hz, measured again
    p=boot(true); p->setPowerState(0,nullptr); all(); firmware(); failEnter=true; p->setPowerState(1,nullptr);
    assert(all()=="gpu dark enter measure gate msa lit" && !gPanelRestores && gPanelStep==6 && !p->fBlDark && gPhxZcMode==3); delete p;
    // the firmware shows another surface
    p=boot(true); p->setPowerState(0,nullptr); all(); firmware(); shown=0x8001000000; p->setPowerState(1,nullptr);
    assert(all()=="gpu dark home enter gate msa lit" && shown==kHome && !p->fZcFlipped); delete p;

    // S4 on the firmware's 48 Hz: no switch, only what else the driver had set
    p=boot(false); p->setPowerState(0,nullptr); all(); firmware(); p->setPowerState(1,nullptr);
    assert(all()=="gpu dark gate msa lit" && !gPanelRestores && !p->panelIsDsc120()); delete p;
    // the tool had switched, not this driver: S4 is the same, the test and the way back are not offered
    p=boot(false); regs[0x4f8b]=0xFF100001; regs[0x141]=423360000;
    assert(p->wakeTest()==kIOReturnBusy); gPhxZcMode=0; assert(p->setDsc120(false)==kIOReturnUnsupported);
    p->setPowerState(0,nullptr); all(); firmware(); p->setPowerState(1,nullptr);
    assert(all()=="gpu dark enter gate msa lit" && gPanelRestores==1);

    // debug.phxfb_wake_test
    assert(!p->wakeTest() && all()=="dark leave gpu dark enter gate msa lit" && gPanelRestores==2 && !p->fPmSlept && !p->fBlDark);
    failEnter=true; assert(p->wakeTest()==kIOReturnIOError && !p->fBlDark && !p->fPmSlept); failEnter=false; all();
    assert(!p->panelIsDsc120()); delete p;

    // debug.phxfb_dsc120
    p=boot(true); assert(!p->setDsc120(true) && all().empty());
    assert(p->setDsc120(false)==kIOReturnBusy && all().empty());          // zero-copy is on
    gPhxZcMode=0; assert(!p->setDsc120(false) && all()=="leave gate measure msa" && !p->panelIsDsc120());
    failEnter=true; assert(p->setDsc120(true)==kIOReturnIOError && all()=="enter gate measure msa"); failEnter=false;
    p->displayPower(false); assert(p->setDsc120(true)==kIOReturnBusy);    // dark
    assert(!deepest); delete p;
}
'''


class PanelWakeTest(unittest.TestCase):
    def test_display_power_and_wake(self):
        source = (ROOT / 'src/phxaccel/accel/phxfb.cpp').read_text()
        start = source.index('struct PanelMode {')
        mode = source[start:source.index('} fSleepMode = {};', start)] + '} fSleepMode = {};'
        methods = '\n'.join(method(source, s) for s in (
            'bool panelReady() const', 'PanelMode panelMode()', 'IOReturn switchPanel(bool on)', 'void resyncAfterSleep()',
            'bool panelIsDsc120()', 'IOReturn setDsc120(bool on)', 'IOReturn wakeTest()', 'void msaIgnoreLocked()',
            'void displayPower(bool on)', 'void systemPower(bool on)', 'void displayPowerLocked(bool on)',
            'IOReturn setPowerState(unsigned long ordinal, IOService *)', 'IOReturn setAttribute(IOSelect attribute, uintptr_t value)'))
        code = FAKE.replace('@MODE@', mode).replace('@METHODS@', methods.replace(' override {', ' {'))
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', '-fsanitize=address,undefined',
                            str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
