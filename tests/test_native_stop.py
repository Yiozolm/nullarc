"""Run production lifecycle/stop methods with real read/write lock concurrency."""
import pathlib
import subprocess
import tempfile
import unittest

from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]


class NativeStopTest(unittest.TestCase):
    def test_stop_waits_for_calls_and_preserves_dma_resources(self):
        source = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()
        code = r'''
#include <cassert>
#include <atomic>
#include <cstdint>
#include <shared_mutex>
#include <thread>
struct IORWLock { std::shared_mutex mutex; std::atomic<bool> writerWaiting{false}; };
thread_local bool writer=false;
void IORWLockRead(IORWLock *l) { l->mutex.lock_shared(); }
void IORWLockWrite(IORWLock *l) { l->writerWaiting=true; l->mutex.lock(); writer=true; }
void IORWLockUnlock(IORWLock *l) {
    if (writer) { writer=false; l->mutex.unlock(); } else l->mutex.unlock_shared();
}
unsigned lockFrees=0;
struct Lock {};
void IOLockLock(Lock *) {}
void IOLockUnlock(Lock *) {}
void IOLockWakeup(Lock *, void *, bool) {}
void IOLockFree(Lock *) { lockFrees++; }
unsigned cancelCalls=0, callFrees=0;
void thread_call_cancel_wait(void *) { cancelCalls++; }
void thread_call_free(void *) { callFrees++; }
int gSysctlUp=0;
int gGfxOffEnable=0;
volatile int gFenceIrq=0;
struct PhxBringup;
PhxBringup *gPhxBringup=nullptr;
int sysctl__debug_phxbos_flush, sysctl__debug_phxbos_flush_bytes;
int sysctl__debug_phx_hang_ms, sysctl__debug_phx_hang_kills, sysctl__debug_phx_hang_ticks;
int sysctl__debug_phx_gfxoff, sysctl__debug_phx_gfxoff_delay_ms, sysctl__debug_phx_gfxoff_active;
int sysctl__debug_phx_gfxoff_entries, sysctl__debug_phx_gfxoff_exits, sysctl__debug_phx_cgpg;
int sysctl__debug_phx_ip_cg, sysctl__debug_phx_gfxoff_drain_us, sysctl__debug_phx_gfxoff_drain_arms;
int sysctl__debug_phx_gfxoff_us, sysctl__debug_phx_gfxoff_exit_us, sysctl__debug_phx_gfxoff_exit_us_max;
int sysctl__debug_phx_irq_eop_lost;
int sysctl__debug_phx_wait_spin_us, sysctl__debug_phx_fence_irq, sysctl__debug_phx_irq_state;
int sysctl__debug_phx_pm_cycle, sysctl__debug_phx_pm_state;
int sysctl__debug_phx_fw_snapshot, sysctl__debug_phx_gpu_boot_step, sysctl__debug_phx_gpu_boot_ms, sysctl__debug_phx_gpu_rebuilds;
int sysctl__debug_phx_irq_count, sysctl__debug_phx_irq_wakeups, sysctl__debug_phx_irq_polls;
int sysctl__debug_phx_irq_overflows, sysctl__debug_phx_irq_last_wptr;
int sysctl__debug_phx_async_retire, sysctl__debug_phx_vm_huge;
int sysctl__debug_phx_bo_async_freed, sysctl__debug_phx_va_async_unmaps;
int sysctl__debug_phx_bo_sync_waits, sysctl__debug_phx_async_pending;
int sysctl__debug_phx_vm_map_pages, sysctl__debug_phx_vm_frag_pages;
int sysctl__debug_phx_vm_huge_2m, sysctl__debug_phx_vm_map_us, sysctl__debug_phx_vm_map_us_total;
void sysctl_unregister_oid(int *) {}
template<class... T> void IOLog(const char *, T...) {}
struct IOService { unsigned superStops=0; void stop(IOService *) { superStops++; } };
struct Resource { unsigned releases=0; void release() { releases++; } };
struct IrqSrc : Resource { void disable() {} };
struct IrqWorkLoop : Resource { void removeEventSource(IrqSrc *) {} };
using IOBufferMemoryDescriptor=Resource;
struct PhxBringup : IOService {
    IORWLock lifecycle; IORWLock *lifecycleLock=&lifecycle;
    bool stopped=false;
    bool isStopped() const { return __atomic_load_n(&stopped,__ATOMIC_ACQUIRE); }
    Lock gpuMutex, smuMutex; Lock *gpuLock=&gpuMutex, *smuLock=&smuMutex;
    Lock *gfxOffLock=nullptr, *waitLock=nullptr, *pmLock=nullptr;
    uint32_t waitGen=0;
    IrqSrc *irqSrc=nullptr;
    IrqWorkLoop *irqWorkLoop=nullptr;
    Resource resource;
    Resource *fbAper=&resource, *sysBuf=nullptr, *doorbellMap=&resource;
    Resource *mmio=&resource, *pci=&resource;
    struct Queue { bool ready=false; } gq[2];
    struct VmCtx { Resource *chunk[1]{}; } vm[1];
    struct HwVmid { unsigned ctx=0; } hwv[1];
    void *hangCall=this, *gfxOffCall=nullptr;
    bool hangStop=false;
    unsigned retains=0, clears=0, pmStops=0;
    void retain() { retains++; }
    void openGate() { assert(isStopped()); }   // calls held for a sleep must find the driver stopped
    void clearRing() { clears++; }
    // GC registers only after GFXOFF is held off for good, and the gates go back while the registers are still mapped
    unsigned awake=0, gatesOff=0;
    void gfxOffDisallow() { awake++; }
    void ihDisableLocked() { assert(awake==1 && !gatesOff); }
    void ipCgOffLocked() { gatesOff++; assert(gpuLock && mmio && awake==1); }
    // before anything setPowerState() uses is freed, and outside lifecycleLock
    void PMstop() { pmStops++; assert(gpuLock && mmio && !writer); }
    bool beginAccess();
    void endAccess();
    void stop(IOService *);
};
'''
        for signature in ('bool PhxBringup::beginAccess()',
                          'void PhxBringup::endAccess()',
                          'void PhxBringup::stop(IOService *provider)'):
            code += method(source, signature)
        code += r'''
int main() {
    PhxBringup active;
    active.gq[0].ready=true; active.vm[0].chunk[0]=&active.resource;
    assert(active.beginAccess());
    std::thread stopper([&] { active.stop(nullptr); });
    while (!active.lifecycle.writerWaiting) std::this_thread::yield();
    assert(!active.isStopped() && !active.resource.releases && !active.retains);
    active.endAccess();
    stopper.join();
    assert(active.isStopped() && !active.beginAccess());
    assert(active.retains==1 && !active.resource.releases && !lockFrees);
    assert(active.fbAper && active.mmio && active.gpuLock && active.vm[0].chunk[0]);
    assert(!active.hangCall && active.hangStop && active.superStops==1);
    assert(cancelCalls==1 && callFrees==1 && active.pmStops==1 && active.gatesOff==1);
    active.stop(nullptr);
    assert(active.retains==1 && active.superStops==1);
    PhxBringup debug;
    debug.sysBuf=&debug.resource;
    debug.stop(nullptr);
    assert(debug.retains==1 && !debug.resource.releases && debug.sysBuf);
    PhxBringup idle;
    idle.vm[0].chunk[0]=&idle.resource;
    Lock pmMutex; idle.pmLock=&pmMutex;
    idle.stop(nullptr);
    assert(!idle.retains && idle.resource.releases==5 && lockFrees==3 && idle.pmStops==1);
    assert(!idle.fbAper && !idle.mmio && !idle.gpuLock && !idle.pmLock);
    assert(!idle.beginAccess() && idle.superStops==1);
    PhxBringup allocationFailure;
    allocationFailure.lifecycleLock=nullptr;
    assert(!allocationFailure.beginAccess());
    allocationFailure.stop(nullptr);
    assert(allocationFailure.superStops==1);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-pthread', str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
