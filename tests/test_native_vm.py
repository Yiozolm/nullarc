"""Exercise real GPUVM mapping and ioctl validation, including rollback failures."""
import pathlib
import subprocess
import tempfile
import unittest
from test_native_bo_lifetime import method

ROOT = pathlib.Path(__file__).resolve().parents[1]


class NativeVmTest(unittest.TestCase):
    def test_mapping_boundaries_and_partial_failure(self):
        source = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()
        code = r'''
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include "phxbringup/PhxRange.h"
#include "phxbringup/PhxNativeABI.h"
using IOReturn=int; using IOByteCount=uint64_t; using addr64_t=uint64_t; using SInt64=int64_t;
constexpr int kIOReturnSuccess=0, kIOReturnBadArgument=1, kIOReturnNotReady=2;
constexpr int kIOReturnVMError=3, kIOReturnNoMemory=4, kIOReturnNotFound=5;
constexpr int kIOReturnUnsupported=6, kIOReturnNoResources=7, kIOReturnBusy=8, kIOReturnTimeout=9;
constexpr int kIOMemoryMapperNone=0, kMaxMaps=1;
constexpr uint64_t kPtAddrMask=0x0000fffffffff000ull, kPteSysFlags=0x77, kPdePteBit=1ull<<54;
constexpr uint64_t kVaMask=(1ull<<48)-1;
volatile int gVmHuge=0, gAsyncRetire=0;
SInt64 gVmMapPages=0, gVmFragPages=0, gVmHuge2m=0, gVmMapUsLast=0, gVmMapUsTotal=0;
SInt64 gVaAsyncUnmaps=0, gBoSyncWaits=0, gAsyncPending=0;
uint64_t mach_absolute_time() { return 0; }
void absolutetime_to_nanoseconds(uint64_t a, uint64_t *n) { *n = a; }
void OSAddAtomic64(SInt64 v, SInt64 *p) { *p += v; }
void *IOMallocZero(size_t n) { return std::calloc(1, n); }
void IOFree(void *p, size_t) { std::free(p); }
struct Lock { bool held=false; };
void IOLockLock(Lock *l) { assert(!l->held); l->held=true; }
void IOLockUnlock(Lock *l) { assert(l->held); l->held=false; }
void flushLine(void *) {}
struct IOMemoryDescriptor {
    int failPage=-1, shortPage=-1;
    unsigned reads=0;
    uint64_t getLength() { return 8192; }
    addr64_t getPhysicalSegment(uint64_t off, IOByteCount *len, int) {
        reads++; *len=(off/4096==static_cast<uint64_t>(shortPage)) ? 2048 : 4096;
        return off/4096==static_cast<uint64_t>(failPage) ? 0 : 0x100000+off;
    }
};
struct PhxBringup {
    struct VmCtx { bool busy=true; unsigned hw=8; } vm[1];
    uint64_t ptes[2]{};
    int failPte=-1;
    unsigned tlbs=0;
    Lock mutex; Lock *gpuLock=&mutex;
    VmCtx *vmCtx(uint32_t h) { return h==1 && vm[0].busy ? vm : nullptr; }
    uint64_t *vmPde0(VmCtx &, uint64_t, bool) { return nullptr; }
    uint64_t *vmPte(VmCtx &, uint64_t va, bool allocate) {
        assert(gpuLock->held);
        unsigned index=(va-0x10000)/4096; assert(index<2);
        return allocate && index==static_cast<unsigned>(failPte) ? nullptr : ptes+index;
    }
    bool flushOk=true, healthy=true;
    bool vmHealthy() const { return healthy; }
    bool vmFlushTlb(unsigned) { assert(gpuLock->held); tlbs++; return flushOk; }
    void gfxOffDisallow() {}
    void gfxOffAllow() {}
    bool gpuReady() { return true; }
    uint64_t gpuRetired() { return 0; }
    IOReturn vmUnmap(uint32_t, uint64_t, uint64_t);
    IOReturn vmMap(uint32_t, uint64_t, IOMemoryDescriptor *, uint64_t, uint64_t);
};
struct IOExternalMethodArguments { void *structureInput; };
bool shape(IOExternalMethodArguments *, unsigned, unsigned, unsigned, unsigned) { return true; }
struct IOAccelPhxNativeClient {
    struct Bo { uint64_t size=8192; IOMemoryDescriptor *md; } bo;
    struct Map {
        bool used; uint32_t handle; uint64_t va,size,off; uint32_t flags;
    } maps[1]{};
    struct DeferredUnmap { DeferredUnmap *next; uint64_t retireSeq; uint64_t va, size; };
    static constexpr uint32_t kMaxDeferredUnmaps=512;
    PhxBringup *owner;
    unsigned vmid=1;
    uint64_t lastSeq=0;
    DeferredUnmap *defUnmapsHead=nullptr, *defUnmapsTail=nullptr;
    void *defBosHead=nullptr;
    uint32_t defUnmapCount=0;
    Bo *findBo(unsigned h) { return h==1 ? &bo : nullptr; }
    bool ensureVmid() { return true; }
    bool waitIdle() { return true; }
    bool waitForSeq(uint64_t) { return true; }
    bool drainDeferred(uint64_t) { return true; }
    IOReturn doGemVa(IOExternalMethodArguments *);
};
'''
        code += method(source, 'static bool vaCanonical(')
        code += method(source, 'IOReturn PhxBringup::vmMap(')
        code += method(source, 'IOReturn PhxBringup::vmUnmap(')
        code += method(source, 'IOReturn IOAccelPhxNativeClient::doGemVa(')
        code += r'''
int main() {
    assert(phxRangeFits(0,8192,8192) && phxRangeFits(8192,0,8192));
    assert(!phxRangeFits(~0ull-4095,8192,8192));
    assert(!phxRangeFits(8192,~0ull-4095,8192));
    PhxBringup owner;
    IOMemoryDescriptor md;
    md.failPage=1;
    assert(owner.vmMap(1,0x10000,&md,0,8192)==kIOReturnVMError);
    assert(!owner.ptes[0] && !owner.ptes[1] && owner.tlbs==1);
    md.failPage=-1; owner.failPte=1;
    assert(owner.vmMap(1,0x10000,&md,0,8192)==kIOReturnNoMemory);
    assert(!owner.ptes[0] && !owner.ptes[1] && owner.tlbs==2);
    owner.failPte=-1; md.shortPage=1;
    assert(owner.vmMap(1,0x10000,&md,0,8192)==kIOReturnVMError);
    assert(!owner.ptes[0] && !owner.ptes[1]);
    md.shortPage=-1;
    unsigned reads=md.reads;
    assert(owner.vmMap(1,0x10000,&md,~0ull-4095,8192)==kIOReturnBadArgument);
    assert(owner.vmMap(1,0x10000,&md,0,0)==kIOReturnBadArgument);
    assert(owner.vmMap(1,0x10001,&md,0,4096)==kIOReturnBadArgument);
    assert(md.reads==reads);
    IOAccelPhxNativeClient client; client.owner=&owner; client.bo.md=&md;
    phxn_gem_va input{}; input.handle=1; input.operation=PHX_AMDGPU_VA_OP_MAP;
    input.va_address=0x10000; input.offset_in_bo=8192; input.map_size=~0ull-4095;
    IOExternalMethodArguments args{&input};
    assert(client.doGemVa(&args)==kIOReturnBadArgument && !client.maps[0].used);
    input.offset_in_bo=~0ull-4095; input.map_size=8192;
    assert(client.doGemVa(&args)==kIOReturnBadArgument && !client.maps[0].used);
    input.offset_in_bo=0; input.map_size=8192;
    md.failPage=1;
    assert(client.doGemVa(&args)==kIOReturnVMError && !client.maps[0].used);
    assert(!owner.ptes[0] && !owner.ptes[1]);
    md.failPage=-1;
    assert(client.doGemVa(&args)==0 && client.maps[0].used);
    assert(owner.ptes[0] && owner.ptes[1] && !owner.gpuLock->held);
    input.operation=PHX_AMDGPU_VA_OP_UNMAP;
    owner.flushOk=false;
    assert(client.doGemVa(&args)==kIOReturnTimeout && client.maps[0].used);
    owner.flushOk=true;
    assert(client.doGemVa(&args)==0 && !client.maps[0].used);
    input.operation=PHX_AMDGPU_VA_OP_MAP;
    owner.flushOk=false;
    assert(client.doGemVa(&args)==kIOReturnTimeout && client.maps[0].used);
    owner.healthy=false;
    reads=md.reads;
    assert(owner.vmMap(1,0x10000,&md,0,8192)==kIOReturnNotReady && md.reads==reads);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-fsanitize=address,undefined', '-I' + str(ROOT / 'src'),
                            str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)

    def test_tlb_ack_timeout_and_unavailable_mmio(self):
        source = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()
        code = r'''
#include <cassert>
#include <cstdint>
constexpr uint32_t kRegInvEng17Req=1, kRegInvEng17Ack=2;
unsigned delays=0;
void IODelay(unsigned) { delays++; }
template<class... T> void IOLog(const char *,T...) {}
struct PhxBringup {
    bool vmFaulted=false;
    unsigned reads=0, successAfter=0;
    uint32_t reply=1u<<8, request=0;
    void wreg(uint32_t reg, uint32_t value) { assert(reg==1); request=value; }
    uint32_t rreg(uint32_t reg) { assert(reg==2); return reads++ >= successAfter ? reply : 0; }
    bool vmFlushTlb(uint32_t);
};
'''
        code += method(source, 'bool PhxBringup::vmFlushTlb(')
        code += r'''
int main() {
    PhxBringup owner;
    assert(owner.vmFlushTlb(8) && !owner.vmFaulted && !delays);
    assert(owner.request==(0x00F80000u|(1u<<8)|1u));
    owner.reads=0; owner.successAfter=3;
    assert(owner.vmFlushTlb(8) && !owner.vmFaulted && delays==3);
    owner.reads=0; owner.successAfter=1001; delays=0;
    assert(!owner.vmFlushTlb(8) && owner.vmFaulted && delays==1000);
    owner.vmFaulted=false; owner.successAfter=0; owner.reply=~0u; delays=0;
    assert(!owner.vmFlushTlb(8) && owner.vmFaulted && delays==1000);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)

    def test_vm_batching_clflush_dedup_frag_and_huge_2m(self):
        source = (ROOT / 'src/phxbringup/PhxBringup.cpp').read_text()
        code = r'''
#include <cassert>
#include <cstdint>
#include "phxbringup/PhxRange.h"
using IOReturn=int; using IOByteCount=uint64_t; using addr64_t=uint64_t; using SInt64=int64_t;
constexpr int kIOReturnSuccess=0, kIOReturnBadArgument=1, kIOReturnNotReady=2;
constexpr int kIOReturnVMError=3, kIOReturnNoMemory=4, kIOReturnTimeout=9;
constexpr int kIOMemoryMapperNone=0;
constexpr uint64_t kPtAddrMask=0x0000fffffffff000ull, kPteSysFlags=0x77ull|(4ull<<48), kPdePteBit=1ull<<54;
volatile int gVmHuge=0;
SInt64 gVmMapPages=0, gVmFragPages=0, gVmHuge2m=0, gVmMapUsLast=0, gVmMapUsTotal=0;
uint64_t mach_absolute_time() { return 0; }
void absolutetime_to_nanoseconds(uint64_t a, uint64_t *n) { *n = a; }
void OSAddAtomic64(SInt64 v, SInt64 *p) { *p += v; }
struct Lock { bool held=false; };
void IOLockLock(Lock *l) { assert(!l->held); l->held=true; }
void IOLockUnlock(Lock *l) { assert(l->held); l->held=false; }
unsigned flushes=0;
void flushLine(void *) { flushes++; }
struct IOMemoryDescriptor {
    uint64_t total=4ull<<20, segSize=64ull<<10, basePa=0x2000000ull;
    uint64_t failAt=~0ull;
    unsigned reads=0;
    uint64_t getLength() { return total; }
    addr64_t getPhysicalSegment(uint64_t off, IOByteCount *len, int) {
        reads++;
        if (off >= failAt) { *len = 0; return 0; }
        *len = segSize;
        return basePa + off;
    }
};
struct PhxBringup {
    struct VmCtx { bool busy=true; unsigned hw=8; } vm[1];
    alignas(4096) uint64_t pde0[4]{};
    alignas(4096) uint64_t ptb[4][512]{};
    unsigned pteWalks=0, tlbs=0;
    Lock mutex; Lock *gpuLock=&mutex;
    VmCtx *vmCtx(uint32_t h) { return h==1 ? vm : nullptr; }
    uint64_t *vmPde0(VmCtx &, uint64_t va, bool) { return &pde0[(va >> 21) & 3]; }
    uint64_t *vmPte(VmCtx &, uint64_t va, bool) {
        pteWalks++;
        uint32_t d = static_cast<uint32_t>((va >> 21) & 3);
        if (pde0[d] & kPdePteBit) return nullptr;
        return &ptb[d][(va >> 12) & 511];
    }
    bool vmHealthy() const { return true; }
    bool vmFlushTlb(unsigned) { tlbs++; return true; }
    void gfxOffDisallow() {}
    void gfxOffAllow() {}
    IOReturn vmUnmap(uint32_t, uint64_t, uint64_t);
    IOReturn vmMap(uint32_t, uint64_t, IOMemoryDescriptor *, uint64_t, uint64_t);
};
'''
        code += method(source, 'IOReturn PhxBringup::vmMap(')
        code += method(source, 'IOReturn PhxBringup::vmUnmap(')
        code += r'''
int main() {
    PhxBringup owner;
    IOMemoryDescriptor md;

    // 1. Mode 0: 64 KiB contiguous -> 1 getPhysicalSegment, 1 vmPte walk, 2 clflushes (128B / 64B).
    gVmHuge = 0; flushes = 0;
    assert(owner.vmMap(1, 0x200000, &md, 0, 64<<10) == kIOReturnSuccess);
    assert(md.reads == 1 && owner.pteWalks == 1 && flushes == 2);
    for (int i = 0; i < 16; i++)
        assert(owner.ptb[1][i] == ((0x2000000ull + i*4096ull) | kPteSysFlags));
    flushes = 0; owner.pteWalks = 0;
    assert(owner.vmUnmap(1, 0x200000, 64<<10) == kIOReturnSuccess);
    assert(owner.pteWalks == 1 && flushes == 2 && owner.ptb[1][0] == 0 && owner.ptb[1][15] == 0);

    // 2. Mode 1: 64 KiB aligned contiguous -> AMDGPU_PTE_FRAG(4) = 0x200 on all 16 PTEs.
    gVmHuge = 1; gVmFragPages = 0; md.reads = 0; owner.pteWalks = 0; flushes = 0;
    assert(owner.vmMap(1, 0x200000, &md, 0, 64<<10) == kIOReturnSuccess);
    assert(md.reads == 1 && owner.pteWalks == 1 && flushes == 2 && gVmFragPages == 16);
    for (int i = 0; i < 16; i++)
        assert(owner.ptb[1][i] == ((0x2000000ull + i*4096ull) | kPteSysFlags | (4ull << 7)));
    assert(owner.vmUnmap(1, 0x200000, 64<<10) == kIOReturnSuccess);

    // 3. Mode 2: 2 MiB aligned contiguous -> PDB0 AMDGPU_PDE_PTE | FRAG(9), 0 PTB walks, 1 clflush!
    gVmHuge = 2; gVmHuge2m = 0; md.segSize = 2ull<<20; md.reads = 0; owner.pteWalks = 0; flushes = 0;
    assert(owner.vmMap(1, 0x400000, &md, 0, 2ull<<20) == kIOReturnSuccess);
    assert(md.reads == 1 && owner.pteWalks == 0 && flushes == 1 && gVmHuge2m == 1);
    assert(owner.pde0[2] == (0x2000000ull | kPteSysFlags | kPdePteBit | (9ull << 7)));
    flushes = 0;
    assert(owner.vmUnmap(1, 0x400000, 2ull<<20) == kIOReturnSuccess);
    assert(owner.pde0[2] == 0 && flushes == 1 && owner.pteWalks == 0);

    // 4. Mode 2 rollback: first 2 MiB huge succeeds, second segment fails -> pde0 cleanly rolled back!
    md.failAt = 2ull<<20; md.reads = 0;
    assert(owner.vmMap(1, 0x400000, &md, 0, 4ull<<20) == kIOReturnVMError);
    assert(owner.pde0[2] == 0 && owner.pde0[3] == 0);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp)
            (path / 'test.cpp').write_text(code)
            subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-fsanitize=address,undefined', '-I' + str(ROOT / 'src'),
                            str(path / 'test.cpp'), '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
