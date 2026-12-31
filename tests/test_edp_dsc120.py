"""The kernel's switch of the Redmi Book Pro 15 2023 panel to 120 Hz (phx_edp_dsc120.h) must write what the tool wrote that
has done it at every boot, redmibook-edp-dsc120, and its way back must be the tool's too.

edp_dsc120_trace.txt holds the tool's writes on the fake registers below. To record it again:
    python3 tests/test_edp_dsc120.py --record /usr/local/libexec/redmibook-edp-dsc120"""
import importlib.machinery
import importlib.util
import pathlib
import subprocess
import sys
import tempfile
import types
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
TRACE = ROOT / 'tests/edp_dsc120_trace.txt'
# what the firmware leaves, where the driver looks at it first; every other register starts with a value of its own
FIRMWARE = {0x4F8B: 0xFFFFFF00, 0x5001: 1, 0x4FEA: 3359, 0x4FEF: 2099, 0x3AA9: 0, 0x3AAA: 2000 << 16 | 3200, 0x141: 338688000,
            0x142: 600000000, 0x1629B: 1, 0x4FF0: 0, 0x4FF1: 0, 0x4FF3: 0, 0x3555: 0, 0x5613: 0, 0x55CC: 1, 0x5551: 1,
            0x397B: 3, 0x397C: 0}
FIRMWARE.update({d: 0x100 for d in (0x3544, 0x3546, 0x3549, 0x354B, 0x354D, 0x354F)})


def initial(reg):
    return FIRMWARE.get(reg, reg * 2654435761 & 0xFFFFFFFF)


class FakePanel:
    """The registers as the tool sees them, with the few that answer. The C++ side below does the same."""
    def __init__(self):
        self.regs, self.vpg, self.dpcd, self.writes = {}, {}, {0x160: 0, 0x107: 0x10}, []

    def rreg(self, reg):
        v = self.regs.get(reg, initial(reg))
        if reg == 0x55CC:                                                  # the stream's state follows its enable
            return v & ~(1 << 16) | (v & 1) << 16
        if reg == 0x5551:                                                  # reset done follows reset
            return v & ~(1 << 20) | (v >> 1 & 1) << 20
        if reg - 1 in (0x3544, 0x3546, 0x3549, 0x354B, 0x354D, 0x354F):    # power state follows the gate
            return 2 << 30 if self.rreg(reg - 1) & 0x100 else 0
        if reg == 0x5529:
            index = self.regs[0x5528]
            self.regs[0x5528] = index + 1
            return self.vpg.get(index, 0)
        return v

    def wreg(self, reg, val):
        self.writes.append('W %x %x' % (reg, val))
        if reg == 0x5529:
            self.vpg[self.regs[0x5528]] = val
            self.regs[0x5528] += 1
            return
        self.regs[reg] = val
        if reg == 0x16283:
            self.regs[0x1629B] = 1


def record(tool, persist):
    """Runs the tool's own main() on the fake registers."""
    loader = importlib.machinery.SourceFileLoader('edp_dsc120_tool', str(tool))
    module = importlib.util.module_from_spec(importlib.util.spec_from_loader(loader.name, loader))
    loader.exec_module(module)
    panel = FakePanel()

    class Fake(module.PhxMMIO):
        def __init__(self, dry_run=False):
            self.dry_run, self.saved, self._proc = False, {}, None

        def rreg(self, reg):
            return panel.rreg(reg)

        def wreg(self, reg, val, save=True):
            val &= 0xFFFFFFFF
            if save and reg not in self.saved:
                self.saved[reg] = panel.rreg(reg)
            panel.wreg(reg, val)

        def dpcd_read(self, addr, length=1):
            return [panel.dpcd.get(addr + i, 0) for i in range(length)]

        def dpcd_write(self, addr, val):
            panel.writes.append('D %x %x' % (addr, val))
            panel.dpcd[addr] = val
            return True

    module.PhxMMIO = Fake
    module.dump_telemetry = lambda *a: None
    module.os = types.SimpleNamespace(geteuid=lambda: 0, path=module.os.path)
    module.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=0, SIGTERM=0)
    module.time = types.SimpleNamespace(sleep=lambda s: None, monotonic=lambda: 0)
    module.subprocess = types.SimpleNamespace(check_output=lambda *a, **k: '0', run=lambda *a, **k: None, DEVNULL=None)
    args = '--mode odm2 --hz 120 --dispclk 480 --dcfclk 200 --zstates 0x0600 --quiet'.split()
    argv, sys.argv = sys.argv, ['tool'] + args + (['--persist'] if persist else ['--duration', '0'])
    try:
        if module.main() != 0:
            raise RuntimeError('the tool failed')
    finally:
        sys.argv = argv
    return panel


if __name__ == '__main__' and sys.argv[1:2] == ['--record']:
    there, back = record(sys.argv[2], True), record(sys.argv[2], False)
    assert back.writes[:len(there.writes) - 1] == there.writes[:-1]
    n = len(there.writes)
    TRACE.write_text('\n'.join(there.writes + ['back'] + back.writes[n:]) + '\n')
    print(n, 'writes there,', len(back.writes) - n, 'back')
    sys.exit(0)


FAKE = r'''
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include "phx_edp_dsc120.h"
using phx::EdpDsc120; using phx::EdpStep;

struct Fake {
    std::map<uint32_t,uint32_t> regs, vpg; std::map<uint32_t,uint8_t> dpcd{{0x160,0},{0x107,0x10}}; std::vector<std::string> writes;
    std::string fail; uint64_t slept=0; uint32_t frames=0;
    const std::map<uint32_t,uint32_t> firmware{@FIRMWARE@};
    bool is(const char *what) const { return fail==what; }
    uint32_t initial(uint32_t r) const { auto i=firmware.find(r); return i==firmware.end() ? r*2654435761u : i->second; }
    static bool domain(uint32_t r) { return r==0x3544||r==0x3546||r==0x3549||r==0x354B||r==0x354D||r==0x354F; }
    uint32_t plain(uint32_t r) { auto i=regs.find(r); return i==regs.end() ? initial(r) : i->second; }
    uint32_t rd(uint32_t r) {
        if (is("dead")) return 0xFFFFFFFFu;
        const uint32_t v=plain(r);
        if (r==0x55CC) return (v & ~(1u<<16)) | (is("stuck") ? 1u : v&1)<<16;
        if (r==0x5551) return (v & ~(1u<<20)) | (is("stuck") ? 0u : v>>1&1)<<20;
        if (domain(r-1)) return plain(r-1)&0x100 || is("stuck") ? 2u<<30 : 0;
        if (r==0x5529) { uint32_t &i=regs[0x5528]; return vpg[i++] ^ (is("pps") ? 1u : 0u); }
        if (r==0x500C) return frames;
        return v;
    }
    void wr(uint32_t r, uint32_t v) {
        char s[40]; snprintf(s,sizeof s,"W %x %x",r,v); writes.push_back(s);
        if (r==0x5529) { vpg[regs[0x5528]++]=v; return; }
        regs[r]=v;
        if (r==0x16283) regs[0x1629B]=is("smu-silent") ? 0u : is("dispclk") && v==4 && regs[0x16293]==480 ? 0xFFu : 1u;
    }
    void usleep(uint32_t us) { slept+=us; if (!is("frames")) frames+=(us+4000)/8333; }
    bool dpcdRead(uint32_t a, uint8_t &b) { b=dpcd[a]; return !is("aux"); }
    bool dpcdWrite(uint32_t a, uint8_t b) {
        char s[40]; snprintf(s,sizeof s,"D %x %x",a,b); writes.push_back(s);
        if (is("sink") && b==1) return false;
        dpcd[a]=b; return true;
    }
    std::map<uint32_t,uint32_t> state() {   // everything that is not the firmware's value, but for what pipe 1 holds
        std::map<uint32_t,uint32_t> s;
        for (auto &i : regs) if (i.second!=initial(i.first)) s.insert(i);
        return s;
    }
};
int main(int argc, char **argv) {
    assert(argc==2);
    Fake f; EdpDsc120 p;
    if (!strcmp(argv[1],"trace")) {
        assert(EdpDsc120::isFirmwareMode(f) && !EdpDsc120::isOn(f) && !p.canLeave());
        assert(p.enter(f)==EdpStep::Done && EdpDsc120::isOn(f) && !EdpDsc120::isFirmwareMode(f) && p.canLeave());
        assert(p.savedCount()<EdpDsc120::kSavedMax && f.slept<100000);
        for (auto &s : f.writes) puts(s.c_str());
        puts("back"); f.writes.clear();
        assert(p.enter(f)==EdpStep::NotFirmwareMode && f.writes.empty() && p.canLeave());   // already there
        p.leave(f);
        for (auto &s : f.writes) puts(s.c_str());
        assert(!p.canLeave() && EdpDsc120::isFirmwareMode(f));
        f.writes.clear(); p.leave(f); assert(f.writes.empty());
        assert(p.enter(f)==EdpStep::Done && EdpDsc120::isOn(f));   // and there again
        return 0;
    }
    f.fail=argv[1];
    if (f.is("other-panel")) f.regs[0x3AAA]=1600u<<16|2560;
    const auto before=f.regs;
    const EdpStep s=p.enter(f);
    printf("%d %d %zu %llu\n",(int)s,(int)EdpDsc120::isFirmwareMode(f),f.writes.size(),(unsigned long long)f.slept/1000);
    printf("sink %u %u\n",f.dpcd[0x160],f.dpcd[0x107]);
    for (auto &i : f.state()) printf("%x ",i.first);
    puts("");
}
'''


class EdpDsc120Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        base = pathlib.Path(cls.temp.name)
        cls.binary = base / 'edp'
        code = FAKE.replace('@FIRMWARE@', ','.join('{%#x,%uu}' % (r, v) for r, v in FIRMWARE.items()))
        (base / 'edp.cpp').write_text(code)
        subprocess.run(['clang++', '-std=c++17', '-O1', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                        '-I', str(ROOT / 'src/phxaccel/accel'), str(base / 'edp.cpp'), '-o', str(cls.binary)], check=True)

    def run_port(self, what):
        return subprocess.run([str(self.binary), what], check=True, capture_output=True, text=True).stdout.splitlines()

    def test_same_writes_as_the_tool_there_and_back(self):
        want, got = TRACE.read_text().splitlines(), self.run_port('trace')
        self.assertGreater(len(want), 500)
        for i, (w, g) in enumerate(zip(want, got)):
            self.assertEqual(g, w, 'write %d, after %s' % (i, got[max(0, i - 3):i]))
        self.assertEqual(len(got), len(want))

    def test_every_failure_ends_in_the_firmware_mode(self):
        steps = ['Done', 'NotFirmwareMode', 'Aux', 'Dispclk', 'SinkDsc', 'PpsPacket', 'NoFrames']
        clean = None
        for fail, step in (('dispclk', 'Dispclk'), ('smu-silent', 'Dispclk'), ('sink', 'SinkDsc'), ('pps', 'PpsPacket'), ('frames', 'NoFrames')):
            with self.subTest(fail=fail):
                first, sink, state = self.run_port(fail)
                got, firmware, writes, ms = map(int, first.split())
                self.assertEqual((steps[got], firmware, sink), (step, 1, 'sink 0 16'))
                self.assertLess(ms, 7000)
                # left changed: pipe 1's own copies, mailbox, packet memory, stream start values, FIFO divider and flags
                changed = {int(r, 16) for r in state.split()}
                changed -= set(range(0x3AA5 + 0xDC, 0x3B2C + 0xDC + 1)) | set(range(0x4185 + 0x16B, 0x41FA + 0x16B + 1))
                self.assertLessEqual(changed, {0x124, 0x140, 0x16283, 0x16293, 0x1629B, 0x504A, 0x5528, 0x552B, 0x552C, 0x55C9, 0x55CD, 0x55D0,
                                               0x55D1, 0x55D2, 0x5551, 0x4F8A})
        for fail, step in (('other-panel', 'NotFirmwareMode'), ('dead', 'NotFirmwareMode'), ('aux', 'Aux')):
            with self.subTest(fail=fail):
                got, _, writes, _ = map(int, self.run_port(fail)[0].split())
                self.assertEqual((steps[got], writes), (step, 0))

    def test_status_bits_that_never_come_only_cost_time(self):
        got, _, _, ms = map(int, self.run_port('stuck')[0].split())
        self.assertEqual(got, 0)
        self.assertLess(ms, 1500)


if __name__ == '__main__':
    unittest.main()
