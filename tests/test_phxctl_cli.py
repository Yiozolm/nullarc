"""Execute the real transport CLIs against a Linux-only fake IOKit."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

IOKIT = r'''
#ifndef FAKE_IOKIT_H
#define FAKE_IOKIT_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
typedef int kern_return_t;
typedef unsigned io_connect_t;
typedef unsigned io_service_t;
#define kIOMainPortDefault 0
static inline unsigned mach_task_self(void) { return 1; }
static inline void *IOServiceMatching(const char *name) { (void)name; return (void *)1; }
static inline io_service_t IOServiceGetMatchingService(unsigned port, void *match) {
    (void)port; (void)match; return getenv("NO_SERVICE") ? 0 : 1;
}
static inline kern_return_t IOServiceOpen(io_service_t svc, unsigned task, unsigned type, io_connect_t *c) {
    (void)svc; (void)task; (void)type; *c = 1; return getenv("OPEN_FAIL") ? 0x123 : 0;
}
static inline int IOObjectRelease(unsigned obj) { (void)obj; return 0; }
static inline int IOServiceClose(unsigned obj) { (void)obj; return 0; }
typedef const void *CFTypeRef;
typedef const void *CFAllocatorRef;
typedef const char *CFStringRef;
typedef struct { int64_t val; } fake_cf_num_t;
typedef const fake_cf_num_t *CFNumberRef;
typedef unsigned long CFTypeID;
#define kCFAllocatorDefault NULL
#define kCFStringEncodingUTF8 0
#define kCFNumberSInt64Type 4
static inline CFStringRef CFStringCreateWithCString(CFAllocatorRef a, const char *s, unsigned e) {
    (void)a; (void)e; return s;
}
static inline CFTypeID CFNumberGetTypeID(void) { return 1; }
static inline CFTypeID CFGetTypeID(CFTypeRef v) { return v ? 1 : 0; }
static inline int CFNumberGetValue(CFNumberRef n, int t, void *out) {
    (void)t; if (!n || !out) return 0; *(int64_t *)out = n->val; return 1;
}
static inline void CFRelease(CFTypeRef v) { (void)v; }
static inline CFTypeRef IORegistryEntryCreateCFProperty(io_service_t svc, CFStringRef key, CFAllocatorRef a, unsigned o) {
    (void)svc; (void)a; (void)o;
    static fake_cf_num_t num;
    const char *env = NULL;
    if (!strcmp(key, "phx-fb-mc-base")) env = getenv("FAKE_FB_MC");
    else if (!strcmp(key, "phx-fb-phys")) env = getenv("FAKE_FB_PA");
    else if (!strcmp(key, "phx-fb-size")) env = getenv("FAKE_FB_SIZE");
    if (!env) return NULL;
    num.val = strtoll(env, NULL, 0);
    return &num;
}
static unsigned fake_seq, fake_gfx_wptr, fake_sdma;
static inline int event(unsigned sel, const uint64_t *in, unsigned ni, size_t bytes) {
    const char *path = getenv("IO_EVENTS");
    static FILE *f;   // kept open: the GART alone is 65536 events
    if (path && !f && !(f = fopen(path, "a"))) { perror("events"); exit(99); }
    if (f) {
        fprintf(f, "%u %zu", sel, bytes);
        for (unsigned i = 0; i < ni; i++) fprintf(f, " %llu", (unsigned long long)in[i]);
        fputc('\n', f);
    }
    static unsigned matches;
    const char *fail = getenv("FAIL_SEL");
    if (fail && sel == strtoul(fail, NULL, 0)) {
        matches++;
        const char *nth = getenv("FAIL_NTH");
        if (matches == (nth ? strtoul(nth, NULL, 0) : 1)) return 0x123;
    }
    return 0;
}
static inline kern_return_t IOConnectCallScalarMethod(io_connect_t c, unsigned sel,
    const uint64_t *in, unsigned ni, uint64_t *out, uint32_t *no) {
    (void)c;
    int kr = event(sel, in, ni, 0);
    if (kr) return kr;
    if (out && no) {
        memset(out, 0, *no * sizeof(*out));
        if (*no && sel == 100) out[0] = 1;
        if (*no && sel == 115) out[0] = getenv("BOOT_STEP") ? strtoull(getenv("BOOT_STEP"), NULL, 0) : 17;
        const char *status = getenv("FW_STATUS");
        if (*no && status && (sel == 100 || sel == 103 || sel == 105 || sel == 106 || sel == 107))
            out[0] = strtoull(status, NULL, 0);
    }
    if (sel == 110 && in[0] == 0x16 * 4) fake_seq++;
    if (sel == 110 && in[0] == 0x116 * 4) fake_gfx_wptr = in[1];
    if (sel == 108 && in[0] == 0x12E5 && !getenv("SDMA_DEAD")) fake_sdma = in[1];
    return 0;
}
static inline kern_return_t IOConnectCallMethod(io_connect_t c, unsigned sel,
    const uint64_t *in, unsigned ni, const void *data, size_t bytes,
    uint64_t *out, uint32_t *no, void *buf, size_t *sz) {
    (void)c; (void)data; (void)out; (void)no;
    int kr = event(sel, in, ni, bytes);
    if (kr) return kr;
    if (buf && sz) {
        memset(buf, 0, *sz);
        if (sel == 2 && *sz >= 4 && (in[0]==0xC040 || in[0]==0xC041)) *(uint32_t *)buf=0xDEADBEEF;
        if (sel == 2 && in[0] == 0x12E3) *(uint32_t *)buf = fake_sdma;
        if (sel == 2 && in[0] == 0xF89A) *(uint32_t *)buf = 0x08084001;
        if (sel == 2 && in[0] == 0x127C) *(uint32_t *)buf = 0x2440;
        if (sel == 2 && *sz >= 4 && getenv("AUX_STATUS_BYTES")) {
            unsigned reg = in[0] - (0x34c0 + 0x1f50);
            if (reg == 0) *(uint32_t *)buf = 1;
            if (reg == 2) *(uint32_t *)buf = 4;
            if (reg == 4) *(uint32_t *)buf = (strtoul(getenv("AUX_STATUS_BYTES"),0,0) << 24) | 1;
        }
        if (sel == 102 && *sz >= 4) {
            if (in[0] == 0x2511000 + 32 && !getenv("MES_TIMEOUT")) *(uint32_t *)buf = fake_seq;
            if (in[0] == 0x2511000 + 64) *(uint32_t *)buf = 1;
            if (in[0] == 0x2574000) *(uint32_t *)buf = fake_gfx_wptr;
            if (in[0] == 0x2520200 && fake_sdma) *(uint32_t *)buf = 0x5D5D5D5D;
            if (in[0] == 0x2520000 && !getenv("COMPUTE_TIMEOUT")) *(uint32_t *)buf = 0xFEEDF00D;
            if (in[0] == 0x2520040 && !getenv("GFX_TIMEOUT")) *(uint32_t *)buf = 0x6F7A6F7A;
        }
    }
    return 0;
}
static inline int fake_usleep(unsigned us) { (void)us; return 0; }
#define usleep fake_usleep
#endif
'''


class TransportCLI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        cls.base = Path(cls.temp.name)
        headers = cls.base / 'IOKit'
        headers.mkdir()
        (headers / 'IOKitLib.h').write_text(IOKIT)
        (cls.base / 'CoreFoundation').mkdir()   # macOS: the fake above replaces the real CoreFoundation too
        (cls.base / 'CoreFoundation' / 'CoreFoundation.h').write_text('')
        compiler = shutil.which('clang') or shutil.which('cc')
        if not compiler:
            raise RuntimeError('C compiler required for CLI regression tests')
        for name in ('phxctl', 'mesboot', 'phxaux'):
            subprocess.run([compiler, '-std=gnu11', '-O2', '-Wall', '-Wextra',
                            '-I', str(cls.base), '-DSTAGE_FLAG="%s"' % (cls.base / 'stage-flag'),
                            '-DSTAGE_LOG="%s"' % (cls.base / 'stage.log'), '-DSDMA_OFF="%s"' % (cls.base / 'sdma-off'), str(ROOT / 'tools/phxctl' / (name + '.c')),
                            '-o', str(cls.base / name)], check=True, capture_output=True, text=True)
        cls.firmware = cls.base / 'fw.bin'
        cls.firmware.write_bytes(bytes(range(256)) * 32)

    def run_cli(self, name, args, **env):
        events = self.base / 'events'
        events.write_text('')
        result = subprocess.run([str(self.base / name), *map(str, args)],
                                env=dict(os.environ, IO_EVENTS=str(events), **env),
                                capture_output=True, text=True, timeout=10)
        calls = [list(map(int, line.split())) for line in events.read_text().splitlines()]
        return result, calls

    def test_aux_rejects_bad_arguments_before_io(self):
        for args in (['-a','5','scan'], ['-a','-1','scan'], ['read','0x100000'],
                     ['write','0x721','256'], ['write','0x721','oops'],
                     ['read','0x700','1junk'], ['scan','extra'], ['read','0xfffff','2']):
            with self.subTest(args=args):
                result, calls = self.run_cli('phxaux',args)
                self.assertEqual(result.returncode,2,result.stdout+result.stderr)
                self.assertEqual(calls,[])

    def test_aux_rejects_reply_larger_than_read_buffer(self):
        result, calls = self.run_cli('phxaux',['read','0x700','16'],AUX_STATUS_BYTES='31')
        self.assertEqual(result.returncode,1,result.stdout+result.stderr)
        self.assertNotIn('0x00700:',result.stdout)
        self.assertTrue(any(c[0]==108 and c[2]==0x34c0+0x1f50+2 and c[3] & (1<<17) for c in calls))

    def phx_commands(self):
        return [(['regs', '1', '2'], 2), (['gc'], 2), (['smu', '1'], 100),
                (['smuinfo'], 100), (['psp', 'status'], 101), (['psp', 'create', '0'], 101),
                (['psp', 'destroy'], 101), (['vram', '0'], 102), (['submit', '1'], 103),
                (['tmr'], 106), (['autoload'], 106),
                (['loadfw', self.firmware, '0', '5000', '1', '0'], 105),
                (['stage', self.firmware, '0', '5000', '0'], 104),
                (['fwsnap', '0', self.firmware, '0', '5000', '0xffff', '0'], 114), (['gpuboot'], 115),
                (['wreg', '1', '2'], 108), (['vramw', '0', '1'], 109),
                (['pte', '0', '2', '4096', '0x71'], 109), (['raw', '1'], 107)]

    def test_phxctl_transport_failure_and_success(self):
        for args, selector in self.phx_commands():
            for fail in (False, True):
                with self.subTest(args=args, fail=fail):
                    result, calls = self.run_cli('phxctl', args, **({'FAIL_SEL': str(selector)} if fail else {}))
                    self.assertEqual(result.returncode, int(fail), result.stdout + result.stderr)
                    self.assertIn(selector, [call[0] for call in calls])
                    self.assertTrue(result.stdout)

    def test_firmware_status_is_failure_even_if_transport_succeeds(self):
        for args, selector in self.phx_commands():
            if selector not in (100, 103, 105, 106, 107):
                continue
            for status in ('0xff', '0xffffffff'):
                with self.subTest(args=args, status=status):
                    result, _ = self.run_cli('phxctl', args, FW_STATUS=status)
                    self.assertEqual(result.returncode, 1, result.stdout + result.stderr)

    def test_failed_aggregate_read_is_not_cleared_by_later_success(self):
        for args, selector, count in ((['regs', '1', '2'], 2, 2), (['smuinfo'], 100, 5)):
            result, calls = self.run_cli('phxctl', args, FAIL_SEL=str(selector))
            self.assertEqual(result.returncode, 1)
            self.assertEqual(sum(call[0] == selector for call in calls), count)

    def test_truncated_firmware_is_never_submitted(self):
        for command in ('loadfw', 'stage'):
            for offset, size in ((0, 9000), (8192, 1), (9000, 1), (0, 8193)):
                args = [command, self.firmware, offset, size]
                args += [1, 0] if command == 'loadfw' else [0]
                with self.subTest(command=command, offset=offset, size=size):
                    result, calls = self.run_cli('phxctl', args)
                    self.assertEqual(result.returncode, 1)
                    self.assertIn('short firmware read', result.stderr)
                    self.assertNotIn(105, [call[0] for call in calls])

    def test_stage_failure_aborts_firmware_load(self):
        for nth in ('1', '2'):
            result, calls = self.run_cli('phxctl', ['loadfw', self.firmware, 0, 5000, 1, 0],
                                         FAIL_SEL='104', FAIL_NTH=nth)
            self.assertEqual(result.returncode, 1)
            self.assertIn('stage @', result.stdout)
            self.assertNotIn(105, [call[0] for call in calls])

    def test_firmware_read_error_is_not_submitted(self):
        for command in ('loadfw', 'stage'):
            args = [command, self.base, 0, 1]
            args += [1, 0] if command == 'loadfw' else [0]
            result, calls = self.run_cli('phxctl', args)
            self.assertEqual(result.returncode, 1)
            self.assertIn('read:', result.stderr)
            self.assertNotIn(105, [call[0] for call in calls])

    def test_pte_high_word_failure_stops_writing(self):
        result, calls = self.run_cli('phxctl', ['pte', 0, 2, 4096, '0x71'],
                                     FAIL_SEL='109', FAIL_NTH='2')
        self.assertEqual(result.returncode, 1)
        self.assertEqual(sum(call[0] == 109 for call in calls), 2)

    def test_firmware_range_and_chunk_sizes_are_preserved(self):
        result, calls = self.run_cli('phxctl', ['loadfw', self.firmware, 123, 5000, 7, 64])
        self.assertEqual(result.returncode, 0)
        self.assertEqual([call for call in calls if call[0] == 104],
                         [[104, 4096, 64], [104, 904, 4160]])
        self.assertEqual([call for call in calls if call[0] == 105], [[105, 0, 7, 64, 5000]])

    def test_fwsnap_sends_the_images_in_order(self):
        images = [self.firmware, 123, 5000, '0xffff', 0, self.firmware, 0, 4096, 2, 64]
        result, calls = self.run_cli('phxctl', ['fwsnap', 1] + images)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(calls[1:], [[114, 0, 1, 9096, 0, 0],
                                     [114, 0, 2, 0xffff, 0, 5000], [114, 4096, 3, 0, 0, 0], [114, 904, 3, 0, 0, 0],
                                     [114, 0, 2, 2, 64, 4096], [114, 4096, 3, 0, 0, 0], [114, 0, 4, 1, 0, 0]])
        # a refusal or a short file never completes the copy
        for args, env in ((images, {'FAIL_SEL': '114', 'FAIL_NTH': '3'}), (images[:-3] + [9000, 2, 64], {})):
            result, calls = self.run_cli('phxctl', ['fwsnap', 0] + args, **env)
            self.assertEqual(result.returncode, 1)
            self.assertNotIn(4, [call[2] for call in calls if call[0] == 114])

    def test_gpuboot_fails_unless_every_step_was_done(self):
        for step in ('0', '8', '16'):
            result, _ = self.run_cli('phxctl', ['gpuboot'], BOOT_STEP=step)
            self.assertEqual(result.returncode, 1, result.stdout)

    def test_mesboot_shared_helpers_claim_and_adopt(self):
        cases = [(['mes'], {}, 108), (['dump'], {}, 2), (['db', 0, 1], {}, 110),
                 (['kiq'], {}, 109), (['gfx'], {}, 102), (['sdmasys'], {}, 111),
                 (['gfx'], {'ADOPT_GFX': '1'}, 112),
                 (['sched'], {'MESBOOT_CS': '1', 'ADOPT': '1'}, 112), (['claim'], {}, 113)]
        for args, env, selector in cases:
            for fail in (False, True):
                with self.subTest(args=args, selector=selector, fail=fail):
                    result, calls = self.run_cli('mesboot', args, **env,
                                                 **({'FAIL_SEL': str(selector)} if fail else {}))
                    self.assertEqual(result.returncode, int(fail), result.stdout + result.stderr)
                    self.assertIn(selector, [call[0] for call in calls])
                    if fail:
                        self.assertIn('0x123', result.stdout + result.stderr)

    def test_mesboot_stops_after_transport_failure(self):
        result, calls = self.run_cli('mesboot', ['mes'], FAIL_SEL='108')
        self.assertEqual(result.returncode, 1)
        self.assertEqual([call[0] for call in calls if call[0] != 2], [0, 108])   # reading the old doorbell ranges is fine
        self.assertEqual(calls[-1][0], 108)

    def test_mesboot_uses_vram_layout_from_ioreg(self):
        mc, pa, size = 0x8000000000, 0x17E0000000, 0x20000000
        result, calls = self.run_cli('mesboot', ['gart'],
                                     FAKE_FB_MC=hex(mc), FAKE_FB_PA=hex(pa), FAKE_FB_SIZE=hex(size))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        writes = {c[2]: c[3] for c in calls if c[0] == 108}
        self.assertEqual(writes[0x1260 + 0x167d], mc >> 18)
        self.assertEqual(writes[0x1260 + 0x167e], (mc + size - 1) >> 18)
        self.assertEqual(writes[0x1260 + 0x15a8], ((pa + 0xF9F000) >> 12) & 0xffffffff)
        self.assertEqual(writes[0x1260 + 0x15cb], ((pa + 0xF9F000) >> 12) & 0xffffffff)
        result, calls = self.run_cli('mesboot', ['gart'], FAKE_FB_SIZE=hex(0x4000000))
        self.assertEqual(result.returncode, 1)
        self.assertIn('smaller than the 128 MiB GART window', result.stderr)
        self.assertEqual([call[0] for call in calls], [0])

    def test_mesboot_stage_report_only_reads(self):
        env = dict(MESBOOT_CS='1', ADOPT='1', MESBOOT_GFX='1', ADOPT_GFX='1')
        flag, log = self.base / 'stage-flag', self.base / 'stage.log'
        steps = ('gart', 'mes', 'kiqsched')
        plain = [self.run_cli('mesboot', [s], **env) for s in steps]
        self.assertFalse(log.exists())
        flag.touch()
        try:
            staged = [self.run_cli('mesboot', [s], **env) for s in steps]
        finally:
            flag.unlink()
        self.assertEqual(len(log.read_text().splitlines()), 12)
        self.assertIn('SDMA started', log.read_text().splitlines()[-1])
        for step, (a, before), (b, after) in zip(steps, plain, staged):
            with self.subTest(step=step):
                self.assertEqual((a.returncode, a.stdout), (0, b.stdout))
                self.assertEqual([c for c in before if c[0] != 2], [c for c in after if c[0] != 2])
                self.assertGreater(len(after), len(before))

    def test_mesboot_sets_all_doorbell_ranges_before_the_first_doorbell(self):
        calls = [c for s in ('gart', 'mes', 'kiqsched') for c in self.run_cli('mesboot', [s], MESBOOT_CS='1', MESBOOT_GFX='1')[1]]
        first = next(i for i, c in enumerate(calls) if c[0] == 110)
        ranges = [c[2:] for c in calls if c[0] == 108 and 0x305a <= c[2] <= 0x305d]
        self.assertEqual(ranges, [[0x305a, 0x458], [0x305b, 0x7f8], [0x305c, 0], [0x305d, 0x450]])
        self.assertLess(max(i for i, c in enumerate(calls) if c[0] == 108 and 0x305a <= c[2] <= 0x305d), first)
        for c in calls:   # each doorbell belongs to exactly one side
            if c[0] == 110:
                self.assertTrue(c[2] < 0x450 or c[2] == 0x458, c)

    def test_mesboot_leaves_sdma_running(self):
        env = dict(MESBOOT_CS='1', MESBOOT_GFX='1', ADOPT='1', ADOPT_GFX='1')
        off = self.base / 'sdma-off'
        last = lambda calls: {c[2]: c[3] for c in calls if c[0] == 108 and (0x127c <= c[2] <= 0x1315 or c[2] == 0xf89a)}
        result, calls = self.run_cli('mesboot', ['kiqsched'], **env)
        self.assertEqual(result.returncode, 0); self.assertIn('sdma: test write 0x5d5d5d5d', result.stdout)
        regs = last(calls)
        self.assertEqual((regs[0x127c], regs[0xf89a] & 1, regs[0x12e0], regs[0x12e5]), (0x10002441, 0, 0x00841815, 0x14))
        self.assertLess(max(i for i, c in enumerate(calls) if c[0] == 112), min(i for i, c in enumerate(calls) if c[0] == 108 and c[2] == 0xf89a))
        result, calls = self.run_cli('mesboot', ['kiqsched'], SDMA_DEAD='1', **env)   # no answer: halted as before, the boot goes on
        self.assertEqual(result.returncode, 0); self.assertIn('halted again', result.stdout)
        regs = last(calls)
        self.assertEqual((regs[0x127c], regs[0xf89a] & 1, regs[0x12e0] & 1), (0x2440, 1, 0))
        off.touch()
        try:
            result, calls = self.run_cli('mesboot', ['kiqsched'], **env)
        finally:
            off.unlink()
        self.assertEqual(result.returncode, 0); self.assertEqual(last(calls), {})

    def test_mesboot_clears_the_queue_write_pointer(self):
        # CP_HQD_PQ_WPTR_LO/HI are seg0 + 0x1fdf/0x1fe0 = 0x323f/0x3240; the base used to be added twice (0x449f, a display register)
        _, calls = self.run_cli('mesboot', ['kiqsched'])
        writes = [c[2:] for c in calls if c[0] == 108]
        self.assertEqual([w for w in writes if w[0] in (0x323f, 0x3240)], [[0x323f, 0], [0x3240, 0]] * 2)
        self.assertFalse([w for w in writes if 0x34c0 <= w[0] < 0xa000])

    def test_unfinished_queues_are_not_adopted(self):
        cases = [(['sched'], {'MESBOOT_CS':'1', 'ADOPT':'1', 'MES_TIMEOUT':'1'}),
                 (['sched'], {'MESBOOT_CS':'1', 'ADOPT':'1', 'COMPUTE_TIMEOUT':'1'}),
                 (['gfx'], {'ADOPT_GFX':'1', 'GFX_TIMEOUT':'1'})]
        for args, env in cases:
            with self.subTest(args=args,env=env):
                result, calls = self.run_cli('mesboot', args, **env)
                self.assertEqual(result.returncode, 1)
                self.assertNotIn(112, [call[0] for call in calls])

    def test_connection_failures(self):
        for name, args in (('phxctl', ['gc']), ('mesboot', ['claim'])):
            for env in ({'NO_SERVICE': '1'}, {'OPEN_FAIL': '1'}, {'FAIL_SEL': '0'}):
                with self.subTest(name=name, env=env):
                    result, _ = self.run_cli(name, args, **env)
                    self.assertEqual(result.returncode, 1)
                    self.assertTrue(result.stderr)


if __name__ == '__main__':
    unittest.main()
