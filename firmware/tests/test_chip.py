"""Runs the compiled board firmware in a processor emulator (Unicorn, Cortex-M4), with simple stand-ins for the chip's hardware.

It checks what the compiler made of the code, the start-up sequence and the register settings. It cannot check electrical behaviour."""
import ctypes as ct
import re
import struct
import sys
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc
from unicorn import arm_const as reg

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
from motor_sim import FAULTS, State, ready  # noqa: E402

GPIO = {"A": 0x48000000, "B": 0x48000400, "C": 0x48000800}
RCC, FLASH, TIM1, SPI1, SPI3 = 0x40021000, 0x40022000, 0x40012C00, 0x40013000, 0x40003C00
ADC1, ADC2, ADC12, FDCAN, CANRAM = 0x50000000, 0x50000100, 0x50000300, 0x40006400, 0x4000A400
CYCLES, SYSTICK, SAVED = 0xE0001004, 0xE000E010, 0x0801F800
DEVICE = 0x40000000


def parity(v):
    return v | (bin(v & 0x7fff).count("1") & 1) << 15


class Chip:
    def __init__(self, saved=None, driver_answers=True):
        elf = ELFFile(open(ROOT / "firmware/build/diy-motor.elf", "rb"))
        self.sym = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        u = self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(reg.UC_CPU_ARM_CORTEX_M4)
        for base, size in ((0x08000000, 0x20000), (0x20000000, 0x8000), (DEVICE, 0x30000), (0x48000000, 0x2000), (0x50000000, 0x1000), (0xE0000000, 0x100000), (0x10000000, 0x1000)):
            u.mem_map(base, size)
        u.mem_write(0x08000000, b"\xff" * 0x20000)
        for s in elf.iter_segments():
            if s["p_type"] == "PT_LOAD" and s["p_filesz"]:
                u.mem_write(s["p_paddr"], s.data())
        if saved:
            u.mem_write(SAVED, saved)
        self.w(GPIO["B"] + 0x10, 1 << 12)                      # the driver chip reports no fault
        self.cycles, self.angle, self.answers, self.driver, self.asked, self.sent, self.temperature = 0, 0, driver_answers, {}, 0xFFFF, [], {15: 2048, 12: 2048}
        for a, b in ((RCC, RCC + 12), (SPI1, SPI1 + 16), (SPI3, SPI3 + 16), (ADC1, ADC2 + 0x50), (CYCLES, CYCLES + 3), (SYSTICK, SYSTICK + 3), (FDCAN, FDCAN + 0x100)):
            u.hook_add(UC_HOOK_MEM_READ, self.read, begin=a, end=b)
        for a, b in ((SPI1 + 12, SPI1 + 13), (SPI3 + 12, SPI3 + 13), (FLASH, FLASH + 0x20), (FDCAN, FDCAN + 0x100), (GPIO["A"] + 0x18, GPIO["A"] + 0x1B), (GPIO["B"] + 0x18, GPIO["B"] + 0x1B), (GPIO["C"] + 0x18, GPIO["C"] + 0x1B)):
            u.hook_add(UC_HOOK_MEM_WRITE, self.write, begin=a, end=b)
        u.reg_write(reg.UC_ARM_REG_C1_C0_2, 0xF << 20)
        u.reg_write(reg.UC_ARM_REG_FPEXC, 1 << 30)
        sp, pc = struct.unpack("<II", u.mem_read(0x08000000, 8))
        u.reg_write(reg.UC_ARM_REG_SP, sp)
        self.at = pc | 1

    def r(self, a):
        return struct.unpack("<I", self.u.mem_read(a, 4))[0]

    def w(self, a, v):
        self.u.mem_write(a, struct.pack("<I", v & 0xffffffff))

    def read(self, u, kind, a, size, value, _):
        if a == CYCLES:
            self.cycles += 5000
            self.w(a, self.cycles)
        elif a == RCC:
            v = self.r(a)
            self.w(a, v | (v >> 16 & 1) << 17 | (v >> 24 & 1) << 25)
        elif a == RCC + 8:
            v = self.r(a)
            self.w(a, v & ~0xC | (v & 3) << 2)
        elif a in (SPI1 + 8, SPI3 + 8):
            self.w(a, 1)
        elif a in (SPI1 + 12, SPI3 + 12):
            self.w(a, self.reply)
        elif a in (ADC1 + 8, ADC2 + 8):
            self.w(a, self.r(a) & ~(1 << 31))                  # self-calibration is done
        elif a in (ADC1, ADC2):
            self.w(a, 1 | 4)
        elif a == ADC1 + 0x40:
            self.w(a, self.temperature[self.r(ADC1 + 0x30) >> 6 & 31])
        elif a == SYSTICK:
            self.w(a, self.r(a) | 1 << 16)
            self.rounds -= 1
            if self.rounds < 0:
                u.emu_stop()

    def write(self, u, kind, a, size, v, _):
        if a == SPI1 + 12:                                     # encoder: answers the question before this one
            answer = parity(self.angle) if self.asked == 0xFFFF else parity(0)
            self.asked = v
            self.reply = answer
        elif a == SPI3 + 12:
            n = v >> 11 & 15
            if not v >> 15:
                self.driver[n] = v & 0x7ff
            self.reply = self.driver.get(n, 0) if self.answers else 0xffff
        elif a == FLASH + 0x14 and v & 1 << 16:                # erase one page
            u.mem_write(0x08000000 + 2048 * (v >> 3 & 0x7f), b"\xff" * 2048)
        elif a == FDCAN + 0xCC:
            slot = v.bit_length() - 1
            self.sent.append((self.r(CANRAM + 0x278 + 72 * slot) >> 18, bytes(u.mem_read(CANRAM + 0x278 + 72 * slot + 8, 8))))
        elif a == FDCAN + 0x94:
            self.w(FDCAN + 0x90, 0)
        elif a & 0xff == 0x18:
            p = a - 0x18 + 0x14
            self.w(p, (self.r(p) | v & 0xffff) & ~(v >> 16))

    def main(self, rounds):
        """Run the main loop this many times."""
        self.rounds = rounds
        self.u.emu_start(self.at | 1, 0, count=3000000)
        assert self.rounds < 0, "stuck at 0x%x" % self.u.reg_read(reg.UC_ARM_REG_PC)
        self.at = self.u.reg_read(reg.UC_ARM_REG_PC)

    def call(self, name):
        """Run an interrupt on top of the main loop."""
        keep = self.u.context_save()
        self.u.reg_write(reg.UC_ARM_REG_SP, self.u.reg_read(reg.UC_ARM_REG_SP) - 128 & ~7)
        self.u.reg_write(reg.UC_ARM_REG_LR, 0x10000001)
        self.u.emu_start(self.sym[name] | 1, 0x10000000, count=200000)
        done = self.u.reg_read(reg.UC_ARM_REG_PC) == 0x10000000
        self.u.context_restore(keep)
        return done

    def can(self, what, value):
        self.w(CANRAM + 0xB0, 0x100 << 18)
        self.w(CANRAM + 0xB4, 8 << 16)
        self.u.mem_write(CANRAM + 0xB8, bytes([what, 0, 0, 0]) + struct.pack("<f", value))
        self.w(FDCAN + 0x90, 1)

    def state(self):
        return State.from_buffer_copy(bytes(self.u.mem_read(self.sym["motor"], ct.sizeof(State))))

    def step(self, i):
        """What the hardware does in one control step: readings, interrupt, interrupt. Returns the three switching times and whether the outputs are on."""
        for a, v in ((ADC1 + 0x80, i.current[0]), (ADC2 + 0x80, i.current[1]), (ADC1 + 0x84, i.current[2]), (ADC1 + 0x88, i.supply)):
            self.w(a, v)
        self.w(GPIO["B"] + 0x10, i.driver_ok << 12)
        self.angle = i.angle
        assert self.call("ADC1_2_IRQHandler") and self.call("ADC1_2_IRQHandler")
        return [self.r(TIM1 + 0x34 + 4 * k) for k in range(3)], self.r(TIM1 + 0x44) >> 15 & 1


def saved_by(m):
    """A flash page as the firmware stores it."""
    words = struct.unpack("<10I", bytes(m.s.cal))
    c = 0x4D4F5431
    for w in words:
        c = ((c << 5 | c >> 27) & 0xffffffff) ^ w
    return struct.pack("<11I", *words, c)


def test_start_up():
    c = Chip()
    c.main(60)
    pll = c.r(RCC + 12)
    hz = 12e6 / ((pll >> 4 & 15) + 1) * (pll >> 8 & 0x7f) / (2 * ((pll >> 25 & 3) + 1))
    assert hz == 170e6 and pll & 3 == 3 and c.r(RCC + 8) & 0xF3 == 3
    assert hz / 2 / c.r(TIM1 + 0x2C) == 40e3
    assert c.r(TIM1 + 0x44) >> 15 & 1 == 0, "transistors must stay off"
    assert c.driver == {2: 1, 3: 0x322, 4: 0x722, 5: 0x014, 6: 0x281}, c.driver
    assert c.r(GPIO["B"] + 0x14) >> 2 & 1, "driver chip awake"
    can = c.r(FDCAN + 0x1C)
    assert 170e6 / ((can >> 16 & 0x1ff) + 1) / (3 + (can >> 8 & 0xff) + (can & 0x7f)) == 1e6
    assert c.sent and c.sent[-1][0] == 0x101


def test_pins_match_the_board():
    c = Chip()
    c.main(1)
    text = (ROOT / "pcb/driver/design.py").read_text(encoding="utf8")
    net = {n: p for p, n in re.findall(r'"(P[A-G]\d+)": "(\w+)"', text[text.index("used ="):text.index('b.add("U2"')])}
    want = dict(IA=3, IB=3, IC=3, VBUS_SENSE=3, T_BOARD=3, T_MOTOR=3, INHA=(2, 6), INHB=(2, 6), INHC=(2, 6), INLA=(2, 6), INLB=(2, 6), INLC=(2, 4), FAULT=(2, 6), DRV_EN=1, DRV_CS=1,
                DRV_SCK=(2, 6), DRV_MISO=(2, 6), DRV_MOSI=(2, 6), ENC_CS=1, ENC_SCK=(2, 5), ENC_MISO=(2, 5), ENC_MOSI=(2, 5), CAN_RX=(2, 9), CAN_TX=(2, 9), LED_OK=1, LED_ERR=1)
    reset = {"A": 0xABFFFFFF, "B": 0xFFFFFEBF, "C": 0xFFFFFFFF}
    for n, f in want.items():
        port, k = net[n][1], int(net[n][2:])
        mode = (c.r(GPIO[port]) >> 2 * k) & 3
        if f == 3:                                             # untouched: the chip starts with analogue inputs
            assert mode == 0 and reset[port] >> 2 * k & 3 == 3, n
        else:
            assert mode == (f if isinstance(f, int) else f[0]), n
            if not isinstance(f, int):
                assert c.r(GPIO[port] + 0x20 + 4 * (k // 8)) >> 4 * (k % 8) & 15 == f[1], n
    adc = {"IA": 1, "IB": 2, "IC": 3, "VBUS_SENSE": 4, "T_MOTOR": 15, "T_BOARD": 12}
    j1, j2 = c.r(ADC1 + 0x4C), c.r(ADC2 + 0x4C)
    assert (j1 >> 9 & 31, j2 >> 9 & 31, j1 >> 15 & 31, j1 >> 21 & 31) == tuple(adc[n] for n in ("IA", "IB", "IC", "VBUS_SENSE")) and j1 & 3 == 2 and j2 & 3 == 0


def test_silent_driver_chip_stops_everything():
    c = Chip(driver_answers=False)
    c.main(3)
    assert FAULTS[c.state().fault] == "driver" and c.r(GPIO["C"] + 0x14) >> 10 & 1, "red light"


def test_crystal_failure_switches_off():
    c = Chip()
    c.main(2)
    c.w(TIM1 + 0x44, c.r(TIM1 + 0x44) | 1 << 15)
    assert not c.call("NMI_Handler"), "must wait for the watchdog"
    assert not c.r(TIM1 + 0x44) >> 15 & 1 and not c.r(GPIO["B"] + 0x14) >> 2 & 1


def test_calibration_survives_power_off():
    m = ready()
    c = Chip()
    c.main(2)
    assert not c.state().cal.valid
    c.u.mem_write(c.sym["motor"], bytes(m.s.cal))
    c.main(3)
    page = bytes(c.u.mem_read(SAVED, 2048))
    assert page[:44] == saved_by(m)
    c = Chip(saved=page)
    c.main(2)
    assert bytes(c.state().cal) == bytes(m.s.cal)
    c = Chip(saved=page[:18] + bytes([page[18] ^ 4]) + page[19:])
    c.main(2)
    assert not c.state().cal.valid, "a damaged copy must not be used"


def test_same_answers_as_on_this_computer():
    """The chip's program drives the simulated motor; the computer's copy sees the same readings and must agree."""
    m = ready()
    c = Chip(saved=saved_by(m))
    c.main(2)
    host, gaps = m.lib, []
    fresh = State()
    host.host_init(ct.byref(fresh))
    fresh.cal = m.s.cal
    ct.memmove(ct.byref(m.s), ct.byref(fresh), ct.sizeof(State))
    count = {}

    class Both:
        n = 0

        def __getattr__(self, name):
            return getattr(host, name)

        def host_step(self, s, i, o):
            host.host_step(s, i, o)
            ccr, on = c.step(i._obj)
            Both.n += 1
            if Both.n > 1:
                assert on == o._obj.on, Both.n
            if on:
                gaps.append(max(abs(ccr[k] - o._obj.duty[k] * 2125) for k in range(3)))
            for k in range(3):
                o._obj.duty[k] = ccr[k] / 2125
            o._obj.on = on

    m.lib = Both()
    m.run(.002)
    m.lib.host_command(ct.byref(m.s), bytes([2, 0, 0, 0]) + struct.pack("<f", 60), 8)
    c.can(2, 60)
    c.main(1)
    m.run(.06)
    assert abs(m.omega - 60) < 3, m.omega
    # One step of 2125 is rounding. A rare larger gap comes from the square root in the braking current, which magnifies rounding near zero.
    gaps.sort()
    assert gaps[int(.99 * len(gaps))] < 1.5 and gaps[-1] < 20, "duty differs by %.1f, at worst %.1f, of 2125 steps" % (gaps[int(.99 * len(gaps))], gaps[-1])
    # How long one step takes on the chip
    kinds = {}

    def tally(u, a, size, _):
        op = bytes(u.mem_read(a, 4))
        h1, h2 = struct.unpack("<HH", op)
        kind = "divide" if h1 & 0xffb0 == 0xee80 and h2 & 0xe00 == 0xa00 else "other"
        count[kind] = count.get(kind, 0) + 1
    h = c.u.hook_add(UC_HOOK_CODE, tally)
    c.u.ctl_flush_tb()
    for _ in range(20):
        count.clear()
        assert c.call("ADC1_2_IRQHandler")
        kinds = max(kinds, dict(count), key=lambda q: sum(q.values()))
        c.call("ADC1_2_IRQHandler")
    c.u.hook_del(h)
    cycles = 2 * kinds["other"] + 14 * kinds.get("divide", 0)  # cautious: 2 cycles for each instruction
    us = cycles / 170 + 3.6                                    # and the encoder message
    assert us < 25, "%.1f us" % us
    return "one step takes about %.0f of the 25 us available" % us
