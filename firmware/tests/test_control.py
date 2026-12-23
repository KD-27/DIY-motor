"""Tests the control code on a computer, driving the simulated motor. Run all: python firmware/tests/run.py"""
import ctypes as ct
import hashlib
import math
import os
import pickle
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
from motor_sim import FAULTS, HZ, KT, MODES, PP, TAU, Motor  # noqa: E402

DEG = math.degrees


def ready(**k):
    """A calibrated motor. The calibration tests run the real thing; the others share one saved result to save time."""
    m = Motor(**k)
    sources = sorted([*(ROOT / "firmware/control").glob("*"), ROOT / "sim/motor_sim.py"])
    key = hashlib.sha1(b"".join(f.read_bytes() for f in sources) + repr(sorted(k.items())).encode()).hexdigest()[:16]
    store = ROOT / "sim/out" / ("calibration-%s.pickle" % key)
    if store.exists():
        cal, m.d.qpos[0] = pickle.loads(store.read_bytes())
        ct.memmove(ct.byref(m.s.cal), cal, ct.sizeof(m.s.cal))
        m.old_angle = m.sensor_angle()
        m.run(.002)
        m.mount += TAU * round((m.s.position - m.truth()) / TAU)
        m.old_angle = m.sensor_angle()
        m.time, m.log = 0., []
        return m
    assert m.calibrate(), "calibration failed: " + FAULTS[m.s.fault]
    part = store.with_suffix(".%d" % os.getpid())
    part.write_bytes(pickle.dumps((bytes(m.s.cal), m.theta)))
    try:
        part.replace(store)
    except OSError:                                            # another test has just saved the same result
        part.unlink()
    return m


def wrap(a):
    return (a + math.pi) % TAU - math.pi


def zero_error(m):
    """How far the controller's idea of the rotor's angle is from the truth, in electrical degrees, worst over a turn."""
    worst = 0
    for t in np.linspace(0, TAU, 90, endpoint=False):
        m.d.qpos[0] = t
        raw, w, d = m.sensor_angle(), m.s.cal.wave, m.s.cal.direction
        seen = raw + w[0] * math.cos(raw) + w[1] * math.sin(raw) + w[2] * math.cos(2 * raw) + w[3] * math.sin(2 * raw)
        true = PP * t if d > 0 else -PP * t                    # crossed wires: the field turns the other way
        worst = max(worst, abs(DEG(wrap(d * PP * seen + m.s.cal.angle_zero - true))))
    return worst


def test_maths():
    m = Motor()
    for a in np.linspace(-20, 20, 4001):
        assert abs(m.lib.host_sine(a) - math.sin(a)) < 2e-5
    for a in np.linspace(-3.14, 3.14, 1001):
        assert abs(m.lib.host_angle_of(math.sin(a) * 3, math.cos(a) * 3) - a) < 2e-4
    for x in np.logspace(-6, 6, 200):
        assert abs(m.lib.host_root(x) / math.sqrt(x) - 1) < 1e-5


def check_calibration(seed, swapped):
    m = Motor(seed=seed, swapped=swapped)
    assert m.calibrate(), FAULTS[m.s.fault]
    e = zero_error(m)
    assert e < 3, "encoder zero is %.1f electrical degrees off" % e


def test_calibration_1(): check_calibration(1, False)
def test_calibration_2(): check_calibration(2, False)
def test_calibration_3(): check_calibration(3, False)
def test_calibration_wires_crossed_1(): check_calibration(4, True)
def test_calibration_wires_crossed_2(): check_calibration(5, True)


def test_calibration_notices_a_held_shaft():
    m = Motor()
    m.m.dof_frictionloss[0] = .6
    assert not m.calibrate() and FAULTS[m.s.fault] == "calibration"


def check_torque(swapped):
    m = ready(swapped=swapped)
    m.m.dof_frictionloss[0] = 5                                 # clamp the shaft
    m.every = 1
    for want in (.3, -.3):
        n = len(m.log)
        assert m.torque_cmd(want)
        m.run(.02)
        t = m.data()["torque"][n:]
        assert abs(t[200:].mean() - want) < .05 * .3, t[200:].mean()
        assert abs(t[20:40].mean() - want) < .15 * .3, "still %.3f Nm after 1 to 2 ms" % t[20:40].mean()
        assert max(abs(t)) < .3 * 1.25


def test_torque(): check_torque(False)
def test_torque_wires_crossed(): check_torque(True)


def test_speed():
    m = ready()
    for w in (100, -60, 5):
        n = len(m.log)
        m.speed(w)
        m.run(.45)
        v = m.data()["speed"][n:]
        assert abs(v[-200:].mean() - w) < .3, v[-200:].mean()
        assert (v * np.sign(w)).max() < max(abs(w) * 1.05, abs(w) + 3), "overshoot to %.1f" % (v * np.sign(w)).max()


def test_hard_braking_spares_the_supply():
    m = ready(load_inertia=3e-4)
    m.speed(250)
    m.run(.5)
    m.speed(-250)
    m.run(.6)
    assert m.data()["volts"].max() < 26, m.data()["volts"].max()
    assert m.s.mode == MODES.index("speed") and m.omega < 150


def test_position():
    m = ready()
    start = m.s.position
    m.position(start)
    m.run(.05)
    for turns in (.25, 3, -2):
        n = len(m.log)
        m.position(start + turns * TAU)
        m.run(.7)
        d = m.data()
        gap = (d["angle"] - (start + turns * TAU))[n:]
        assert abs(np.degrees(gap[-200:]).mean()) < 1, np.degrees(gap[-200:]).mean()
        assert np.degrees((gap * np.sign(gap[0])).min()) > -4, "overshoot"
    m.load = .25
    m.run(.3)
    assert abs(DEG(m.truth() - m.s.position_ref)) < 1.2


def stops(m, fault):
    m.run(.02)
    assert FAULTS[m.s.fault] == fault, FAULTS[m.s.fault]
    assert not m.on and m.s.mode == MODES.index("fault")
    assert not m.speed(10), "must not run before the fault is cleared"
    m.off()
    assert m.s.mode == 0


def test_refuses_without_calibration():
    m = Motor()
    assert not m.speed(10)
    stops(m, "not calibrated")


def test_fault_encoder_lost():
    m = ready()
    m.speed(100)
    m.run(.1)
    m.lost = 1
    stops(m, "encoder")


def test_some_lost_encoder_messages_do_no_harm():
    m = ready()
    m.speed(100)
    m.lost = .02
    m.run(.3)
    assert m.s.mode == 2 and abs(m.omega - 100) < 2


def test_fault_supply():
    m = ready()
    m.speed(50)
    m.run(.05)
    m.volts = m.v = 8.
    stops(m, "supply")


def test_fault_driver():
    m = ready()
    m.speed(50)
    m.run(.05)
    m.driver_ok = 0
    stops(m, "driver")


def test_fault_current():
    m = ready()
    m.speed(50)
    m.run(.05)
    m.gain[0], m.zero[0] = 0, 4000                             # one sensor reads 15 A whatever happens
    stops(m, "current")


def test_fault_current_sensor_silent():
    m = ready()
    m.m.dof_frictionloss[0] = 5
    m.torque_cmd(.3)
    m.run(.01)
    m.gain[1] = 0                                              # one sensor always reads 0 A
    m.run(.01)
    m.torque_cmd(-.3)
    stops(m, "current")


def test_heat():
    m = ready()
    m.m.dof_frictionloss[0] = 5
    m.torque_cmd(.5)
    m.run(.01)
    assert m.torque > .45
    m.temperature(115, 60)
    m.run(.01)
    assert abs(m.torque - .5 * 8 * KT) < .03, m.torque          # half the full current is left
    m.temperature(60, 140)
    stops(m, "hot")


def command(m, what, value=0., length=8):
    return m.lib.host_command(ct.byref(m.s), bytes([what, 0, 0, 0]) + struct.pack("<f", value), length)


def test_commands():
    m = ready()
    assert command(m, 2, 40.) and m.s.mode == 2 and abs(m.s.speed_ref - 40) < 1e-6
    assert not command(m, 2, float("nan")) and not command(m, 2, float("inf")) and not command(m, 9, 1.) and not command(m, 2, 1., 5)
    assert not command(m, 4), "must not calibrate while running"
    m.run(.2)
    b = (ct.c_uint8 * 8)()
    m.lib.host_status(ct.byref(m.s), b)
    state, volts, torque, speed, angle = struct.unpack("<BBhhH", bytes(b))
    assert state == 2 and abs(volts / 5 - 24) < .5 and abs(speed / 50 - 40) < 2 and abs(torque / 1000) < .1
    assert abs(wrap(angle / 65536 * TAU - m.s.angle)) < 1e-3
    m.lib.host_watch(ct.byref(m.s), 4000)
    assert m.s.mode == 2
    m.lib.host_watch(ct.byref(m.s), 6000)
    assert m.s.mode == 0, "must let go when commands stop"


def test_temperature_sensor():
    m = Motor()
    for t in range(-15, 135, 5):
        r = 10e3 * math.exp(3380 * (1 / (t + 273.15) - 1 / 298.15))
        got = m.lib.host_celsius(round(4096 * r / (r + 10e3)))
        assert abs(got - t) < 2.5, (t, got)
    assert m.lib.host_celsius(4090) > 150 and m.lib.host_celsius(3) > 150


def test_encoder_messages():
    m = Motor()
    a = ct.c_uint16()
    for v in (0, 1, 5000, 16383):
        f = v | (bin(v).count("1") & 1) << 15
        assert m.lib.host_encoder(f, ct.byref(a)) and a.value == v
        assert not m.lib.host_encoder(f ^ 1 << 3, ct.byref(a))
    assert not m.lib.host_encoder(0xFFFF, ct.byref(a)), "an unplugged encoder reads all ones"
