"""The motor, its driver board and its sensors, run by the board's own control code.

MuJoCo moves the shaft and its load. The windings, transistors, supply and sensors are worked out here, 80,000 times a second.
The control code is firmware/control/motor.c, compiled for this computer, and sees only what the real processor would: raw counts.

    from motor_sim import Motor
    m = Motor(load_inertia=1e-4); m.calibrate(); m.speed(100); m.run(0.5)
"""
import ctypes as ct
import hashlib
import json
import math
import os
import pickle
import shutil
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MAG = json.loads((ROOT / "sim/results/magnetics.json").read_text())
LOSS = json.loads((ROOT / "sim/results/losses.json").read_text())
SENSE = json.loads((ROOT / "pcb/driver/sense.json").read_text())
PP, FLUX, R80, L = 7, MAG["flux_linkage_mWb"] * 1e-3, MAG["phase_resistance_80C_ohm"], LOSS["inductance_q_mH"] * 1e-3
KT = 1.5 * PP * FLUX
HZ, SUB = 20000, 4
T, DT = 1 / HZ, 1 / HZ / SUB
F_PWM, DEAD, R_FET, SHUNT = 40e3, 100e-9, 9.9e-3 * 1.6, 5e-3
AMPS_PER_COUNT, VOLTS_PER_COUNT = 3.3 / 4096 / (20 * SHUNT), 3.3 / 4096 * 11
C_SUPPLY = 9 * 10e-6 * .55 + 3 * 47e-6
TAU = 2 * math.pi
MODES = ["off", "torque", "speed", "position", "calibrate", "fault"]
FAULTS = ["none", "current", "supply", "encoder", "hot", "driver", "calibration", "not calibrated"]


def drag():
    """Core and magnet losses felt as a brake: a constant part and one that grows with speed (Nm, Nm s)."""
    p = {q["rpm"]: q for q in LOSS["points"] if q["amps_peak"] == 5}
    t = [(p[n]["steel_W"] + p[n]["magnets_W"] + p[n]["rotor_ring_W"]) / (n / 60 * TAU) for n in (1000, 2000)]
    slope = (t[1] - t[0]) / (1000 / 60 * TAU)
    return t[0] - slope * 1000 / 60 * TAU, slope


class Cal(ct.Structure):
    _fields_ = [("valid", ct.c_uint32), ("current_zero", ct.c_float * 3), ("angle_zero", ct.c_float), ("direction", ct.c_float), ("wave", ct.c_float * 4)]


class State(ct.Structure):
    _fields_ = [("cal", Cal), ("mode", ct.c_int), ("fault", ct.c_int)] + \
        [(n, ct.c_float) for n in "torque_ref speed_ref position_ref inertia current_limit accel_limit speed_limit".split()] + [("turns", ct.c_int32)] + \
        [(n, ct.c_float) for n in "angle speed position id iq vd vq iq_ref id_ref torque supply int_d int_q int_speed speed_cmd heat_share push".split()] + \
        [("duty", ct.c_float * 3), ("sum", ct.c_float * 3), ("work", ct.c_float * 6), ("last_e", ct.c_float), ("cal_from", ct.c_float)] + \
        [(n, ct.c_uint32) for n in "tick cal_step cal_tick bad_angles bad_currents bad_sums".split()] + [("started", ct.c_uint8)]


class Input(ct.Structure):
    _fields_ = [("current", ct.c_uint16 * 3), ("supply", ct.c_uint16), ("angle", ct.c_uint16), ("angle_ok", ct.c_uint8), ("driver_ok", ct.c_uint8)]


class Output(ct.Structure):
    _fields_ = [("duty", ct.c_float * 3), ("on", ct.c_uint8)]


def library():
    """Compile the control code for this computer when it has changed."""
    src = [ROOT / "firmware/tests/host.c", ROOT / "firmware/control/motor.c", ROOT / "firmware/control/motor.h", ROOT / "firmware/control/commands.c", ROOT / "firmware/control/commands.h"]
    lib = ROOT / "sim/out" / ("motor.dll" if os.name == "nt" else "motor.so")
    lib.parent.mkdir(exist_ok=True)
    if not lib.exists() or lib.stat().st_mtime < max(s.stat().st_mtime for s in src):
        cc = [shutil.which("gcc")] if shutil.which("gcc") else [sys.executable, "-m", "ziglang", "cc"]
        tmp = lib.with_name("%d-%s" % (os.getpid(), lib.name))
        subprocess.run([*cc, "-O2", "-Wall", "-Wextra", "-Werror", "-fPIC" if os.name != "nt" else "-O2", "-shared", "-o", str(tmp), str(src[0])], check=True)
        try:
            tmp.replace(lib)
        except OSError:                                        # another process is using it, so it has just made the same file
            tmp.unlink()
    d = ct.CDLL(str(lib))
    for n in ("torque", "speed", "position"):
        getattr(d, "host_" + n).argtypes = [ct.POINTER(State), ct.c_float]
    d.host_temperature.argtypes = [ct.POINTER(State), ct.c_float, ct.c_float]
    for n, a in (("sine", 1), ("angle_of", 2), ("root", 1)):
        f = getattr(d, "host_" + n)
        f.argtypes, f.restype = [ct.c_float] * a, ct.c_float
    d.host_celsius.restype = ct.c_float
    assert d.host_size() == ct.sizeof(State), "State does not match motor.h"
    return d


class Motor:
    """perfect: ideal sensors. swapped: two motor wires crossed. drive: the supply can also take energy back."""

    def __init__(self, load_inertia=0., arm=None, perfect=False, swapped=False, seed=1, winding_C=80, volts=24., absorbs=False, visual=False, sensor=1.):
        self.rng = np.random.default_rng(seed)
        self.lib, self.s, self.i, self.o = library(), State(), Input(), Output()
        self.lib.host_init(ct.byref(self.s))
        spec = mujoco.MjSpec.from_file(str(ROOT / "sim/model/motor.xml"))
        spec.option.timestep = T
        rotor = spec.body("rotor")
        if visual:
            spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[.957, .941, .918], rgb2=[.957, .941, .918], width=64, height=384)
            for p, k in (((.3, -.6, .5), .6), ((-.4, -.5, .1), .35)):
                spec.worldbody.add_light(pos=p, dir=[-x for x in p], diffuse=[k] * 3, specular=[.2] * 3, castshadow=False)
        else:
            for g in list(spec.geoms):
                spec.delete(g)
            for g in list(spec.meshes):
                spec.delete(g)
        if load_inertia:                                       # a steel disc on the shaft
            r = .04
            mass = 2 * load_inertia / r ** 2
            rotor.add_geom(name="load", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[r, max(.002, mass / 7850 / math.pi / r ** 2 / 2), 0], pos=[0, 0, .047], mass=mass, contype=0, conaffinity=0, rgba=[.6, .62, .65, 1])
        if arm:                                                # length (m), weight at its end (kg); the shaft lies flat, so gravity pulls on it
            n, w = arm
            spec.body("motor").quat = [math.sqrt(.5), math.sqrt(.5), 0, 0]
            rotor.add_geom(name="arm", type=mujoco.mjtGeom.mjGEOM_BOX, size=[n / 2, .006, .003], pos=[n / 2, 0, .047], mass=.02, contype=0, conaffinity=0, rgba=[.69, .41, .2, 1])
            rotor.add_geom(name="weight", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[.016, .012, 0], pos=[n, 0, .047], mass=w, contype=0, conaffinity=0, rgba=[.2, .21, .23, 1])
        coulomb, viscous = drag()
        j = spec.joint("shaft")
        j.frictionloss = coulomb
        j.damping = np.array([viscous, 0, 0]) if np.ndim(j.damping) else viscous
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        self.inertia = float(self.m.dof_M0[0])
        self.s.inertia = self.inertia
        self.R = R80 * (1 + .00393 * (winding_C - 80)) + R_FET + SHUNT
        self.dead = DEAD
        self.volts, self.v, self.absorbs = volts, volts, absorbs
        self.ia = self.ib = 0.                                 # winding currents in the two fixed directions
        self.duty, self.on = (0., 0., 0.), 0
        self.duty_out = self.duty
        self.swapped, self.perfect = swapped, perfect
        k = 0. if perfect else sensor
        g = SENSE["gain_error_pct"]
        self.gain = [1 + k * (g[p] / 100 + self.rng.normal(0, .005) + .01) for p in "ABC"]       # layout, resistor and amplifier
        self.zero = [2048 + k * self.rng.normal(0, 15) for _ in range(3)]
        self.noise_i, self.noise_a = 2. * k, math.radians(.068) * k
        self.wave = [(math.radians(.5) * k, self.rng.uniform(0, TAU)), (math.radians(.25) * k, self.rng.uniform(0, TAU))]      # up to 0.75 degree off
        self.mount = self.rng.uniform(0, TAU)                  # where the encoder magnet happens to sit
        self.old_angle = self.sensor_angle()
        self.lost, self.driver_ok = 0., 1                      # share of encoder messages lost
        self.load = 0.                                         # outside torque on the shaft (Nm)
        self.time, self.log, self.every, self.loss_J = 0., [], 10, 0.

    @property
    def theta(self):
        return float(self.d.qpos[0])

    @property
    def omega(self):
        return float(self.d.qvel[0])

    def sensor_angle(self):
        a = self.d.qpos[0] + self.mount
        for n, (size, ph) in enumerate(self.wave, 1):
            a += size * math.sin(n * self.d.qpos[0] + ph)
        return a

    def truth(self):
        """Real shaft angle on the scale the control code uses, so the two can be compared."""
        return self.theta + self.mount

    def step(self):
        s3 = math.sqrt(3) / 2
        i = (self.ia, -.5 * self.ia + s3 * self.ib, -.5 * self.ia - s3 * self.ib)
        rnd = self.rng.standard_normal(4)
        order = (0, 2, 1) if self.swapped else (0, 1, 2)       # which winding each output of the board feeds
        for k in range(3):
            if self.duty_out[k] > .92 and self.on:             # pause too short: the amplifier has not settled, so the reading is useless
                self.i.current[k] = 3000
                continue
            self.i.current[k] = min(4095, max(0, round(self.zero[k] + self.gain[k] * i[order[k]] / AMPS_PER_COUNT + self.noise_i * rnd[k])))
        self.i.supply = min(4095, max(0, round(self.v / VOLTS_PER_COUNT)))
        w = self.omega
        a = self.old_angle + w * 1.8e-6 + self.noise_a * rnd[3]
        self.i.angle = int(a / TAU * 16384) % 16384 if a >= 0 else (int(math.floor(a / TAU * 16384)) % 16384)
        self.i.angle_ok = 0 if self.lost and self.rng.random() < self.lost else 1
        self.i.driver_ok = self.driver_ok
        self.old_angle = self.sensor_angle()
        self.lib.host_step(ct.byref(self.s), ct.byref(self.i), ct.byref(self.o))
        new = tuple(self.o.duty), self.o.on
        self.duty_out = new[0]
        if self.swapped:
            new = (new[0][0], new[0][2], new[0][1]), new[1]
        th = PP * self.theta
        we = PP * w
        torque = 0.
        for n in range(SUB):
            if n == 3:                                         # the board loads new voltages 0.75 steps after reading the currents
                self.duty, self.on = new
            d, on = self.duty, self.on
            t = th + we * DT * (n + .5)
            c, s = math.cos(t), math.sin(t)
            i = (self.ia, -.5 * self.ia + s3 * self.ib, -.5 * self.ia - s3 * self.ib)
            if on:                                             # switching pause: each wire loses a little voltage against its current
                u = [self.v * (d[k] - self.dead * F_PWM * max(-1., min(1., i[k] / .2))) for k in range(3)]
            elif max(map(abs, i)) > .01:                       # all off: current dies through the diodes
                u = [-self.v / 2 * max(-1., min(1., i[k] / .5)) for k in range(3)]
            else:
                u = None
            if u is None:
                self.ia = self.ib = 0.
                power = 0.
            else:
                m = sum(u) / 3
                va, vb = u[0] - m, (u[1] - u[2]) / math.sqrt(3)
                ea, eb = -we * FLUX * s, we * FLUX * c
                k = math.exp(-self.R * DT / L)
                self.ia = self.ia * k + (va - ea) / self.R * (1 - k)
                self.ib = self.ib * k + (vb - eb) / self.R * (1 - k)
                power = 1.5 * (va * self.ia + vb * self.ib)
                self.loss_J += 1.5 * self.R * (self.ia ** 2 + self.ib ** 2) * DT
            out = (power + 2.) / self.v                        # the board itself uses about 2 W
            v = (self.v * C_SUPPLY / DT + self.volts / .05 - out) / (C_SUPPLY / DT + 1 / .05)
            self.v = v if v < self.volts or self.absorbs else self.v - out * DT / C_SUPPLY
            if self.v < self.volts and v >= self.volts:
                self.v = self.volts
            iq = self.ib * c - self.ia * s
            torque += KT * iq * (1 + .0066 * math.cos(6 * t)) / SUB
        torque += 1.18e-3 * math.sin(12 * th)                  # cogging
        self.torque = torque
        self.d.ctrl[0] = torque
        self.d.qfrc_applied[0] = self.load
        mujoco.mj_step(self.m, self.d)
        self.time += T

    def run(self, seconds, each=None):
        for n in range(round(seconds * HZ)):
            if each:
                each(self)
            self.step()
            if n % self.every == 0:
                q = self.s
                self.log.append((self.time, self.truth(), self.omega, self.torque, q.position, q.speed, q.iq * q.cal.direction, q.id, self.v, q.mode, q.speed_cmd, q.position_ref, q.torque_ref))
        return self

    def calibrate(self):
        self.lib.host_calibrate(ct.byref(self.s))
        n = 0
        while self.s.mode == 4 and n < 10 * HZ:
            self.step()
            n += 1
        self.line_up()
        return self.s.mode == 0 and bool(self.s.cal.valid)

    def line_up(self):
        """The board counts its first turn from wherever it woke up: line its scale up with the real angle, and start the clock."""
        self.mount += TAU * round((self.s.position - self.truth()) / TAU)
        self.old_angle = self.sensor_angle()
        self.time, self.log = 0., []

    def torque_cmd(self, v):
        return self.lib.host_torque(ct.byref(self.s), v)

    def speed(self, v):
        return self.lib.host_speed(ct.byref(self.s), v)

    def position(self, v):
        return self.lib.host_position(ct.byref(self.s), v)

    @staticmethod
    def drag_at(w):
        a, b = drag()
        return a + b * w

    def off(self):
        self.lib.host_off(ct.byref(self.s))

    def temperature(self, winding, board):
        self.lib.host_temperature(ct.byref(self.s), winding, board)

    def data(self):
        a = np.array(self.log)
        return dict(zip("t angle speed torque angle_seen speed_seen iq id volts mode speed_cmd position_ref torque_ref".split(), a.T))


def ready(**k):
    """A calibrated motor. The result is saved in sim/out and reused until the code or the model changes, because calibrating takes 10 s."""
    m = Motor(**k)
    sources = [*sorted((ROOT / "firmware/control").glob("*")), Path(__file__), ROOT / "sim/model/motor.xml", ROOT / "sim/results/magnetics.json", ROOT / "sim/results/losses.json", ROOT / "pcb/driver/sense.json"]
    key = hashlib.sha1(b"".join(f.read_bytes() for f in sources) + repr(sorted(k.items())).encode()).hexdigest()[:16]
    store = ROOT / "sim/out" / ("calibration-%s.pickle" % key)
    if store.exists():
        cal, m.d.qpos[0] = pickle.loads(store.read_bytes())
        ct.memmove(ct.byref(m.s.cal), cal, ct.sizeof(m.s.cal))
        m.old_angle = m.sensor_angle()
        m.run(.005)
        m.line_up()
        return m
    assert m.calibrate(), "calibration failed: " + FAULTS[m.s.fault]
    part = store.with_suffix(".%d" % os.getpid())
    part.write_bytes(pickle.dumps((bytes(m.s.cal), m.theta)))
    try:
        part.replace(store)
    except OSError:                                            # another process has just saved the same result
        part.unlink()
    return ready(**k)                                          # start from the saved copy, so a first run gives the same numbers as later ones
