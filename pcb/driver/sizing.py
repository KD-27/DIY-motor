"""Check the driver board's main parts by calculation, before drawing it.

    python pcb/driver/sizing.py

Writes sizing.json. Limits come from the datasheets listed in README.md.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
out = {}

# Motor, from sim/results (peak phase current, 24 V)
V, L, R, FLUX, PAIRS = 24.0, 0.121e-3, 0.1076, 6.23e-3, 7
F = 40e3                       # PWM frequency

# --- Current sensing: driver's amplifier, both directions around half of 3.3 V, usable to 0.25 V from each end
SHUNT, GAIN, VREF = 5e-3, 20, 3.3
rng = (VREF / 2 - 0.25) / (GAIN * SHUNT)
out["current_sensing"] = dict(range_A=round(rng, 1), step_mA=round(VREF / 4096 / (GAIN * SHUNT) * 1e3, 1),
                              shunt_drop_mV_at_8A=8 * SHUNT * 1e3, shunt_loss_W_at_8A=round(8 ** 2 / 2 * SHUNT, 2))

# --- Losses and DC link ripple: one electrical turn, switched in steps
RON = 9.9e-3 * 1.6             # CSD18543Q3A worst case, times 1.6 for a hot transistor (assumed)
QRR, QOSS, QG, DEAD, VSD = 37e-9, 24e-9, 14.5e-9, 100e-9, 1.0
T_EDGE = 40e-9                 # voltage and current overlap at each edge, slow gate drive (assumed)
C_LINK = 9 * 10e-6 * 0.55 + 3 * 47e-6      # ceramics keep about 55% at 24 V (assumed)


def inverter(ipk, rpm):
    we = rpm / 60 * 2 * math.pi * PAIRS
    vq, vd = R * ipk + we * FLUX, -we * L * ipk
    n, m = 240, 200                                 # PWM periods per turn, steps per period
    th = np.repeat(np.arange(n) / n * 2 * np.pi, m)
    tri = np.abs(np.tile((np.arange(m) + .5) / m, n) * 2 - 1)
    ph = np.stack([th - k * 2 * np.pi / 3 for k in range(3)])
    i = -ipk * np.sin(ph)
    u = vd * np.cos(ph) - vq * np.sin(ph)
    u = u - (u.max(0) + u.min(0)) / 2
    d = u / V + .5
    s = d > tri
    link = (s * i).sum(0)
    ac = link - link.reshape(n, m).mean(1).repeat(m)
    q = np.cumsum(ac.reshape(n, m), 1) / m / F
    irms = ipk / math.sqrt(2)
    conduction = 3 * irms ** 2 * RON
    iav = 2 / math.pi * ipk
    switching = 3 * F * (V * iav * T_EDGE + V * QRR + V * QOSS)
    dead = 3 * F * 2 * DEAD * VSD * iav
    sense = float((3 * (~s[0]) * i[0] ** 2).mean() * SHUNT)
    return dict(supply_A=round(float(link.mean()), 2), modulation=round(float(d.max()), 2),
                transistors_W=round(conduction + switching + dead, 2), of_which_conduction_W=round(conduction, 2), shunts_W=round(sense, 2),
                gate_drive_W=round(6 * QG * F * V * 1.5, 2), link_ripple_A_rms=round(float(ac.std()), 2),
                link_ripple_V_pp=round(float((q.max(1) - q.min(1)).max() / C_LINK), 2))


out["pwm_kHz"] = F / 1e3
out["phase_current_ripple_A_pp"] = round(V / (4 * L * F) * .5, 2)
out["5 A, 2000 rpm"], out["8 A, 2000 rpm"] = inverter(5, 2000), inverter(8, 2000)
integrated = 0.095 * 1.0                            # DRV8316R: high plus low side, typical at 25 C
out["8 A, 2000 rpm"]["single_chip_driver_conduction_W"] = round(3 * (8 / math.sqrt(2)) ** 2 * integrated / 2, 2)
gate_mA = QG * F * 3 * 1e3
out["gate_supply"] = dict(needed_mA_per_side=round(gate_mA, 1), limit_mA=25)

# --- 3.3 V supply inside the driver chip
VIN, VO, FSW, IND = 28.0, 0.765 * (1 + 33 / 10), 700e3, 22e-6
load = dict(processor=60, encoder=15, can=60, driver_reference=3, leds=3)      # mA; processor and CAN are generous guesses
rip = (VIN - VO) * VO / VIN / IND / FSW
out["supply_3v3"] = dict(volts=round(VO, 2), low=round(.747 * (1 + 33 * .99 / 10.1), 2), high=round(.782 * (1 + 33 * 1.01 / 9.9), 2),
                         load_mA=sum(load.values()), limit_mA=600, inductor_peak_A=round(sum(load.values()) / 1e3 + rip / 2, 2))

# --- How the ripple current splits between ceramic and hybrid capacitors, at twice the PWM frequency
w = 2 * math.pi * 2 * F
zc, zh = 1 / (1j * w * 9 * 10e-6 * .55), 0.060 / 3 + 1 / (1j * w * 3 * 47e-6)
out["hybrid_capacitors"] = dict(ripple_A_each_at_8A=round(out["8 A, 2000 rpm"]["link_ripple_A_rms"] * abs(zc / (zc + zh)) / 3, 2), limit_A_each=0.9)

# --- Crystal: the processor starts it reliably below 1.5 mA/V
def gm(f, esr, cl, c0=5e-12):
    return round(4 * esr * (2 * math.pi * f) ** 2 * (c0 + cl) ** 2 * 1e3, 2)


out["crystal_gm_mA_per_V"] = dict(limit=1.5, chosen_12MHz_12pF=gm(12e6, 100, 12e-12), rejected_16MHz_18pF=gm(16e6, 70, 18e-12))

# --- Encoder magnet: 6 x 2.5 mm, magnetised across, chip face 1 mm away, sensor just under the chip's face
def bz(gap, br, rad=3e-3, h=2.5e-3, r=1.1e-3):
    p = (np.arange(720) + .5) / 720 * 2 * np.pi
    z = (np.arange(200) + .5) / 200 * h
    p, z = np.meshgrid(p, z)
    dx, dy, dz = r - rad * np.cos(p), -rad * np.sin(p), gap + z
    dA = rad * 2 * np.pi / 720 * h / 200
    return abs(float((br * np.cos(p) * dz / (dx ** 2 + dy ** 2 + dz ** 2) ** 1.5).sum() * dA / 4 / np.pi))


DEPTH = (0.236e-3, 0.306e-3)
out["encoder_field_mT"] = {"%s, gap %.1f mm" % (g, a): round(bz(a * 1e-3 + sum(DEPTH) / 2, b) * 1e3, 1)
                           for g, b in (("N35", 1.19), ("N35 at 100 C", 1.19 * .904)) for a in (0.7, 1.0, 1.3, 1.5, 2.0)}
far = 0.05
check = bz(far, 1.19, r=1e-3)                        # far away it must match a point magnet
m = 1.19 / (4e-7 * math.pi) * math.pi * 3e-3 ** 2 * 2.5e-3
zc = far + 1.25e-3
dip = 1e-7 * 3 * m * 1e-3 * zc / (zc ** 2 + 1e-6) ** 2.5
out["encoder_field_check"] = round(check / dip, 3)

if __name__ == "__main__":
    json.dump(out, open(os.path.join(HERE, "sizing.json"), "w"), indent=1)
    print(json.dumps(out, indent=1))
