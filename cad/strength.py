"""Checks the strength, movement and vibration of the turning parts with CalculiX.

Run cad/motor.py first, then:  python cad/strength.py
Needs the Python package gmsh, and the ccx program that comes with FreeCAD. Writes cad/strength.json.

The shaft, bell and ring are treated as bonded together. The bearings are rigid but let the shaft tilt.
Units: mm, N, tonne, s, MPa.
"""
import glob
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
BIN = Path(glob.glob(os.path.expandvars(r"%LOCALAPPDATA%\Programs\FreeCAD*\bin"))[-1])

MAGNETS_G = 39.42                      # their weight is added to the ring
MATS = {                               # E (MPa), Poisson, density (t/mm3), yield (MPa)
    "SHAFT": (193e3, 0.29, 7.9e-9, 205, "stainless steel 304"),
    "BELL": (69e3, 0.33, 2.7e-9, 240, "aluminium 6061-T6"),
    "RING": (205e3, 0.29, 7.85e-9, 370, "steel 1018")}
TOP_SPEED = 2900
CASES = {
    "side_load_on_shaft": "30 N sideways, 5 mm from the shaft end",
    "magnetic_pull": "20 N sideways on the ring",
    "peak_torque": "1.57 Nm, three times the 8 A torque",
    "overspeed": "4350 rpm, 1.5 times top speed"}


def mesh(work, size, curve):
    geo = work / "rotor.geo"
    geo.write_text(f'''SetFactory("OpenCASCADE");
Merge "{(HERE / "out/rotor.step").as_posix()}";
BooleanFragments{{ Volume{{:}}; Delete; }}{{}}
Mesh.CharacteristicLengthMax = {size}; Mesh.CharacteristicLengthMin = 0.5;
Mesh.CharacteristicLengthFromCurvature = {curve}; Mesh.ElementOrder = 2; Mesh.SecondOrderLinear = 0;
Mesh.HighOrderOptimize = 2; Mesh.Optimize = 1; Mesh.SaveAll = 1;
''')
    code = ("import gmsh, sys; gmsh.initialize(['gmsh', '-v', '1']); gmsh.open(sys.argv[1]); "
            "gmsh.model.mesh.generate(3); gmsh.write(sys.argv[2]); gmsh.finalize()")
    subprocess.run([sys.executable, "-c", code, geo, work / "rotor.inp"], check=True, cwd=work)
    nodes, tets, mode = {}, [], ""
    for line in (work / "rotor.inp").read_text().splitlines():
        if line.startswith("*"):
            mode = "n" if line.upper().startswith("*NODE") else "t" if "C3D10" in line.upper() else ""
        elif mode:
            v = [x for x in line.split(",") if x.strip()]
            if mode == "n":
                nodes[int(v[0])] = [float(x) for x in v[1:4]]
            else:
                tets.append([int(x) for x in v])
    used = {n for t in tets for n in t[1:]}
    return {n: np.array(nodes[n]) for n in used}, tets


def lines(ids, n=12):
    ids = [str(i) for i in ids]
    return "\n".join(", ".join(ids[i:i + n]) for i in range(0, len(ids), n))


def solve(work, name, head, step, part_of):
    d = work / name
    d.mkdir()
    (d / "job.inp").write_text(head + step)
    env = dict(os.environ, OMP_NUM_THREADS="2")
    r = subprocess.run([BIN / "ccx.exe", "-i", "job"], cwd=d, capture_output=True, text=True, env=env)
    if "*ERROR" in r.stdout or not (d / "job.frd").exists():
        raise RuntimeError(r.stdout[-1500:])
    if name == "vibration":
        rows = re.findall(r"^\s+(\d+)\s+(\S+)\s+(\S+)\s+(\S+)\s+\S+\s*$", (d / "job.dat").read_text(), re.M)
        return [float(x[3]) for x in rows[:8]]
    disp, stress, mode = {}, {}, None
    for s in (d / "job.frd").read_text().splitlines():
        if s.startswith(" -4"):
            mode = {"DISP": disp, "STRESS": stress}.get(s.split()[1])
        elif s.startswith(" -1") and mode is not None:
            mode[int(s[3:13])] = [float(s[13 + 12 * i:25 + 12 * i]) for i in range((len(s) - 13) // 12)]
    vm = {}
    for n, (a, b, c, ab, bc, ca) in stress.items():
        vm[n] = math.sqrt(0.5 * ((a - b) ** 2 + (b - c) ** 2 + (c - a) ** 2) + 3 * (ab ** 2 + bc ** 2 + ca ** 2))
    return disp, vm


def run(args):
    size, curve = args
    work = Path(tempfile.mkdtemp(prefix="strength_"))
    nodes, tets = mesh(work, size, curve)
    sets = {k: [] for k in MATS}
    vol = dict.fromkeys(MATS, 0.0)
    part_of = {}
    for t in tets:
        q = np.array([nodes[n] for n in t[1:5]])
        c = q.mean(0)
        r = math.hypot(c[0], c[1])
        k = "SHAFT" if r < 3 and (c[2] > 0 or r < 2) else "RING" if r > 27.5 and c[2] < 31 else "BELL"
        sets[k].append(t[0])
        vol[k] += abs(np.linalg.det(q[1:] - q[0])) / 6
        for n in t[1:]:
            part_of.setdefault(n, set()).add(k)
    R = {n: math.hypot(p[0], p[1]) for n, p in nodes.items()}
    near = lambda f: sorted(n for n, p in nodes.items() if f(p, R[n]))
    # Bearings hold the shaft at their middle only, so it can still tilt, as in a real ball bearing
    front = near(lambda p, r: abs(r - 3) < 0.02 and abs(p[2] - 25) < 0.7)
    back = near(lambda p, r: abs(r - 3) < 0.02 and abs(p[2] - 3) < 0.7)
    assert min(len(front), len(back)) >= 8
    end = near(lambda p, r: p[2] > 43)                                       # the load holds the shaft here
    tip = near(lambda p, r: 46 <= p[2] <= 48)
    inner = near(lambda p, r: abs(r - 27.5) < 0.02 and 10 <= p[2] <= 25)     # magnets push here

    ring_rho = MATS["RING"][2] + MAGNETS_G * 1e-6 / vol["RING"]
    head = "*NODE, NSET=ALL\n" + "\n".join(f"{n}, {p[0]:.6f}, {p[1]:.6f}, {p[2]:.6f}" for n, p in nodes.items())
    head += "\n*ELEMENT, TYPE=C3D10, ELSET=EALL\n" + "\n".join(", ".join(map(str, t)) for t in tets) + "\n"
    for k, (E, nu, rho, *_) in MATS.items():
        head += (f"*ELSET, ELSET={k}\n{lines(sets[k])}\n*MATERIAL, NAME=M{k}\n*ELASTIC\n{E}, {nu}\n"
                 f"*DENSITY\n{ring_rho if k == 'RING' else rho:.6e}\n*SOLID SECTION, ELSET={k}, MATERIAL=M{k}\n")
    for nm, ids in (("FRONT", front), ("BACK", back), ("END", end)):
        head += f"*NSET, NSET={nm}\n{lines(ids)}\n"
    head += "*BOUNDARY\nFRONT, 1, 2\nBACK, 1, 2\nFRONT, 3, 3\n"
    out = "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n"
    static = "*STEP\n*STATIC\n"
    g = 20 / ((ring_rho * vol["RING"]))                                      # acceleration giving 20 N on the ring
    arm = sum(R[n] for n in inner)
    torque = 1570.0
    steps = {
        "side_load_on_shaft": static + "*CLOAD\n" + "\n".join(f"{n}, 1, {30 / len(tip):.8f}" for n in tip) + "\n" + out,
        "magnetic_pull": static + f"*DLOAD\nRING, GRAV, {g:.6f}, 1., 0., 0.\n" + out,
        "peak_torque": static + "*BOUNDARY\nEND, 1, 2\n*CLOAD\n" + "\n".join(
            f"{n}, {ax}, {v * torque / arm / R[n]:.8f}" for n in inner
            for ax, v in ((1, -nodes[n][1]), (2, nodes[n][0]))) + "\n" + out,
        "overspeed": static + f"*DLOAD\nEALL, CENTRIF, {(TOP_SPEED * 1.5 / 60 * 2 * math.pi) ** 2:.4f}, 0., 0., 0., 0., 0., 1.\n" + out,
        "vibration": "*STEP\n*FREQUENCY\n8\n*BOUNDARY\nEND, 1, 2\n*NODE FILE\nU\n*END STEP\n"}
    with ThreadPoolExecutor(3) as ex:
        ans = dict(zip(steps, ex.map(lambda k: solve(work, k, head, steps[k], part_of), steps)))

    res = dict(mesh_size_mm=size, nodes=len(nodes), mass_check_g={k: v * MATS[k][2] * 1e9 / 1e3 for k, v in vol.items()}, cases={})
    # Points right at the bearing supports are left out of FEM (their stress is not real); beam theory covers them below
    edge = lambda n: R[n] > 2.9 and any(abs(nodes[n][2] - z) < 1.3 for z in (3, 25))
    for k, note in CASES.items():
        disp, vm = ans[k]
        parts = {}
        for m, (*_, y, _name) in MATS.items():
            top = max(v for n, v in vm.items() if m in part_of.get(n, ()) and not edge(n))
            parts[m.lower()] = dict(stress_MPa=round(top, 2), safety_factor=round(y / top, 1))
        move = max(math.hypot(disp[n][0], disp[n][1]) if k != "peak_torque" else abs(math.hypot(
            nodes[n][0] + disp[n][0], nodes[n][1] + disp[n][1]) - R[n]) for n in inner)
        res["cases"][k] = dict(load=note, parts=parts, magnet_movement_um=round(move * 1e3, 2))
    res["natural_frequencies_Hz"] = [round(x, 1) for x in ans["vibration"]]
    return res


if __name__ == "__main__":
    with ThreadPoolExecutor(2) as ex:
        coarse, fine = ex.map(run, ((4.0, 7), (2.6, 10)))
    # Magnetic pull grows when the rotor is off-centre: the textbook formula for a smooth air gap
    B, RAD, L, gap = 0.85, 24.65e-3, 15e-3, 0.7e-3 + 2.5e-3 / 1.05
    k_mag = math.pi * RAD * L * B ** 2 / (2 * 4e-7 * math.pi) / gap / 1e6     # N per um
    k_mech = 20 / fine["cases"]["magnetic_pull"]["magnet_movement_um"]
    C, C0, a, b = 715, 292, 20 + 2, 22                                        # MR126ZZ; load at z = 47, bearings 22 mm apart
    front = 30 * (a + b) / b
    bend = 30 * a / (math.pi * 3 ** 3 / 4)                                    # bending stress at the front bearing
    fine.update(shaft_bending_at_bearing_MPa=round(bend, 1), shaft_bending_safety=round(205 / bend, 1),
                materials={k.lower(): v[4] for k, v in MATS.items()}, coarse_mesh_check=coarse,
                magnetic_pull_N_per_um=round(k_mag, 4), rotor_stiffness_N_per_um=round(k_mech, 2),
                pull_at_0p05mm_offset_N=round(k_mag * 50, 2),
                bearing=dict(front_load_N=round(front, 1), static_rating_N=C0, static_safety=round(C0 / front, 1),
                             life_hours_at_2000rpm=round((C / front) ** 3 * 1e6 / (2000 * 60))))
    (HERE / "strength.json").write_text(json.dumps(fine, indent=2))
    print(json.dumps(fine, indent=1))
