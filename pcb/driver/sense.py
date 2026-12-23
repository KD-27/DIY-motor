"""How true the driver board's current readings are, from its real copper.

    python pcb/driver/sense.py

Each 5 milliohm resistor is read through two thin lines. If a line joins the copper away from the resistor's own pad, it also reads some of the
copper around it, or current of the other phases. This measures both, then checks that switching noise has settled before the processor measures.
Writes sense.json.
"""
import json
import os
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import copper  # noqa: E402
import sizing  # noqa: E402

PINS = dict(A=(11, 12), B=(14, 13), C=(21, 22))       # driver chip pins: resistor +, resistor -
SETTLE = 0.6e-6                                       # driver's amplifier at gain 20, to 1% (datasheet typical)
FILTER = 100 * 1e-9                                   # 100 ohm and 1 nF at the processor
SAMPLE = 0.3e-6                                       # processor's sampling time

if __name__ == "__main__":
    c = copper.Copper()
    R = sizing.SHUNT
    mean = lambda m, v, pad: float(v[c.cells(m[0], pad)].mean())

    def plus(p):
        """Extra resistance on the + side of phase p's reading."""
        k = "ABC".index(p) + 1
        m = c.mesh("/SP" + p)
        v, i = c.solve(m, ((["Q%d.%d" % (2 * k, j) for j in (1, 2, 3)], 1.), (["R%d01.1" % k], 0.)))
        return mean(m, v, "U1.%d" % PINS[p][0]) / i

    gnd = c.mesh("/GND")

    def minus(p):
        """Voltage between each phase's - line and its resistor, for 1 A through phase p's resistor to the supply terminal."""
        k = "ABC".index(p) + 1
        v, i = c.solve(gnd, ((["R%d01.2" % k], 1.), (["J2.1"], 0.)))
        return {o: (mean(gnd, v, "NT%d.1" % n) - mean(gnd, v, "R%d01.2" % n)) / i for n, o in enumerate("ABC", 1)}

    with ThreadPoolExecutor(3) as ex:
        a, b = dict(zip("ABC", ex.map(plus, "ABC"))), dict(zip("ABC", ex.map(minus, "ABC")))
    gain = {p: 100 * (a[p] - b[p][p]) / R for p in "ABC"}
    cross = {"%s reads %s" % (o, p): -100 * b[p][o] / R for p in "ABC" for o in "ABC" if o != p}
    low = (1 - sizing.inverter(8, 2000)["modulation"]) / sizing.F
    out = dict(gain_error_pct={k: round(v, 2) for k, v in gain.items()}, reads_other_phase_pct={k: round(v, 2) for k, v in cross.items()},
               worst_error_A_at_8A=round(8 * (max(map(abs, gain.values())) + 2 * max(map(abs, cross.values()))) / 100, 2),
               shortest_measuring_window_us=round(low * 1e6, 2), quiet_time_before_sample_us=round((low / 2 - SAMPLE / 2) * 1e6, 2),
               needed_us=round((SETTLE + 3 * FILTER) * 1e6, 2))
    json.dump(out, open(os.path.join(HERE, "sense.json"), "w"), indent=1)
    print(json.dumps(out, indent=1))
