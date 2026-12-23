"""Run every test of the control code, several at the same time."""
import importlib
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / "sim")]


def one(module, name):
    t = time.time()
    try:
        note = getattr(importlib.import_module(module), name)()
        return module, name, True, note or "", time.time() - t
    except AssertionError as e:
        return module, name, False, str(e) or "failed at line %d" % e.__traceback__.tb_next.tb_lineno, time.time() - t
    except Exception as e:
        return module, name, False, "%s: %s" % (type(e).__name__, e), time.time() - t


if __name__ == "__main__":
    import motor_sim
    motor_sim.library()                                        # compile once, before the tests share it
    modules = ["test_control"] + (["test_chip"] if (HERE.parent / "build/diy-motor.elf").exists() else [])
    if len(modules) == 1:
        print("firmware/build/diy-motor.elf is missing, so the chip tests are left out: run firmware/build.sh first")
    jobs = [(m, n) for m in modules for n in dir(importlib.import_module(m)) if n.startswith("test_") and (len(sys.argv) < 2 or sys.argv[1] in n)]
    bad = 0
    with ProcessPoolExecutor(max(1, min(8, (os.cpu_count() or 2) - 2))) as pool:
        for f in as_completed([pool.submit(one, *j) for j in jobs]):
            m, n, ok, note, s = f.result()
            bad += not ok
            print("%-6s %-52s %4.1f s  %s" % ("pass" if ok else "FAIL", n[5:].replace("_", " "), s, note), flush=True)
    print("%d of %d tests passed" % (len(jobs) - bad, len(jobs)))
    sys.exit(bad > 0)
