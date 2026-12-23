"""Watch the motor lift a 200 g weight, live, in MuJoCo's window. Drag with the mouse to look around.

    python sim/watch.py            opens the window
    python sim/watch.py --check    runs the same moves without a window and prints how well they went
"""
import math
import sys
import time

import mujoco

from motor_sim import ready

MOVES = (-90, 0, 90, 180, 45, -90)                             # degrees; 0 points sideways, 90 straight up


def main():
    print("Calibrating the encoder (the first time takes a few seconds)...")
    m = ready(arm=(.1, .2), visual=True)
    zero = m.mount
    zero += math.tau * round((m.s.position - zero) / math.tau)
    if "--check" in sys.argv:
        for deg in MOVES:
            m.position(zero + math.radians(deg))
            m.run(.6)
            print("asked %4d°, reached %6.1f°" % (deg, math.degrees(m.truth() - zero)))
        return
    import mujoco.viewer
    with mujoco.viewer.launch_passive(m.m, m.d) as view:
        view.cam.lookat[:], view.cam.distance, view.cam.azimuth, view.cam.elevation = (0, -.03, 0), .42, 65, -12
        start, k = time.time(), 0
        while view.is_running():
            if m.time > k * 1.2:
                m.position(zero + math.radians(MOVES[k % len(MOVES)]))
                k += 1
            m.run(1 / 60)
            m.log.clear()
            view.sync()
            time.sleep(max(0, start + m.time - time.time()))


if __name__ == "__main__":
    main()
