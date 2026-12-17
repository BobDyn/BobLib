"""Replay a spin, sustained braking and a fresh launch through the BobDIL host."""

import argparse
from pathlib import Path

import numpy as np
from check_lite_step_recovery import replays


def commands():
    # Full throttle, left lock, then full brake. Release steering while stopped.
    # Slew rates match KeyboardDriver, with commands published at 60 Hz.
    for tick in range(8 * 120):
        t = (tick + 1) / 120
        if tick == 0:
            held = np.zeros(3)
        if tick % 2:
            throttle = max(0, min(1, 6 * t, 1 - 6 * (t - 2.2)), min(0.3, 6 * (t - 7)))
            brake = max(0, min(1, 6 * (t - 2.2), 1 - 6 * (t - 6.7)))
            steer = 0.5 * max(0, min(1, 2.8 * (t - 1), 1 - 2.8 * 1.35 * (t - 6)))
            held = np.array([throttle, brake, steer])
        yield held


def run(archive, paced=False):
    ((data, late),) = replays(archive, commands, subdivisions=(1,), paced=paced)
    t = (np.arange(8 * 120) + 1) / 120
    speed = np.hypot(data["velocity[1]"], data["velocity[2]"])
    yaw = np.degrees(data["angularVelocity[3]"])
    stopped = np.flatnonzero((t > 2.2) & (speed < 0.5))
    if not len(stopped) or t[stopped[0]] > 4.5 or max(abs(yaw)) < 180:
        raise ValueError("Did not reproduce the spin and stop")
    start = t[stopped[0]]
    settled = (t >= start + 0.2) & (t < 6)
    pitch = np.degrees(data["angles[2]"])
    rebound = max(speed[settled])
    rotation = max(abs(yaw[settled]))
    rocking = np.ptp(pitch[settled])
    print(
        f"Stop {start:.3f} s, speed after 200 ms {rebound:.4f} m/s peak, "
        f"yaw rate {rotation:.3f} deg/s peak, pitch {rocking:.3f} deg peak to peak, "
        f"relaunch {data['velocity[1]'][-1]:.3f} m/s"
    )
    if paced:
        print(f"Maximum time beyond the 120 Hz deadline {1000 * late:.3f} ms")
    if rebound > 0.06 or rotation > 1 or rocking > 0.75 or data["velocity[1]"][-1] < 1:
        raise ValueError("Excessive rebound or failed relaunch")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--paced", action="store_true")
    run(**vars(parser.parse_args()))
