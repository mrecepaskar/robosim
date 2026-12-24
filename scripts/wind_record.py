#!/usr/bin/env python3
"""Makes a wind recording for robosim from the flight log of a real PX4 vehicle: the wind that its estimator felt.
usage: wind_record.py LOG.ulg OUT.csv [FROM [TO]]     seconds of the log; default: all of it
The estimate changes slowly; an anemometer shows gusts better. Its CSV files work as they are: see docs/wind.md."""
import os
import sys

import numpy as np
from pyulog import ULog


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    log, out = ULog(sys.argv[1], ["wind", "wind_estimate"]), sys.argv[2]
    if not log.data_list:
        sys.exit("this log has no wind: PX4 estimates it with an airspeed sensor, or with the drag model of a multicopter (EKF2_DRAG_CTRL)")
    d = max(log.data_list, key=lambda d: len(d.data["timestamp"])).data
    t = d["timestamp"] * 1e-6
    t -= t[0]
    first, last = [float(x) for x in sys.argv[3:5]] + [0, t[-1]][len(sys.argv[3:5]):]
    use = (t >= first) & (t <= last) & np.isfinite(d["windspeed_north"] + d["windspeed_east"])
    use[1:] &= np.diff(t) > 0
    if use.sum() < 2:
        sys.exit("nothing between these times")
    with open(out, "w") as f:
        f.write(f"# Estimated by PX4 in flight, log {os.path.basename(sys.argv[1])}\ntime,east,north\n")
        for row in zip(t[use] - t[use][0], d["windspeed_east"][use], d["windspeed_north"][use]):  # the way the air goes
            f.write("%.2f,%.3f,%.3f\n" % row)
    speed = np.hypot(d["windspeed_east"][use], d["windspeed_north"][use])
    print(f"{out}: {t[use][-1] - t[use][0]:.0f} s, {speed.mean():.1f} m/s on average, {speed.max():.1f} at most")


if __name__ == "__main__":
    main()
