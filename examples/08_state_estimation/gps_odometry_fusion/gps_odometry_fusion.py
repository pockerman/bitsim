"""GPS and odometry, fused.

A robot drives three laps of a square around a field, and works out where it is from its wheel
encoders and gyroscope, which drift, and from a GPS receiver, which does not drift but is metres
off and stops when the robot drives under the trees for half a minute. An extended Kalman filter
fuses the two: the encoders and the gyroscope carry it from one fix to the next, and through the
outage, and every fix pulls it back. The example compares the robot's position from dead
reckoning, from GPS alone and from the filter.

The Python version of gps_odometry_fusion.cpp; it prints the same.

Usage: python gps_odometry_fusion.py
"""

import math

from bitsim.estimation import DiffDriveEKF, DiffDriveMap
from bitsim.printing import print_title
from bitsim.random import MT19937, NormalDistribution
from bitsim.sensors import SIM_GPSBackend
from bitsim.trajectory import RoundedRectangle

PI = 3.14159265358979323846
DT = 0.02                     # 50 steps a second [s]
SPEED = 1.5                   # [m/s]
SCALE_ERROR = 0.02            # the encoders read 2 % long
GYRO_BIAS = 0.3 * PI / 180.0  # [rad/s]
GYRO_NOISE = 0.002            # [rad/s]
OUTAGE_FROM = 120.0           # under the trees [s]
OUTAGE_TO = 150.0


class Errors:
    def __init__(self):
        self.squares = 0.0
        self.worst = 0.0
        self.n = 0

    def add(self, e):
        self.squares += e * e
        self.worst = max(self.worst, e)
        self.n += 1

    def rms(self):
        return math.sqrt(self.squares / self.n) if self.n > 0 else 0.0


def main():
    # three laps of a square: 20 s straight, then 90 degrees in 4 s
    legs = []
    for _ in range(12):
        legs.append((20.0, 0.0))
        legs.append((4.0, PI / 8.0))

    gps = SIM_GPSBackend()  # 5 fixes a second, about 2 m off, from the Royal Observatory
    gps_sigma = math.hypot(gps.errors.horizontal_noise, gps.errors.horizontal_drift)
    rng = MT19937(7)
    gyro_noise = NormalDistribution(0.0, GYRO_NOISE)

    # the filter needs a map; it uses no line and no walls here
    track = DiffDriveMap(RoundedRectangle(1.0, 1.0, 0.2), [])
    ekf = DiffDriveEKF(track, DiffDriveEKF.Pose(0.0, 0.0, 0.0), DiffDriveEKF.Parameters(),
                       (0.1, 0.01, 0.01))

    # the truth, and dead reckoning: x east, y north, the heading from east
    x = y = heading = 0.0
    dx = dy = dheading = 0.0
    time = 0.0
    last_fix = -1.0
    reckoned, gps_only, fused_with_gps, fused_outage = Errors(), Errors(), Errors(), Errors()

    print_title("1. Three laps of a square at 1.5 m/s")
    print("  the encoders read 2 % long, the gyroscope has a bias of 0.3 degrees/s;")
    print(f"  GPS at 5 Hz, about {gps_sigma:.1f} m off, and none from {OUTAGE_FROM:.0f} to "
          f"{OUTAGE_TO:.0f} s\n")
    print("    time [s]   off by [m]: dead reckoning     GPS  fused   fused sigma [m]")
    step = 0
    for duration, turn_rate in legs:
        for _ in range(round(duration / DT)):
            # the truth moves
            heading += turn_rate * DT
            x += SPEED * math.cos(heading) * DT
            y += SPEED * math.sin(heading) * DT
            time += DT
            step += 1

            # what the encoders and the gyroscope say
            distance = SPEED * DT * (1.0 + SCALE_ERROR)
            rate = turn_rate + GYRO_BIAS + gyro_noise(rng)
            dheading += rate * DT
            dx += distance * math.cos(dheading)
            dy += distance * math.sin(dheading)
            ekf.predict(distance, rate, DT)

            # the GPS, and a new fix for the filter
            gps.outage = OUTAGE_FROM <= time < OUTAGE_TO
            gps.update(time, [x, y, 0.0], [SPEED * math.cos(heading), SPEED * math.sin(heading),
                                           0.0])
            fix = gps.fix
            new_fix = fix.valid and fix.time > last_fix
            if new_fix:
                last_fix = fix.time
                p = gps.fix_position()
                ekf.update_position(p[0], p[1], gps_sigma)

            pose = ekf.pose
            e_reckoned = math.hypot(dx - x, dy - y)
            e_fused = math.hypot(pose.x - x, pose.y - y)
            reckoned.add(e_reckoned)
            (fused_outage if OUTAGE_FROM <= time < OUTAGE_TO else fused_with_gps).add(e_fused)
            gps_error = "     -"
            if fix.valid:
                p = gps.fix_position()
                e = math.hypot(p[0] - x, p[1] - y)
                if new_fix:
                    gps_only.add(e)
                gps_error = f"{e:6.1f}"
            if step % round(24.0 / DT) == 0:
                P = ekf.covariance
                print(f"{time:12.0f}{e_reckoned:29.1f}  {gps_error}{e_fused:7.1f}"
                      f"{math.sqrt(P[0, 0] + P[1, 1]):18.1f}")

    print_title("2. Over the whole drive")
    print("    position from      rms [m]  worst [m]")
    for name, e in (("dead reckoning", reckoned), ("GPS", gps_only),
                    ("fused, with GPS", fused_with_gps), ("fused, no GPS", fused_outage)):
        print(f"    {name:<18}{e.rms():8.2f}{e.worst:11.2f}")
    print(f"\n  the gyroscope's bias: {GYRO_BIAS * 180.0 / PI:.3f} degrees/s, the filter's "
          f"estimate {ekf.gyro_bias * 180.0 / PI:.3f}")


if __name__ == "__main__":
    main()
