\page bitsim_example_ekf_slam Mapping with EKF-SLAM

\ref bitsim_example_occupancy_mapping built a map from range scans, but it was told exactly where
the robot was for every scan. A real robot does not know that either: its odometry drifts, and a
map built from drifting poses drifts with them. To map, it has to localise; to localise, it needs
a map. *Simultaneous localisation and mapping*, SLAM, does both at once. This example does it with
an extended Kalman filter: a robot drives a loop through the warehouse knowing nothing but its
odometry, maps the posts it sees, and keeps track of itself against them.

![The posts, where SLAM put them, and the three paths](ekf_slam_map.png)

The true path in green, dead reckoning in red, EKF-SLAM in blue. Dead reckoning, the odometry
alone, ends 1.7 m off and drives through the wall; SLAM stays on the true path. Every post is
where SLAM put it, inside its 3-sigma ellipse.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install. It builds on
\ref bitsim_example_extended_kalman_filter.

## A landmark map

The map here is not a grid but a list of *landmarks*: 17 posts along the walls and shelves, each
with a marker, so that the sensor can tell them apart. Twice a second the sensor reports the range
and the bearing of every post within 2.5 m that no shelf or wall hides, with noise of 5 cm and
about 1 degree, and the post's id. A landmark map is small, a few numbers a landmark, and it is
what a robot needs to find itself; it says nothing about the free space in between.

## One state for the robot and the map

\ref bitsim::estimation::EKFSlam "EKFSlam" keeps the robot's pose and every landmark in one state

\f[
x = (x_r, y_r, \psi, m_{1x}, m_{1y}, m_{2x}, m_{2y}, \dots)
\f]

with one covariance \f$P\f$ over all of it. It is an
\ref bitsim::estimation::ExtendedKalmanFilter "ExtendedKalmanFilter" whose state grows by two
values each time a post is seen for the first time.

- **Predict.** The odometry says the robot drove \f$d\f$ and turned \f$\Delta\psi\f$. Only the
  pose moves; the landmarks stay put. The odometry's noise grows with the square root of the
  distance and the turn, so the pose's uncertainty grows as the robot drives.
- **A new landmark** is put where its first sighting says,
  \f$m = (x_r + r\cos(\psi + b),\ y_r + r\sin(\psi + b))\f$ for range \f$r\f$ and bearing \f$b\f$.
  Its covariance has two parts: the sighting's noise, and the robot's own uncertainty, carried
  over through the Jacobian of \f$m\f$ with respect to the pose. The second part also *correlates*
  the landmark with the robot, and with everything the robot is correlated with.
- **A landmark seen again** corrects the state: the predicted range and bearing are
  \f$r = \sqrt{\delta_x^2 + \delta_y^2}\f$ and \f$b = \operatorname{atan2}(\delta_y, \delta_x) -
  \psi\f$, for \f$\delta\f$ the landmark less the robot, and the bearing's innovation is wrapped
  to \f$(-\pi, \pi]\f$. A sighting that the estimate cannot explain is turned away by the filter's
  gate.

## Why it works: the loop closing

The correlations in \f$P\f$ are what make SLAM more than dead reckoning with landmarks on the side.
Posts mapped near the start are known well, because the robot was. Posts mapped far away are known
only as well as the robot was when it saw them, and their errors are tied to its error then. When
the robot comes back and sees the first posts again, the correction does not stop at its pose: it
runs through the correlations to every landmark mapped on the way, and all of them sharpen. This
is *loop closure*.

![Position error and uncertainty along the loop](ekf_slam_uncertainty.png)

SLAM's 1-sigma grows from the start to the far corner, 0.16 m, and shrinks on the way back, as the
robot sees again the posts it mapped on the way out and, at the end, the posts by the start.

## Running the example

@code{.sh}
./ekf_slam
@endcode

## Output

@code

1. The loop
  17 posts, seen within 2.5 m unless a shelf or wall is in the way; 28.8 m driven in 1004 steps of 0.1 s

2. Dead reckoning against SLAM, waypoint by waypoint
  waypoint  driven [m]  odometry error [m]  SLAM error [m]  SLAM 1-sigma [m]  posts mapped
         1         2.3               0.012           0.035             0.043             6
         2         5.1               0.077           0.035             0.069            10
         3         6.8               0.130           0.026             0.089            12
         4         9.4               0.199           0.034             0.079            13
         5        12.2               0.361           0.071             0.131            16
         6        16.1               0.307           0.094             0.159            17
         7        18.9               0.117           0.031             0.099            17
         8        20.2               0.011           0.033             0.085            17
         9        21.9               0.306           0.007             0.067            17
        10        23.1               0.457           0.010             0.077            17
        11        24.7               0.843           0.017             0.066            17
        12        28.4               1.528           0.035             0.032            17
        13        28.8               1.676           0.019             0.032            17

3. The map: where SLAM put the posts
  post   true x, y [m]   SLAM x, y [m]   error [m]   1-sigma [m]
     0     1.00, 0.25      0.99, 0.25       0.007         0.023
     1     2.75, 0.25      2.74, 0.24       0.021         0.038
     2     0.25, 2.50      0.26, 2.50       0.013         0.038
     3     1.25, 2.50      1.27, 2.50       0.020         0.038
     4     2.25, 1.00      2.24, 1.00       0.011         0.033
     8     3.25, 1.50      3.25, 1.50       0.003         0.046
     5     2.25, 4.00      2.27, 4.00       0.016         0.060
     7     3.25, 4.50      3.27, 4.49       0.022         0.073
    16     4.25, 4.50      4.27, 4.47       0.036         0.082
    12     5.25, 3.50      5.27, 3.48       0.027         0.084
     6     1.00, 4.75      1.02, 4.75       0.018         0.066
     9     3.95, 1.50      3.97, 1.47       0.034         0.060
    10     4.75, 0.25      4.77, 0.21       0.050         0.073
    15     7.25, 0.40      7.29, 0.37       0.045         0.108
    11     6.75, 1.75      6.76, 1.72       0.033         0.099
    13     7.75, 2.50      7.76, 2.49       0.018         0.116
    14     6.25, 4.75      6.25, 4.74       0.014         0.107
  mean error 0.023 m; 0 sightings turned away by the gate

4. The warehouse, the posts and the two paths
  |   ..       .    ##             *****   |
  |   . x      ..   ##   *********x    *   |
  |   **********.  x##  x*    .........*   |
  |  .*        *.   ##   *    ###      *   |
  |  .*       o*.   ##   *    ###      *   |
  |  .*   ### x**   ##   *    ###      *   |
  | . *   ###   *...     *    ###      *   |
  | . *   ###   **********   x###      *   |
  | . *   ###    *********.   ###      *   |
  |.  *   ###    *       *.   ###      *   |
  |.  *   ###    *  ##   *.            *   |
  |.  *   ###    *  ##   *             *   |
  | x *  x###    *  ##   *             * x |
  |   *   ###    *  ##   *             *   |
  |   *   ###    *  ##   *             *   |
  |   *   ###    *  ##   *  ########   *   |
  |    *  ###    *  ##   *  ########x  *   |
  |   **  ###    * x##x .*  ########   *   |
  |   *   ###    *  ##  .*             *   |
  |   **  ### o  *  ##  .*            .**  |
  |   *       x  *  ##  .*         ******  |
  |   *         .*  ##  .************ .    |
  |  S************  ##           ......o   |
  |    xo       x   ##    x            x   |
  |                 ##                     |
@endcode

In the table, dead reckoning's error does not grow steadily: its errors are a random walk, and
they can cancel for a while, as between waypoints 6 and 8, before they pile up to 1.68 m. SLAM's
error peaks at 13 cm in the far room, stays below its 1-sigma 98 % of the way, and ends at 2 cm.
At the first waypoint SLAM is a little behind the odometry: its first posts were each placed from
a single noisy sighting.

In the map, every error is below its 1-sigma: the filter is not only accurate, it is *consistent*,
it knows how much it knows. The posts far from the start have the largest sigmas, up to 12 cm, the
posts by the start the smallest. In the drawing, `x` marks where SLAM put a post, usually on top of
the true `o`; `*` is SLAM's path and `.` dead reckoning's.

## Things to try

1. Stop the loop at the far corner, after waypoint 6. How uncertain are the posts there, and the
   robot?
2. Double the odometry's noise. How far does dead reckoning drift, and does SLAM still close the
   loop?
3. Give the sensor a reach of 1.5 m. Which posts are never mapped, and what happens on the long
   straights?
4. Here every post has an id. Without ids the filter has to work out which post a sighting is of,
   *data association*: try the nearest post by Mahalanobis distance, and see what one wrong match
   does to the map.

## The code

The Python version, `ekf_slam.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python ekf_slam.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include ekf_slam.cpp
- <b class="tab-title">Python</b>
  \include ekf_slam.py

</div>
