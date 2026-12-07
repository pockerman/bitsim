\page bitsim_example_ekf_slam_data_association EKF-SLAM without landmark ids: data association

In \ref bitsim_example_ekf_slam every post carried a marker, and the sensor said which post it
saw. Most landmarks are not so obliging: a corner, a pillar, a tree look alike, and a sensor
reports only that *something* is at this range and bearing. Before the filter can use a sighting
it has to decide which landmark it is of, or whether it is a landmark it has not mapped yet. This
is *data association*, and it is where SLAM most often goes wrong.

![The maps the four ways of association end with](ekf_slam_data_association_maps.png)

The same loop, the same data, four ways to tell the posts apart. A tight radius in metres maps
posts again and again; a wide one confuses posts that stand close together, and each wrong match
drags the map with it, two landmarks a metre past the wall. Measured against the uncertainty, the
map is as good as with the ids.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install. It follows
\ref bitsim_example_ekf_slam.

## Why it is hard

A wrong answer is not a missed measurement: the filter believes it. Matched to the wrong landmark,
a sighting moves the robot and the map until they agree with it, and the covariance shrinks as if
the filter knew more. There is no taking it back, and the errors it causes look, to the filter,
like knowledge.

The two ways of going wrong pull against each other:

- take a re-sighting of a mapped landmark for a new one, and the map gets a duplicate: a second
  copy, that the robot will also see, and that the loop can no longer close on;
- take a sighting of one landmark for another, and the filter corrects with a lie.

## The experiment

The robot drives the loop of \ref bitsim_example_ekf_slam, with odometry twice as noisy, so that
in the far room, even with the ids, its position is up to 25 cm off: more than half the distance
between the closest posts. Two pairs of
posts stand there only 40 cm apart: posts 13 and 17 on the east wall, 14 and 18 on the north. It
drives the loop four times over the same data, the same true path, odometry and sightings, and
associates them four ways:

1. **With the ids**, as in \ref bitsim_example_ekf_slam. This is the answer to compare with.
2. **The nearest post in metres, within 20 cm.** Where the sighting puts the post, from the robot's
   estimated pose, is compared with the mapped posts; the nearest one within 20 cm is it, and if
   there is none, it is a new post.
3. **The same, within 50 cm.**
4. **The nearest by the Mahalanobis distance**,
   \ref bitsim::estimation::EKFSlam::update_unknown "EKFSlam::update_unknown".

## Measuring against the uncertainty

A fixed radius in metres cannot be right everywhere. Near the start the robot knows where it is to
a few centimetres, and 20 cm is a long way; in the far room it can be 25 cm off, and a re-sighting
of a mapped post can land more than 20 cm from it, as the run within 20 cm shows. The *Mahalanobis distance* measures in the uncertainty
instead. For a sighting \f$z\f$ and a landmark, with the predicted sighting \f$h(x)\f$ and the
innovation's covariance \f$S = H P H^T + R\f$, which holds the uncertainty of the robot, of the
landmark and of the sensor,

\f[
d^2 = \nu^T S^{-1} \nu, \qquad \nu = z - h(x)
\f]

is how many standard deviations apart what was seen and what was expected are, squared. If the
sighting is of that landmark, and the filter is consistent, \f$d^2\f$ follows about the
chi-squared distribution with 2 degrees of freedom, whatever the robot's uncertainty, so one
threshold works everywhere.
\ref bitsim::estimation::EKFSlam::update_unknown "update_unknown" uses two:

- a sighting within \f$d^2 \le 9.21\f$ of a landmark, the 99 % point, can be of it. The pairs are
  taken greedily, the smallest \f$d^2\f$ first, and each landmark at most once in a scan: two
  sightings at once are of two landmarks;
- a sighting left with \f$d^2 > 25\f$ from every landmark, beyond which a true re-sighting falls
  about once in 270 000 times, is a new landmark;
- one in between is not used. It could be of a mapped landmark seen badly, or of a new one close to
  it; a doubtful sighting costs less dropped than believed.

## Running the example

@code{.sh}
./ekf_slam_data_association
@endcode

## Output

@code

1. The same loop, four ways to tell the posts apart
  19 posts, two pairs 40 cm apart; 812 sightings, each of a post within 2.5 m

                          wrong  not used  landmarks  duplicates   max error  end error  map error
                                                                       [m]        [m]        [m]
  ids                         0          1         19           0       0.246      0.052      0.108
  nearest, within 0.2 m       0          0         28           9       0.232      0.049      0.156
  nearest, within 0.5 m      22          0         20           1       1.776      0.046      0.939
  Mahalanobis                 0          6         19           0       0.217      0.052      0.083

2. What went wrong
  nearest, within 0.2 m
    post 2 mapped twice
    post 4 mapped twice
    post 5 mapped twice
    post 6 mapped twice
    post 9 mapped twice
    post 12 mapped twice
    post 13 mapped 3 times
    post 14 mapped twice
  nearest, within 0.5 m
    post 16 mapped twice
    post 14 taken for post 18 once
    post 17 taken for post 13 21 times
  Mahalanobis
    nothing
@endcode

*Wrong* counts sightings matched to a landmark that another post made; *not used*, sightings the
association dropped, or with the ids the filter's gate; *duplicates*, landmarks made for a post
that already had one. The errors are of the robot's position, its worst and at the end, and of the
landmarks from the posts that made them.

Within 20 cm nothing is confused, but whenever the robot has drifted a re-sighting lands outside
20 cm, and it becomes a new post: 28 landmarks for 19 posts, eight of them mapped twice or three
times. Within 50 cm the posts 40 cm apart become one: post 17 is taken for post 13 21 times, and
the robot is dragged 1.8 m off. It finds its way back by the end, but the map does not: its
landmarks are 0.94 m from their posts on average, some of them outside the warehouse.

By the Mahalanobis distance nothing is confused and nothing is mapped twice: 19 landmarks for 19
posts, and the robot and the map as close as with the ids. The cost is 6 sightings dropped as
doubtful, out of 812.

## Things to try

1. Lower the new-landmark threshold to the match gate, 9.21, so nothing is dropped. Do duplicates
   appear?
2. Move posts 17 and 18 to 20 cm from their neighbours. When does the Mahalanobis distance start
   to confuse them too?
3. Raise the odometry's noise to 4 times ekf_slam's. Which method breaks first?
4. Associate each sighting on its own, without the rule that a landmark takes one sighting a scan.
   What happens at the pairs of posts? This, done jointly for all the sightings of a scan, is
   what joint compatibility (JCBB) does more carefully.

## The code

The Python version, `ekf_slam_data_association.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python ekf_slam_data_association.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include ekf_slam_data_association.cpp
- <b class="tab-title">Python</b>
  \include ekf_slam_data_association.py

</div>
