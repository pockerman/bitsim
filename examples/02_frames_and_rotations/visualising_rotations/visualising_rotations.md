\page bitsim_example_visualising_rotations Visualising rotations

This example extends \ref bitsim_example_rotation_matrices with Chrono. It checks that bitsim's
rotation matrices are Chrono's, follows the rotation matrix of a body that Chrono turns, and shows
the rotations of \ref bitsim_example_rotation_matrices in a window: the order of rotations with
`--render`, and gimbal lock with `--gimbal`. You need _bitsim_ configured with Chrono to run it, and
with Irrlicht for the windows.

## 1. bitsim's rotations are Chrono's

`bitsim::geometry` works on bitsim's `RealMat3d`. A `chrono::ChMatrix33d` converts to and from one, so
the two can be compared directly. Chrono builds an elementary rotation from an angle and an axis, and
a rotation from yaw, pitch and roll through a quaternion:

@code{.cpp}
const ChMatrix33d R(30.0 * DEG, ChVector3d(0.0, 0.0, 1.0));
@endcode

@warning Angle conventions differ between libraries, so always verify them. We build the matrix by
composing elementary rotations because the conventions of the Chrono 9.0.1 helpers are easy to get
wrong. `ChQuaternion::SetFromCardanAnglesZYX` matches the formula above but takes its angles in the
order `(pitch, roll, yaw)`, and `ChQuaternion::GetCardanAnglesZYX` returns them in that order too.
`ChMatrix33::SetFromCardanAnglesZYX` and `QuatFromAngleSet` with `CARDAN_ANGLES_ZYX` do not produce
\f$R_z R_y R_x\f$ at all: for an input \f$(a, b, c)\f$ they give \f$R_y(-a) R_x(b) R_z(c)\f$.

@code
1. bitsim's rotations are Chrono's
  Rx, Ry, Rz same as Chrono  true
  Rz Ry Rx same as Chrono    true
@endcode

## 2. The rotation matrix of a moving body

`CHRONO_RobotPose::rotation_matrix()` gives the current `R_WR` of a body. It changes as the simulation
advances, but `R_RS` does not because the sensor is rigidly mounted. After turning the robot by
\f$90^\circ\f$ the beam points somewhere else, and the matrix is still a proper rotation.

@code{.cpp}
bitsim::rb::bitsim_chrono::CHRONO_RobotPose pose(robot);

const ChMatrix33d &R_WR = pose.rotation_matrix();
const ChMatrix33d R_WS = R_WR * R_RS;
@endcode

@code
2. The rotation matrix of a moving body
  t = 0.0 s
  R_WR
      0.000  -1.000   0.000 
      1.000   0.000   0.000 
      0.000   0.000   1.000 
  R_WR is a rotation         true
  beam in W                  (-0.866, 0.000, -0.500)
  t = 1.0 s
  R_WR
     -1.000   0.000   0.000 
      0.000  -1.000   0.000 
      0.000   0.000   1.000 
  R_WR is a rotation         true
  beam in W                  (0.000, -0.866, -0.500)
@endcode

## Running the example

@code
./visualising_rotations
./visualising_rotations --render
./visualising_rotations --gimbal
@endcode

Without an option it prints the two sections above and says how to open the windows.

With `--render` an Irrlicht window shows the two orders of rotation of section 4 of
\ref bitsim_example_rotation_matrices side by side, and repeats the
motion. Both start from the same pose and both end up with the same two rotations applied, but only one
of them reaches the floor. The panels show the matrix \f$R_{RS}\f$ as it is built, so you can check that
its first column is the beam.

- The red, green and blue axes are the sensor frame, and the yellow line is the beam, which is its
  \f$x\f$ axis. A circle marks where the beam hits the floor.
- The purple line is the axis of the current rotation. See how the first rotation moves the axis of the
  second one: this is what reading the product from left to right means.

In this scene the sensor sits on a 0.6 m mast, since at 0.1 m the beam hits the floor too close to the
robot to see. The robots face along the world \f$x\f$ axis, so what you see is \f$R_{RS}\f$ alone.

With `--gimbal` the window shows gimbal lock on a real gimbal: three nested rings, each spinning around
the axis of its colour. The blue ring is the yaw around \f$z\f$, the green ring is the pitch around
\f$y\f$ and the red ring is the roll around \f$x\f$. The body in the middle is the small frame.

Both gimbals start from a yaw of \f$30^\circ\f$. The left one pitches to \f$30^\circ\f$ and the right
one to \f$90^\circ\f$. Then both add \f$20^\circ\f$ of yaw, and finally \f$20^\circ\f$ of roll, which
takes the right one from \f$(30, 90, 0)\f$ to \f$(50, 90, 20)\f$ as in section 5 of \ref bitsim_example_rotation_matrices.

- The white line is the yaw axis and the purple line is the roll axis. On the right they are the same
  line, and the blue and green rings lie in the same plane.
- On the left the roll moves the body somewhere new. On the right it simply undoes the yaw, and the
  matrix goes back to what it was. The gimbal has lost a degree of freedom: in this position none of
  the rings can start turning the body around the axis perpendicular to the blue and green rings.

## The code

\include visualising_rotations.cpp
