\page bitsim_example_urdf_files Robots in URDF files

Most robots are published as URDF files: XML files that list the parts of a robot, its links, and
the joints that hold them together. Simulators, ROS and CAD programs read and write them. This
example reads a leg, prints its parts, makes one of them heavier and writes the result to a new
file.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## What it introduces

| Class | What it does |
| ----- | ------------ |
| \ref bitsim::utils::io::URDFModel "URDFModel" | the robot: its links, joints and materials. It reads itself with `URDFModel::read(reader)` and writes itself with `model.write(writer)` |
| \ref bitsim::utils::io::URDFReader "URDFReader" | opens a file for a model to read |
| \ref bitsim::utils::io::URDFWriter "URDFWriter" | opens a file for a model to write |
| \ref bitsim::rb::Link "Link" and \ref bitsim::rb::Joint "Joint" | the parts of a robot, whatever file they come from |

A **link** is a rigid part. It has a mass and an inertia, the shapes that are seen and the shapes
that touch things. A **joint** places the frame of its child link in the frame of its parent link,
and says how the child moves. `revolute` turns between limits, `continuous` turns without limits,
`prismatic` slides and `fixed` does not move.

The links and joints make a tree: one link, the **root**, hangs from no joint, and each of the
others hangs from exactly one.

## The leg

`robots/bitsim_leg.urdf` is a pelvis, a thigh, a shank and a foot, with a hip, a knee and an ankle.
In it x points forward and z up, and the joints turn about y. A link's frame is at the joint that
holds it, so the thigh's centre of mass is 0.2 m below its frame.

## How to run

@code{.sh}
./urdf_files
@endcode

It writes `bitsim_leg_heavier.urdf` in the directory it runs in. Its output, without the lines of the
log:

@code
1. Read a robot
  bitsim_leg.urdf describes bitsim_leg
  links                      4.000
  joints                     3.000
  mass [kg]                  10.500

2. Its links and joints
  pelvis at (0.000, 0.000, 0.000) m
    hip, revolute
      thigh at (0.000, 0.000, -0.050) m
        knee, revolute
          shank at (0.000, 0.000, -0.450) m
            ankle, revolute
              foot at (0.000, 0.000, -0.850) m

3. Change it, and write it
  written to bitsim_leg_heavier.urdf
  mass, read back [kg]       11.300

4. A file that is wrong
  the links 'pelvis' and 'toes' are both roots
@endcode

- **The positions** are those with every joint at zero, a straight leg. Each is the pose of the
  parent link times the origin of the joint, `pose * to_pose(joint.origin)`. The ankle is
  0.05 + 0.4 + 0.4 = 0.85 m below the centre of the pelvis.
- **The mass** grows by the 0.8 kg added to the shank. `URDFModel` checks a link when it is
  replaced, so a negative mass would be refused here and not in a simulation later.
- **The error** comes from a link that no joint holds. A file with such a mistake gives the same
  message, after the name of the file.

## What is not read

- **Other elements.** Files often hold more, such as `<transmission>` or `<gazebo>`. The reader
  logs them, the model lists them in `ignored()`, and they are not written. So a file that is
  read and written again can lose them.
- **Meshes.** The name of a mesh file is kept as it is; the file is not looked for.
- **Xacro.** A file with macros must go through `xacro` first. The reader says so.

`model.write(writer, false)` leaves out the comment with the date, so that the same robot always gives the
same file. This suits files that are kept in git.

## Summary

- A `URDFModel` reads itself through a `URDFReader` and writes itself through a `URDFWriter`. None of
  them needs Chrono.
- It can be changed in between, and refuses what makes no sense.
- Numbers are read back exactly as they were written.

## The code

\include urdf_files.cpp
