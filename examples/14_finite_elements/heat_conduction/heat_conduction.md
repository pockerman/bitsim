\page bitsim_example_heat_conduction Heat conduction in a plate, with finite elements

A chip sits on an aluminium plate, 20 cm square and 2 mm thick, and dissipates 5 W. The left and
right edges of the plate are clamped to heat sinks at 25 °C; the top and bottom edges are
insulated. How hot does the chip get? This example solves the steady heat equation with finite
elements, first on uniform meshes and then on meshes that are fine only around the chip, and
compares how many unknowns each needs for the same answer.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The equation

In the steady state the heat flowing out of any piece of the plate equals the heat made in it:
\f[
-\nabla \cdot (k \nabla T) = f ,
\f]
with T the temperature, k the conductivity of the plate times its thickness, 200 W/(m K) times
2 mm, and f the heat the chip puts in per unit area, a Gaussian 4 mm wide with a total of 5 W. On
the edges at the sinks T = 25 °C, a *Dirichlet* condition; on the insulated edges no heat crosses,
\f$k\,\partial T/\partial n = 0\f$, a *Neumann* condition.

## Finite elements

\ref bitsim::fem::PoissonProblem "PoissonProblem" solves this equation on a
\ref bitsim::mesh::QuadMesh "QuadMesh":

- the temperature is approximated by a function that is bilinear on each element, given by its
  values at the nodes;
- multiplying the equation by each of these functions and integrating gives one linear equation
  per node, and the integrals over each element are computed by Gauss quadrature;
- the equations form a sparse, symmetric, positive definite system, solved by a sparse Cholesky
  factorisation.

On a locally refined mesh some nodes are *hanging*: they sit in the middle of the side of a coarser
element. A hanging node is not an unknown. Its value is the mean of those at the ends of its side
(\ref bitsim::fem::node_constraints() "node_constraints"), which keeps the temperature continuous
from the fine elements to the coarse one.

## Where the mesh needs to be fine

Near the chip the temperature changes quickly; far from it, slowly. A uniform mesh has to be fine
everywhere to be fine at the chip. A mesh *graded* towards the chip is split until each element is
no wider than a fraction, the *grading*, of its distance from the chip plus the chip's size, so the
elements are small at the chip and grow with the distance from it. Halving the grading adds a level
of refinement near the chip, and a ring of finer elements around it.

## Running the example

@code{.sh}
./heat_conduction
@endcode

## Output

@code
1. The temperature of the plate
  20 x 20 cm, the sinks on the left and right at 25 C, the chip of 5 W at (0.07, 0.1) m
  the rise over the sinks, in degrees:

  |0000000011111111111111111111100000000000|
  |0000000111111111111111111111110000000000|
  |0000000111111111111111111111110000000000|
  |0000001111111111111111111111110000000000|
  |0000001111111122222111111111111000000000|
  |0000011111122222222222111111111000000000|
  |0000111112222222222222211111111000000000|
  |0000111122223333332222221111111100000000|
  |0000111222334444333322222111111100000000|
  |0000111223345665443322222111111100000000|
  |0000111223345665443322222111111100000000|
  |0000111222334444333322222111111100000000|
  |0000111122223333332222221111111100000000|
  |0000111112222222222222211111111000000000|
  |0000011111122222222222111111111000000000|
  |0000001111111122222111111111111000000000|
  |0000001111111111111111111111110000000000|
  |0000000111111111111111111111110000000000|
  |0000000111111111111111111111110000000000|
  |0000000011111111111111111111100000000000|

  the chip reaches 31.827 C on the 256 x 256 reference mesh, 65535 unknowns

2. Uniform meshes
  mesh                    unknowns  chip [C]  error [C]
  16 x 16                      255     31.106     -0.720
  32 x 32                     1023     31.741     -0.085
  64 x 64                     4095     31.782     -0.045
  128 x 128                  16383     31.824     -0.003

3. Meshes graded towards the chip
  grading                 unknowns  chip [C]  error [C]
  1.000, 3 levels               97     31.627     -0.200
  0.500, 4 levels              194     31.758     -0.069
  0.250, 5 levels              648     31.808     -0.019
  0.125, 6 levels             2313     31.824     -0.003
@endcode

The map shows the temperature rise in whole degrees: highest at the chip, falling to nothing at the
sinks on the left and right. The bands of equal temperature meet the insulated top and bottom
edges at right angles, as no heat crosses them. The chip reaches 31.83 °C.

The uniform meshes converge to it slowly: 16,383 unknowns for an error of 3 mK. The graded meshes
get there with far fewer: the same 3 mK with 2,313 unknowns, seven times fewer, and 19 mK with 648,
where the uniform mesh with 4,095 is still 45 mK off. The errors on the coarse meshes are negative:
the bilinear function cuts the top off the peak between its nodes, and the coarse quadrature
underestimates the narrow source. The reference is itself roughly 1 mK from the exact value.

## Things to try

1. Move the chip next to an insulated edge. Does the chip get hotter, and why?
2. Make the plate copper, 400 W/(m K). How does the temperature rise change?
3. Refine only within 4 sigma of the chip instead of grading the mesh. Where does the error stop
   falling, and why do the coarse elements far from the chip matter?

## The code

The Python version, `heat_conduction.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python heat_conduction.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include heat_conduction.cpp
- <b class="tab-title">Python</b>
  \include heat_conduction.py

</div>
