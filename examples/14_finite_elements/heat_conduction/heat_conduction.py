"""Steady heat conduction in a plate, solved with finite elements.

A chip on an aluminium plate dissipates 5 W; two edges of the plate are held at 25 C by heat
sinks and the other two are insulated. The temperature satisfies -div(k grad T) = f, with f the
heat the chip puts into the plate. The example solves it on uniform meshes and on meshes graded
towards the chip, and compares how many unknowns each needs to get the chip's temperature right.

The Python version of heat_conduction.cpp; it prints the same.

Usage: python heat_conduction.py
"""

import math

from bitsim.fem import PoissonProblem, evaluate
from bitsim.mesh import QuadMesh, Side
from bitsim.printing import print_title

SIZE = 0.2          # the side of the square plate [m]
CONDUCTANCE = 0.4   # the conductivity of aluminium, 200 W/(m K), times 2 mm [W/K]
SINK = 25.0         # the temperature of the heat sinks [C]
POWER = 5.0         # the heat the chip dissipates [W]
SIGMA = 0.004       # the size of the chip: the spread of its heat [m]
CHIP = (0.07, 0.1)  # where it is [m]


def source(p):
    """The heat the chip puts into the plate [W/m^2]: a Gaussian with a total of POWER"""
    r2 = (p[0] - CHIP[0]) ** 2 + (p[1] - CHIP[1]) ** 2
    return POWER / (2.0 * math.pi * SIGMA * SIGMA) * math.exp(-r2 / (2.0 * SIGMA * SIGMA))


def solve(mesh):
    problem = PoissonProblem(mesh)
    problem.set_conductivity(lambda p: CONDUCTANCE)
    problem.set_source(source)
    problem.set_quadrature_order(3)
    # the heat sinks on the left and right; the top and bottom are insulated, the default
    problem.set_dirichlet(Side.X_MIN, lambda p: SINK)
    problem.set_dirichlet(Side.X_MAX, lambda p: SINK)
    return problem.solve()


def graded_towards_chip(grading):
    """A mesh graded towards the chip: from 8 x 8 elements, an element is split while it is
    wider than grading times its distance from the chip plus SIGMA, so the elements are small at
    the chip and grow in proportion to the distance from it"""
    mesh = QuadMesh.rectangle(8, 8, SIZE / 8, SIZE / 8)
    while True:
        split = []
        for e in range(mesh.n_elements):
            lo, hi = mesh.bounds(e)
            dx = max(lo[0] - CHIP[0], 0.0, CHIP[0] - hi[0])
            dy = max(lo[1] - CHIP[1], 0.0, CHIP[1] - hi[1])
            if hi[0] - lo[0] > grading * (math.hypot(dx, dy) + SIGMA):
                split.append(e)
        if not split:
            return mesh
        mesh.refine(split)


def n_unknowns(mesh):
    """The nodes that are neither hanging nor on a heat sink"""
    on_sinks = sum(1 for n in range(mesh.n_nodes) if mesh.node(n)[0] in (0.0, SIZE))
    return mesh.n_nodes - len(mesh.hanging_nodes) - on_sinks


def report(name, mesh, reference):
    t = solve(mesh)
    peak = evaluate(mesh, t, CHIP)
    print(f"  {name:<24}{n_unknowns(mesh):8d}{peak:11.3f}{peak - reference:11.3f}")


def draw(mesh, t):
    """The plate from above, a character 5 mm wide and 10 mm high: the temperature rise over the
    sinks, in whole degrees, 9 for 9 or more"""
    cols, rows = 40, 20
    for r in range(rows - 1, -1, -1):
        line = ""
        for c in range(cols):
            p = ((c + 0.5) * SIZE / cols, (r + 0.5) * SIZE / rows)
            rise = evaluate(mesh, t, p) - SINK
            digit = int(min(math.floor(rise), 9.0))
            line += chr(ord("0") + max(digit, 0))
        print(f"  |{line}|")


def main():
    # the reference: a uniform mesh far finer than the others, 256 x 256
    fine = QuadMesh.rectangle(256, 256, SIZE / 256, SIZE / 256)
    t_fine = solve(fine)
    reference = evaluate(fine, t_fine, CHIP)

    print_title("1. The temperature of the plate")
    print(f"  20 x 20 cm, the sinks on the left and right at {SINK:g} C, the chip of {POWER:g} W "
          f"at ({CHIP[0]:g}, {CHIP[1]:g}) m")
    print("  the rise over the sinks, in degrees:\n")
    draw(fine, t_fine)
    print(f"\n  the chip reaches {reference:.3f} C on the 256 x 256 reference mesh, "
          f"{n_unknowns(fine)} unknowns")

    print_title("2. Uniform meshes")
    print("  mesh                    unknowns  chip [C]  error [C]")
    for n in (16, 32, 64, 128):
        report(f"{n} x {n}", QuadMesh.rectangle(n, n, SIZE / n, SIZE / n), reference)

    print_title("3. Meshes graded towards the chip")
    print("  grading                 unknowns  chip [C]  error [C]")
    for grading in (1.0, 0.5, 0.25, 0.125):
        mesh = graded_towards_chip(grading)
        report(f"{grading:.3f}, {mesh.max_level} levels", mesh, reference)


if __name__ == "__main__":
    main()
