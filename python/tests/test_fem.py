"""bitsim.fem: finite elements on a QuadMesh."""

import math

import numpy as np
import pytest

import bitsim

if not hasattr(bitsim._bitsim, "fem"):
    pytest.skip("bitsim was built without the finite elements", allow_module_level=True)

from bitsim.fem import (PoissonProblem, apply_constraints, evaluate,  # noqa: E402
                        gauss_legendre, gradient, l2_error, node_constraints)
from bitsim.mesh import QuadMesh, Side  # noqa: E402

SIDES = (Side.X_MIN, Side.X_MAX, Side.Y_MIN, Side.Y_MAX)


def refined_square():
    mesh = QuadMesh.rectangle(4, 4, 0.25, 0.25)
    for _ in range(2):
        mesh.refine([mesh.find_element((0.01, 0.01))])
    return mesh


def test_gauss_legendre():
    rule = gauss_legendre(3)
    assert len(rule) == 3
    assert sum(w for _, w in rule) == pytest.approx(2.0)
    assert sum(w * x ** 4 for x, w in rule) == pytest.approx(2.0 / 5.0)


def test_patch_test_with_hanging_nodes():
    mesh = refined_square()
    assert mesh.hanging_nodes
    exact = lambda p: 1.0 + 2.0 * p[0] - 3.0 * p[1]  # noqa: E731
    problem = PoissonProblem(mesh)
    for side in SIDES:
        problem.set_dirichlet(side, exact)
    u = problem.solve()
    assert isinstance(u, np.ndarray)
    assert u.shape == (mesh.n_nodes,)
    nodes = np.array([mesh.node(n) for n in range(mesh.n_nodes)])
    assert np.allclose(u, 1.0 + 2.0 * nodes[:, 0] - 3.0 * nodes[:, 1], atol=1e-12)
    assert evaluate(mesh, u, (0.3, 0.6)) == pytest.approx(exact((0.3, 0.6)))
    assert gradient(mesh, u, (0.3, 0.6)) == pytest.approx((2.0, -3.0))
    assert l2_error(mesh, u, exact) < 1e-12
    assert math.isnan(evaluate(mesh, u, (2.0, 0.5)))


def test_convergence_and_constraints():
    sine = lambda p: math.sin(math.pi * p[0]) * math.sin(math.pi * p[1])  # noqa: E731
    errors = []
    for n in (8, 16):
        mesh = QuadMesh.rectangle(n, n, 1.0 / n, 1.0 / n)
        problem = PoissonProblem(mesh)
        problem.set_source(lambda p: 2.0 * math.pi ** 2 * sine(p))
        for side in SIDES:
            problem.set_dirichlet(side, lambda p: 0.0)
        errors.append(l2_error(mesh, problem.solve(), sine))
    assert math.log2(errors[0] / errors[1]) == pytest.approx(2.0, abs=0.1)

    mesh = refined_square()
    constraints = node_constraints(mesh)
    hanging = mesh.hanging_nodes[0]
    assert sorted(constraints[hanging.node]) == sorted([(hanging.ends[0], 0.5),
                                                        (hanging.ends[1], 0.5)])
    values = apply_constraints(mesh, np.zeros(mesh.n_nodes) + 2.0)
    assert np.allclose(values, 2.0)


def test_errors():
    mesh = refined_square()
    problem = PoissonProblem(mesh)
    with pytest.raises(Exception):
        problem.solve()  # nothing holds the solution
    with pytest.raises(ValueError):
        problem.fix_node(mesh.hanging_nodes[0].node, 1.0)
    with pytest.raises(ValueError):
        evaluate(mesh, [0.0, 1.0], (0.5, 0.5))
    problem.fix_node(0, 3.0)
    assert problem.n_unknowns == mesh.n_nodes - len(mesh.hanging_nodes) - 1
    assert np.allclose(problem.solve(), 3.0)
