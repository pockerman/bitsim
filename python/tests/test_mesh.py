"""bitsim.mesh: meshes of quadrilateral elements."""

import pytest

from bitsim.mesh import CellIndex, QuadMesh, Side
from bitsim.planning import GridCell, OccupancyGrid


def test_a_rectangle_has_its_nodes_and_elements():
    mesh = QuadMesh.rectangle(3, 2, 0.5, 0.25, origin=(1.0, -1.0))
    assert (mesh.n_nodes, mesh.n_elements) == (12, 6)
    assert mesh.node(0) == pytest.approx((1.0, -1.0))
    e = mesh.element(5)
    assert tuple(e.root) == (2, 1)
    assert e.level == 0
    assert list(e.nodes) == [6, 7, 11, 10]
    lo, hi = mesh.bounds(5)
    assert lo == pytest.approx((2.0, -0.75))
    assert hi == pytest.approx((2.5, -0.5))
    assert mesh.centre(5) == pytest.approx((2.25, -0.625))


def test_neighbours_and_point_location():
    mesh = QuadMesh.rectangle(3, 2, 0.5, 0.25, origin=(1.0, -1.0))
    assert mesh.neighbours(1, Side.X_MAX) == [2]
    assert mesh.neighbours(1, Side.Y_MIN) == []
    assert mesh.find_element((2.5, -0.5)) == 5
    assert mesh.find_element((0.0, 0.0)) is None


def test_bad_sizes_raise():
    with pytest.raises(ValueError):
        QuadMesh.rectangle(0, 2, 0.5, 0.5)
    with pytest.raises(ValueError):
        QuadMesh.rectangle(2, 2, 0.0, 0.5)


def test_grid_cells_are_the_mesh_cells():
    assert GridCell is CellIndex
    grid = OccupancyGrid(4, 3, 0.5, x0=1.0)
    mesh = grid.mesh
    assert (mesh.n_x, mesh.n_y, mesh.h_x) == (4, 3, 0.5)
    cell = grid.to_cell(2.2, 0.7)
    assert mesh.root_element(cell) == mesh.find_element((2.2, 0.7))


def test_refine_and_coarsen():
    mesh = QuadMesh.rectangle(2, 2, 1.0, 1.0)
    changes = mesh.refine([0])
    assert mesh.n_elements == 7
    assert changes.n_old_elements == 4
    assert changes.sources[:4] == [[0]] * 4
    assert mesh.max_level == 1
    assert mesh.is_balanced()
    assert mesh.neighbours(4, Side.X_MIN) == [1, 3]
    assert len(mesh.hanging_nodes) == 2
    assert tuple(mesh.element(3).cell) == (1, 1)

    changes = mesh.coarsen([0, 1, 2, 3])
    assert mesh.n_elements == 4
    assert changes.sources[0] == [0, 1, 2, 3]
    assert mesh.hanging_nodes == []
    assert QuadMesh.MAX_LEVEL == 20
