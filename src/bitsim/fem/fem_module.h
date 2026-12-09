#ifndef BITSIM_FEM_FEM_MODULE_H
#define BITSIM_FEM_FEM_MODULE_H

/**
 * @defgroup bitsim_fem bitsim::fem
 * @brief Finite elements on a mesh::QuadMesh, locally refined or not.
 *
 * - gauss_legendre(), gauss_legendre_2d(): Gauss quadrature on [-1, 1] and on its square;
 * - q1: the bilinear element on the reference square, its shape functions and their gradients;
 * - node_constraints(), apply_constraints(): the values at the hanging nodes, which keep a
 *   function continuous over a locally refined mesh;
 * - evaluate(), gradient(), l2_error(), h1_seminorm_error(): a bilinear function given by its
 *   nodal values, and how far it is from an exact one;
 * - PoissonProblem: the diffusion-reaction equation \f$-\nabla \cdot (k \nabla u) + c\,u = f\f$,
 *   steady heat conduction among others, with Dirichlet and Neumann sides and fixed nodes.
 */

#endif // BITSIM_FEM_FEM_MODULE_H
