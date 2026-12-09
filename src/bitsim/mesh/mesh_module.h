#ifndef BITSIM_MESH_MESH_MODULE_H
#define BITSIM_MESH_MESH_MODULE_H

/**
 * @defgroup bitsim_mesh bitsim::mesh
 * @brief 2D meshes of nodes and elements, for the planning grids and, later, finite elements.
 *
 * - QuadMesh: a rectangle cut into quadrilateral elements, with their nodes, the elements across
 *   each side and the element that contains a point. The rectangle is a structured array of root
 *   elements, each the root of a quadtree, so the mesh can be refined and coarsened locally. It
 *   is kept 2:1 balanced, and records the hanging nodes where a side meets two finer elements;
 * - ElementField: a value on every element of a mesh, such as whether it is occupied, which is
 *   carried over when the mesh is adapted;
 * - supercover(): the cells of a structured array that the line between two of them crosses.
 *
 * OccupancyGrid and ProbabilityGrid of bitsim::planning are each a uniform QuadMesh with an
 * ElementField on it.
 */

#endif // BITSIM_MESH_MESH_MODULE_H
