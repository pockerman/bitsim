#ifndef BITSIM_FEM_FE_FUNCTION_H
#define BITSIM_FEM_FE_FUNCTION_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/node_field.h"
#include "bitsim/mesh/quad_mesh.h"

#include <functional>
#include <vector>

namespace bitsim
{
namespace fem
{

///
/// @ingroup bitsim_fem
/// @brief A term of a node constraint: a node that is not hanging and its weight
///
struct ConstraintTerm
{
    uint_t node{0};
    real_t weight{0.0};
};

///
/// @ingroup bitsim_fem
/// @brief For each node of the mesh, the nodes that are not hanging that its value is a
/// combination of.
///
/// A node that is not hanging is just itself, with weight 1. A hanging node takes the mean of
/// the nodes at the ends of the side it hangs on, so the bilinear functions on the fine elements
/// either side of it match the one on the coarse element, and a function on the mesh is
/// continuous. An end may itself hang on a coarser side; its terms are then resolved in turn, so
/// every term is a node that is not hanging. The weights of a node sum to 1.
///
std::vector<std::vector<ConstraintTerm>> node_constraints(const mesh::QuadMesh &mesh);

///
/// @ingroup bitsim_fem
/// @brief Set the value at every hanging node from its constraint, so the nodal values are those
/// of a function that is continuous over the mesh
///
void apply_constraints(const mesh::QuadMesh &mesh, mesh::NodeField<real_t> &values);

///
/// @ingroup bitsim_fem
/// @brief The value at the point of the bilinear function with the nodal values: interpolated
/// from the corners of the element that contains it. NaN outside the mesh
///
real_t evaluate(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                const mesh::Point &p);

///
/// @ingroup bitsim_fem
/// @brief The gradient, (d/dx, d/dy), at the point of the bilinear function with the nodal
/// values. On a side between elements it is that of the element find_element() gives. NaN
/// outside the mesh
///
mesh::Point gradient(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                     const mesh::Point &p);

///
/// @ingroup bitsim_fem
/// @brief The L2 norm of the difference between the function with the nodal values and exact,
/// \f$\left(\int (u_h - u)^2\right)^{1/2}\f$, by the order-point Gauss rule on each element
///
real_t l2_error(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                const std::function<real_t(const mesh::Point &)> &exact, uint_t order = 3);

///
/// @ingroup bitsim_fem
/// @brief The H1 seminorm of the difference, the L2 norm of the difference of the gradients,
/// with exact_gradient the gradient of the exact function
///
real_t h1_seminorm_error(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                         const std::function<mesh::Point(const mesh::Point &)> &exact_gradient,
                         uint_t order = 3);

} // namespace fem
} // namespace bitsim

#endif // BITSIM_FEM_FE_FUNCTION_H
