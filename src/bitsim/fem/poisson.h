#ifndef BITSIM_FEM_POISSON_H
#define BITSIM_FEM_POISSON_H

#include "bitsim/bitsim_export.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/node_field.h"
#include "bitsim/mesh/quad_mesh.h"

#include <array>
#include <functional>
#include <map>

namespace bitsim
{
namespace fem
{

/**
 * @class PoissonProblem
 * @ingroup bitsim_fem
 * @brief The scalar diffusion-reaction equation on a QuadMesh, solved with bilinear finite
 * elements:
 * \f[
 * -\nabla \cdot (k \nabla u) + c\,u = f
 * \f]
 * with \f$k > 0\f$ and \f$c \ge 0\f$. It is the equation of steady heat conduction, with u the
 * temperature, k the conductivity and f the heat source; of electrostatics; and, with k = 1 and
 * c = f = 0, of the harmonic functions.
 *
 * Each side of the rectangle has a boundary condition: Dirichlet, u = g, or Neumann,
 * \f$k\,\partial u/\partial n = q\f$ with n the outward normal, by default q = 0, an insulated
 * side. Where a Dirichlet and a Neumann side meet, the corner is Dirichlet. Single nodes can be
 * fixed as well, for a value held inside the domain.
 *
 * The solution is the bilinear function with a value at each node of the mesh. A hanging node is
 * not an unknown: its value is the mean of those at the ends of its side (node_constraints()), so
 * the solution is continuous on a locally refined mesh. The integrals are by Gauss quadrature on
 * each element, the linear system is sparse, symmetric and positive definite, and it is solved
 * by a sparse Cholesky factorisation.
 *
 * The problem holds a reference to the mesh, which must outlive it.
 */
class BITSIM_EXPORT PoissonProblem
{
  public:
    using Point = mesh::Point;
    using Function = std::function<real_t(const Point &)>;

    explicit PoissonProblem(const mesh::QuadMesh &mesh);

    /// The conductivity k, positive; by default 1
    void set_conductivity(Function k) { k_ = std::move(k); }

    /// The reaction c, not negative; by default 0
    void set_reaction(Function c) { c_ = std::move(c); }

    /// The source f; by default 0
    void set_source(Function f) { f_ = std::move(f); }

    /// The side has u = g
    void set_dirichlet(mesh::Side side, Function g);

    /// The side has \f$k\,\partial u/\partial n = q\f$, n the outward normal. A side is Neumann
    /// with q = 0 unless set otherwise
    void set_neumann(mesh::Side side, Function q);

    ///
    /// @brief Hold the node at the value. Throws std::out_of_range for a node not in the mesh,
    /// and std::invalid_argument for a hanging node, whose value its constraint sets
    ///
    void fix_node(uint_t node, real_t value);

    ///
    /// @brief The number of Gauss points along each direction of an element and of a side, from
    /// 1 to 4; by default 2, which integrates the stiffness of an element with a constant k
    /// exactly
    ///
    void set_quadrature_order(uint_t n);

    ///
    /// @brief The nodal values of the solution, hanging nodes included. Throws std::logic_error
    /// if the problem has no Dirichlet side, no fixed node and no reaction, so its solution is
    /// only fixed up to a constant, and std::runtime_error if the factorisation fails, as for a
    /// k that is not positive
    ///
    mesh::NodeField<real_t> solve() const;

    ///
    /// @brief The number of unknowns of the linear system: the nodes that are neither hanging,
    /// on a Dirichlet side nor fixed
    ///
    uint_t n_unknowns() const;

  private:
    struct Condition
    {
        bool dirichlet{false};
        Function value; // g, or q; none for q = 0
    };

    // The value each node is held at: on a Dirichlet side, or fixed
    std::map<uint_t, real_t> held_nodes_() const;

    const mesh::QuadMesh &mesh_;
    Function k_;
    Function c_;
    Function f_;
    std::array<Condition, 4> sides_;
    std::map<uint_t, real_t> fixed_;
    uint_t order_{2};
};

} // namespace fem
} // namespace bitsim

#endif // BITSIM_FEM_POISSON_H
