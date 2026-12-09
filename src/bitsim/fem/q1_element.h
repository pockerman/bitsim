#ifndef BITSIM_FEM_Q1_ELEMENT_H
#define BITSIM_FEM_Q1_ELEMENT_H

#include "bitsim/bitsim_types.h"

#include <array>

namespace bitsim
{
namespace fem
{

/**
 * @ingroup bitsim_fem
 * @brief The bilinear (Q1) element on the reference square [-1, 1]^2.
 *
 * It has a shape function for each corner, in the order of QuadElement::nodes: counter-clockwise
 * from (-1, -1). Shape function i is 1 at corner i and 0 at the others:
 * \f$N_i(\xi, \eta) = \tfrac14 (1 + \xi_i \xi)(1 + \eta_i \eta)\f$.
 *
 * An element of a QuadMesh with axis-aligned sides is the image of the square under
 * \f$x = x_0 + (1 + \xi)\,w/2\f$, \f$y = y_0 + (1 + \eta)\,h/2\f$, so the derivatives in x and y
 * are those in \f$\xi\f$ and \f$\eta\f$ times 2/w and 2/h, and an area is (w h / 4) times one
 * on the square.
 */
namespace q1
{

/// The corners of the reference square, counter-clockwise from (-1, -1)
inline constexpr std::array<std::array<real_t, 2>, 4> CORNERS{
    {{-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}}};

///
/// @brief The four shape functions at (xi, eta)
///
inline std::array<real_t, 4> values(real_t xi, real_t eta) noexcept
{
    std::array<real_t, 4> n{};
    for (std::size_t i = 0; i < 4; ++i)
    {
        n[i] = 0.25 * (1.0 + CORNERS[i][0] * xi) * (1.0 + CORNERS[i][1] * eta);
    }
    return n;
}

///
/// @brief The derivatives of the four shape functions in xi and eta, at (xi, eta)
///
inline std::array<std::array<real_t, 2>, 4> reference_gradients(real_t xi, real_t eta) noexcept
{
    std::array<std::array<real_t, 2>, 4> g{};
    for (std::size_t i = 0; i < 4; ++i)
    {
        g[i][0] = 0.25 * CORNERS[i][0] * (1.0 + CORNERS[i][1] * eta);
        g[i][1] = 0.25 * CORNERS[i][1] * (1.0 + CORNERS[i][0] * xi);
    }
    return g;
}

} // namespace q1
} // namespace fem
} // namespace bitsim

#endif // BITSIM_FEM_Q1_ELEMENT_H
