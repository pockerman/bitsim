#ifndef BITSIM_FEM_QUADRATURE_H
#define BITSIM_FEM_QUADRATURE_H

#include "bitsim/bitsim_types.h"

#include <array>
#include <stdexcept>
#include <vector>

namespace bitsim
{
namespace fem
{

///
/// @ingroup bitsim_fem
/// @brief A point of a quadrature rule and its weight
///
struct QuadraturePoint
{
    real_t x{0.0};      ///< on [-1, 1]
    real_t weight{0.0}; ///< the weights of a rule sum to 2, the length of [-1, 1]
};

///
/// @ingroup bitsim_fem
/// @brief The n-point Gauss-Legendre rule on [-1, 1], exact for polynomials of degree up to
/// 2n - 1. Throws std::invalid_argument for n outside [1, 4]
///
inline std::vector<QuadraturePoint> gauss_legendre(uint_t n)
{
    switch (n)
    {
    case 1:
        return {{0.0, 2.0}};
    case 2:
    {
        const real_t x = 0.57735026918962576451; // 1 / sqrt(3)
        return {{-x, 1.0}, {x, 1.0}};
    }
    case 3:
    {
        const real_t x = 0.77459666924148337704; // sqrt(3 / 5)
        return {{-x, 5.0 / 9.0}, {0.0, 8.0 / 9.0}, {x, 5.0 / 9.0}};
    }
    case 4:
    {
        const real_t x1 = 0.33998104358485626480;
        const real_t x2 = 0.86113631159405257522;
        const real_t w1 = 0.65214515486254614263;
        const real_t w2 = 0.34785484513745385737;
        return {{-x2, w2}, {-x1, w1}, {x1, w1}, {x2, w2}};
    }
    default:
        throw std::invalid_argument("gauss_legendre: n must be from 1 to 4");
    }
}

///
/// @ingroup bitsim_fem
/// @brief A point of a quadrature rule on the square [-1, 1]^2 and its weight
///
struct QuadraturePoint2D
{
    std::array<real_t, 2> x{0.0, 0.0}; ///< (xi, eta) on [-1, 1]^2
    real_t weight{0.0};                ///< the weights of a rule sum to 4, the area of the square
};

///
/// @ingroup bitsim_fem
/// @brief The tensor product of the n-point Gauss-Legendre rule with itself on [-1, 1]^2: n^2
/// points, exact for polynomials of degree up to 2n - 1 in each variable
///
inline std::vector<QuadraturePoint2D> gauss_legendre_2d(uint_t n)
{
    const auto rule = gauss_legendre(n);
    std::vector<QuadraturePoint2D> points;
    points.reserve(rule.size() * rule.size());
    for (const auto &py : rule)
    {
        for (const auto &px : rule)
        {
            points.push_back({{px.x, py.x}, px.weight * py.weight});
        }
    }
    return points;
}

} // namespace fem
} // namespace bitsim

#endif // BITSIM_FEM_QUADRATURE_H
