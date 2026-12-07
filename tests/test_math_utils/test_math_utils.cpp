#include "bitsim/bitsim_types.h"
#include "bitsim/maths/math_utils.h"

#include <gtest/gtest.h>

#include <cmath>

namespace
{
using bitsim::real_t;
using bitsim::RealColVec2d;
using bitsim::maths::rk4_step;

TEST(TestRK4, OneStepIsTheTaylorPolynomialOfOrderFour)
{
    // x' = -x: one step multiplies x by 1 - h + h^2/2 - h^3/6 + h^4/24
    const real_t h = 0.1;
    const auto f = [](real_t, const RealColVec2d &x) { return RealColVec2d(-x); };
    const RealColVec2d x = rk4_step(f, 0.0, RealColVec2d(1.0, 2.0), h);
    const real_t factor = 1.0 - h + h * h / 2.0 - h * h * h / 6.0 + h * h * h * h / 24.0;
    EXPECT_NEAR(x[0], factor, 1e-15);
    EXPECT_NEAR(x[1], 2.0 * factor, 1e-15);
}

TEST(TestRK4, IsFourthOrder)
{
    // the harmonic oscillator over one period: halving h divides the error by about 16
    const auto f = [](real_t, const RealColVec2d &x) { return RealColVec2d(x[1], -x[0]); };
    auto error = [&](int n)
    {
        const real_t h = 2.0 * M_PI / n;
        RealColVec2d x(1.0, 0.0);
        for (int i = 0; i < n; ++i)
        {
            x = rk4_step(f, i * h, x, h);
        }
        return (x - RealColVec2d(1.0, 0.0)).norm();
    };
    const real_t ratio = error(40) / error(80);
    EXPECT_NEAR(ratio, 16.0, 0.5);
}

TEST(TestRK4, UsesTheTimeOfEachStage)
{
    // x' = t^3 from t = 1: RK4 integrates a cubic in t exactly, as Simpson's rule does
    const auto f = [](real_t t, const RealColVec2d &) { return RealColVec2d(t * t * t, 0.0); };
    const real_t t = 1.0, h = 0.5;
    const RealColVec2d x = rk4_step(f, t, RealColVec2d(0.0, 0.0), h);
    EXPECT_NEAR(x[0], (std::pow(t + h, 4) - std::pow(t, 4)) / 4.0, 1e-14);
}

} // namespace
