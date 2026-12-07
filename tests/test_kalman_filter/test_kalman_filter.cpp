// The linear Kalman filter, on a state of more than one element

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/kalman_filter.h"
#include "bitsim/estimation/kf_model_base.h"

#include <gtest/gtest.h>

#include <any>
#include <map>
#include <string>

namespace
{
using bitsim::DynMat;
using bitsim::DynVec;
using bitsim::real_t;
using bitsim::estimation::KalmanFilter;
using bitsim::estimation::KalmanFilterConfig;
using bitsim::estimation::KFModelBase;
using bitsim::estimation::KFMotionModelBase;

using Motion = KFMotionModelBase<DynMat<real_t>, DynVec<real_t>>;
using Observation = KFModelBase<DynMat<real_t>>;

DynMat<real_t> mat(std::initializer_list<std::initializer_list<real_t>> rows)
{
    DynMat<real_t> m(rows.size(), rows.begin()->size());
    int i = 0;
    for (const auto &row : rows)
    {
        int j = 0;
        for (real_t v : row)
        {
            m(i, j++) = v;
        }
        ++i;
    }
    return m;
}

DynVec<real_t> vec(std::initializer_list<real_t> values)
{
    DynVec<real_t> v(values.size());
    int i = 0;
    for (real_t x : values)
    {
        v[i++] = x;
    }
    return v;
}

TEST(TestKalmanFilter, PredictsAndUpdatesAStateOfTwoElements)
{
    // position and velocity, with the position measured
    const real_t dt = 0.5;
    Motion motion;
    DynMat<real_t> F = mat({{1.0, dt}, {0.0, 1.0}});
    motion.add_matrix("F", F);
    motion.set_state(vec({1.0, 2.0}));
    Observation observation;
    DynMat<real_t> H = mat({{1.0, 0.0}});
    observation.add_matrix("H", H);

    KalmanFilterConfig<Motion, Observation> config;
    config.motion_model = &motion;
    config.observation_model = &observation;
    config.B = mat({{0.0}, {dt}}); // the input accelerates
    config.P = mat({{1.0, 0.0}, {0.0, 1.0}});
    config.Q = mat({{0.0, 0.0}, {0.0, 0.0}});
    config.K = mat({{0.0}, {0.0}});
    config.R = mat({{1.0}});
    KalmanFilter<Motion, Observation> kf(config);

    // predict: x = F x + B u = (1 + 0.5 * 2, 2 + 0.5 * 2) = (2, 3), P = F P F^T
    kf.predict({{"u", std::any(vec({2.0}))}, {"w", std::any(vec({0.0, 0.0}))}});
    EXPECT_DOUBLE_EQ(kf.get_state()[0], 2.0);
    EXPECT_DOUBLE_EQ(kf.get_state()[1], 3.0);
    EXPECT_DOUBLE_EQ(kf["P"](0, 0), 1.25);
    EXPECT_DOUBLE_EQ(kf["P"](0, 1), 0.5);
    EXPECT_DOUBLE_EQ(kf["P"](1, 1), 1.0);

    // update with z = 3: S = 1.25 + 1, K = (1.25, 0.5) / 2.25, x += K (3 - 2)
    kf.update({{"z", std::any(vec({3.0}))}});
    EXPECT_NEAR(kf.get_state()[0], 2.0 + 1.25 / 2.25, 1e-12);
    EXPECT_NEAR(kf.get_state()[1], 3.0 + 0.5 / 2.25, 1e-12);
    EXPECT_NEAR(kf["P"](0, 0), 1.25 - 1.25 * 1.25 / 2.25, 1e-12);
}

} // namespace
