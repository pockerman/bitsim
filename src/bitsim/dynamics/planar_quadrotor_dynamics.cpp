#include "bitsim/dynamics/planar_quadrotor_dynamics.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/maths/math_utils.h"

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace bitsim
{
namespace dynamics
{

PlanarQuadrotorDynamics::PlanarQuadrotorDynamics(const QuadrotorDynamicsConfig &config,
                                                 const PlanarQuadrotorState &state)
    : config_(config), state_(state)
{
    if (!(config_.mass > 0.0 && config_.Jx > 0.0 && config_.drag >= 0.0))
    {
        throw std::invalid_argument("PlanarQuadrotorDynamics: the mass and Jx must be positive, "
                                    "and the drag not negative");
    }
}

real_t PlanarQuadrotorDynamics::gravity_() const
{
    return config_.use_gravity ? consts::maths::G : 0.0;
}

PlanarQuadrotorState PlanarQuadrotorDynamics::derivative(const PlanarQuadrotorState &x,
                                                         const PlanarQuadrotorInput &input) const
{
    using namespace planar_quadrotor;
    const real_t m = config_.mass;
    const real_t c = config_.drag;
    const real_t T = input[THRUST];
    const real_t phi = x[PHI];

    PlanarQuadrotorState d;
    d << x[Y_DOT], x[Z_DOT], x[PHI_DOT], (T * std::sin(phi) - c * x[Y_DOT]) / m,
        gravity_() - (T * std::cos(phi) + c * x[Z_DOT]) / m, input[TORQUE] / config_.Jx;
    return d;
}

void PlanarQuadrotorDynamics::step(const PlanarQuadrotorInput &input, real_t dt)
{
    state_ =
        maths::rk4_step([&](real_t, const PlanarQuadrotorState &x) { return derivative(x, input); },
                        time_, state_, dt);
    time_ += dt;
}

PlanarQuadrotorInput PlanarQuadrotorDynamics::hover_input() const
{
    return PlanarQuadrotorInput(config_.mass * gravity_(), 0.0);
}

PlanarQuadrotorLinearModel PlanarQuadrotorDynamics::hover_model() const
{
    using namespace planar_quadrotor;
    const real_t m = config_.mass;
    const real_t c = config_.drag;

    PlanarQuadrotorLinearModel model;
    model.A.setZero();
    model.B.setZero();
    model.A(Y, Y_DOT) = 1.0;
    model.A(Z, Z_DOT) = 1.0;
    model.A(PHI, PHI_DOT) = 1.0;
    // tilted by phi, the thrust that carries the weight pushes east by m g phi
    model.A(Y_DOT, PHI) = gravity_();
    model.A(Y_DOT, Y_DOT) = -c / m;
    model.A(Z_DOT, Z_DOT) = -c / m;
    // more thrust, up, is -z
    model.B(Z_DOT, THRUST) = -1.0 / m;
    model.B(PHI_DOT, TORQUE) = 1.0 / config_.Jx;
    return model;
}

SysState<12> to_quadrotor_state(const PlanarQuadrotorState &x)
{
    using namespace planar_quadrotor;
    // the velocity in the body's axes: the world's turned by -phi about x
    const real_t c = std::cos(x[PHI]);
    const real_t s = std::sin(x[PHI]);
    const real_t v = c * x[Y_DOT] + s * x[Z_DOT];
    const real_t w = -s * x[Y_DOT] + c * x[Z_DOT];
    std::array<std::pair<std::string, real_t>, 12> values{{{"x", 0.0},
                                                           {"y", x[Y]},
                                                           {"z", x[Z]},
                                                           {"u", 0.0},
                                                           {"v", v},
                                                           {"w", w},
                                                           {"p", x[PHI_DOT]},
                                                           {"q", 0.0},
                                                           {"r", 0.0},
                                                           {"phi", x[PHI]},
                                                           {"theta", 0.0},
                                                           {"psi", 0.0}}};
    return SysState<12>(std::move(values));
}

PlanarQuadrotorState to_planar_state(const QuadrotorDynamics &quadrotor)
{
    using namespace planar_quadrotor;
    const RealColVec3d p = quadrotor.get_position();
    // the velocity in the world, the body's turned by Rz(psi) Ry(theta) Rx(phi)
    const real_t phi = quadrotor.phi();
    const real_t theta = quadrotor.theta();
    const real_t psi = quadrotor.psi();
    const RealMat3d R = (Eigen::AngleAxis<real_t>(psi, RealColVec3d::UnitZ()) *
                         Eigen::AngleAxis<real_t>(theta, RealColVec3d::UnitY()) *
                         Eigen::AngleAxis<real_t>(phi, RealColVec3d::UnitX()))
                            .toRotationMatrix();
    const RealColVec3d v = R * quadrotor.get_velocity();

    PlanarQuadrotorState x;
    x << p[1], p[2], phi, v[1], v[2], quadrotor.get_angular_velocity()[0];
    return x;
}

} // namespace dynamics
} // namespace bitsim
