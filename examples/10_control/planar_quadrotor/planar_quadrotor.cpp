// A quadrotor in two dimensions: an LQR designed on the planar model flies the planar model and
// the full quadrotor the same way.
//
// Usage: planar_quadrotor
//
// The planar model has six states, the position east and down, the roll and their rates, and two
// inputs, the thrust and the roll torque. An LQR designed on it, at hover, moves the drone 3 m
// east and 1 m up. The same controller then flies the full twelve-state quadrotor, whose rotor
// speeds quadrotor_mixer works out from the thrust and the torque. The example exits with an
// error if either does not get there, or if the two do not fly the same way.
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/lqr.h"
#include "bitsim/control/quadrotor_flight_controller.h"
#include "bitsim/dynamics/planar_quadrotor_dynamics.h"
#include "bitsim/dynamics/quadrotor_dynamics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace planar_quadrotor_example
{

using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::uint_t;
using bitsim::control::Matrix;
using bitsim::control::Vector;
using bitsim::dynamics::PlanarQuadrotorDynamics;
using bitsim::dynamics::PlanarQuadrotorInput;
using bitsim::dynamics::PlanarQuadrotorState;
using bitsim::dynamics::QuadrotorDynamics;
using bitsim::dynamics::QuadrotorDynamicsConfig;
using namespace bitsim::dynamics::planar_quadrotor;

const real_t STEP_SIZE = 0.001;     // [s] of the dynamics
const real_t CONTROL_PERIOD = 0.01; // [s] the LQR runs at 100 Hz
const uint_t SUB_STEPS = 10;        // dynamics steps per control period
const real_t MOVE_AT = 1.0;         // when the target moves [s]
const real_t DURATION = 8.0;        // [s]
const real_t PRINT_PERIOD = 0.5;    // [s]
const real_t ARRIVED = 0.05;        // within this of the target, the drone has arrived [m]

// The quadrotor of the other quadrotor examples
QuadrotorDynamicsConfig quadrotor_config()
{
    QuadrotorDynamicsConfig config;
    config.dt = STEP_SIZE;
    config.mass = 0.468;
    config.l = 0.225;
    config.k_1 = 2.980e-6;
    config.k_2 = 1.140e-7;
    config.Jx = 4.856e-3;
    config.Jy = 4.856e-3;
    config.Jz = 8.801e-3;
    config.drag = 0.25;
    return config;
}

// Hover at a point: level and still
PlanarQuadrotorState hover_at(real_t east, real_t down)
{
    PlanarQuadrotorState x = PlanarQuadrotorState::Zero();
    x[Y] = east;
    x[Z] = down;
    return x;
}

// The largest roll torque the rotors can give with the thrust T, none of them stopped or at its
// fastest. quadrotor_mixer() clamps each rotor to what it can do, and a clamped rotor no longer
// gives only roll: it pitches and yaws the drone too, out of the plane
real_t max_roll_torque(const QuadrotorDynamicsConfig &config, real_t thrust, real_t max_rotor_speed)
{
    const real_t a = thrust / (4.0 * config.k_1);
    const real_t room = std::max(0.0, std::min(a, max_rotor_speed * max_rotor_speed - a));
    // a roll of tau takes s = tau / (2 l k_1) from one rotor and gives it to the other on the
    // plus layout, tau / (4 d k_1) from two and to two on the X, with d = l / sqrt(2)
    const real_t arm = config.layout == bitsim::dynamics::QuadrotorLayout::PLUS
                           ? 2.0 * config.l
                           : 4.0 * config.l / std::sqrt(2.0);
    return arm * config.k_1 * room;
}

// A drone, the planar model or the full one, and how it flew
struct Flight
{
    real_t max_roll{0.0};    // [rad]
    real_t arrived_at{-1.0}; // when it came within ARRIVED of the target for good [s]
};

void record(Flight &flight, const PlanarQuadrotorState &x, const PlanarQuadrotorState &target,
            real_t time)
{
    flight.max_roll = std::max(flight.max_roll, std::abs(x[PHI]));
    const real_t off = std::hypot(x[Y] - target[Y], x[Z] - target[Z]);
    if (off > ARRIVED)
    {
        flight.arrived_at = -1.0;
    }
    else if (flight.arrived_at < 0.0 && time > MOVE_AT)
    {
        flight.arrived_at = time;
    }
}

} // namespace planar_quadrotor_example

int main()
{
    using namespace planar_quadrotor_example;

    const QuadrotorDynamicsConfig config = quadrotor_config();
    const real_t max_rotor_speed =
        bitsim::control::QuadrotorFlightController(config).max_rotor_speed();
    const real_t max_thrust = 4.0 * config.k_1 * max_rotor_speed * max_rotor_speed;

    const PlanarQuadrotorState start = hover_at(0.0, -2.0);
    const PlanarQuadrotorState goal = hover_at(3.0, -3.0);
    PlanarQuadrotorDynamics planar(config, start);
    auto state = bitsim::dynamics::to_quadrotor_state(start);
    QuadrotorDynamics full(config, state);
    const PlanarQuadrotorInput u_hover = planar.hover_input();

    // The model linearised at hover, in closed form, and held over a control period
    const auto continuous = planar.hover_model();
    const auto model =
        bitsim::control::discretise(Matrix(continuous.A), Matrix(continuous.B), CONTROL_PERIOD);

    // Bryson's rule: each weight is one over the square of how much is acceptable: 0.5 m of
    // position, 0.3 rad of roll, 1 m/s, 2 rad/s; 2 N of thrust and 0.05 N m of torque
    Vector q(6);
    q << 4, 4, 11, 1, 1, 0.25;
    Vector r(2);
    r << 0.25, 400;
    const auto lqr = bitsim::control::dlqr(model.A, model.B, q.asDiagonal().toDenseMatrix(),
                                           r.asDiagonal().toDenseMatrix());
    std::printf("LQR designed on the planar model at hover, K =\n");
    for (int i = 0; i < 2; ++i)
    {
        std::printf("  %s", i == 0 ? "thrust" : "torque");
        for (int j = 0; j < 6; ++j)
        {
            std::printf(" %8.3f", lqr.K(i, j));
        }
        std::printf("\n");
    }

    Flight planar_flight;
    Flight full_flight;
    real_t most_apart = 0.0;   // the largest distance between the two drones [m]
    real_t out_of_plane = 0.0; // the full drone's largest north position, pitch or yaw

    std::printf("\n time [s]   planar east, up [m]   full east, up [m]   apart [m]\n");
    const auto steps = static_cast<uint_t>(std::lround(DURATION / CONTROL_PERIOD));
    const auto print_every = static_cast<uint_t>(std::lround(PRINT_PERIOD / CONTROL_PERIOD));
    for (uint_t k = 0; k <= steps; ++k)
    {
        const real_t time = k * CONTROL_PERIOD;
        const PlanarQuadrotorState target = time < MOVE_AT ? start : goal;
        const PlanarQuadrotorState x_full = bitsim::dynamics::to_planar_state(full);

        record(planar_flight, planar.state(), target, time);
        record(full_flight, x_full, target, time);
        const real_t apart =
            std::hypot(planar.state()[Y] - x_full[Y], planar.state()[Z] - x_full[Z]);
        most_apart = std::max(most_apart, apart);
        out_of_plane = std::max({out_of_plane, std::abs(full.get_position()[0]),
                                 std::abs(full.theta()), std::abs(full.psi())});
        if (k % print_every == 0)
        {
            std::printf("  %7.1f   (%5.2f, %5.2f)          (%5.2f, %5.2f)         %7.4f\n", time,
                        planar.state()[Y], -planar.state()[Z], x_full[Y], -x_full[Z], apart);
        }
        if (k == steps)
        {
            break;
        }

        // the LQR, u = u_hover - K (x - x_target), each drone on its own state; a rotor cannot
        // push down, nor more than its motor allows, so the thrust and then the torque are
        // limited to what the rotors can give
        const auto control = [&](const PlanarQuadrotorState &x)
        {
            const Vector error = x - target;
            PlanarQuadrotorInput u = u_hover - lqr.K * error;
            u[THRUST] = std::clamp(u[THRUST], 0.0, max_thrust);
            const real_t max_torque = max_roll_torque(config, u[THRUST], max_rotor_speed);
            u[TORQUE] = std::clamp(u[TORQUE], -max_torque, max_torque);
            return u;
        };
        const PlanarQuadrotorInput u_planar = control(planar.state());
        const PlanarQuadrotorInput u_full = control(x_full);
        const auto rotors = bitsim::control::quadrotor_mixer(
            config, u_full[THRUST], RealColVec3d(u_full[TORQUE], 0.0, 0.0), max_rotor_speed);
        for (uint_t s = 0; s < SUB_STEPS; ++s)
        {
            planar.step(u_planar, STEP_SIZE);
            full.integrate(rotors);
        }
    }

    std::printf("\n          largest roll [rad]   within %.2f m of the target after [s]\n",
                ARRIVED);
    std::printf("planar    %18.3f   %37.2f\n", planar_flight.max_roll,
                planar_flight.arrived_at - MOVE_AT);
    std::printf("full      %18.3f   %37.2f\n", full_flight.max_roll,
                full_flight.arrived_at - MOVE_AT);
    // out of the plane by no more than rounding, or by how much
    std::printf("\nThe two were at most %.4f m apart; ", most_apart);
    if (out_of_plane < 1.0e-9)
    {
        std::printf("the full drone stayed in the plane\n");
    }
    else
    {
        std::printf("the full drone left the plane by %.1e\n", out_of_plane);
    }

    if (planar_flight.arrived_at < 0.0 || full_flight.arrived_at < 0.0)
    {
        std::printf("A drone did not get to the target\n");
        return 1;
    }
    if (most_apart > ARRIVED || out_of_plane > 1.0e-6)
    {
        std::printf("The full drone did not fly as the planar one\n");
        return 1;
    }
    return 0;
}
