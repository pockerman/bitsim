#include "bitsim/actuators/backends/sim_servo_backend.h"
#include "bitsim/actuators/battery.h"
#include "bitsim/actuators/servo.h"
#include "bitsim/bitsim_types.h"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <stdexcept>

namespace
{
using bitsim::real_t;
using namespace bitsim::actuators;
using bitsim::actuators::backends::ServoParameters;
using bitsim::actuators::backends::SIM_ServoBackend;

// The highest speed the servo reaches over the duration
real_t run(SIM_ServoBackend &servo, real_t duration, real_t dt = 0.001)
{
    real_t fastest = 0.0;
    for (int k = 0; k < static_cast<int>(std::lround(duration / dt)); ++k)
    {
        servo.step(dt);
        fastest = std::max(fastest, std::abs(servo.speed()));
    }
    return fastest;
}
} // namespace

TEST(TestServoParameters, PulsesAndAngles)
{
    const ServoParameters p; // 1000 to 2000 us for -60 to 60 degrees
    EXPECT_DOUBLE_EQ(p.pulse_to_angle(1500.0), 0.0);
    EXPECT_DOUBLE_EQ(p.pulse_to_angle(2000.0), p.max_angle);
    EXPECT_DOUBLE_EQ(p.pulse_to_angle(2500.0), p.max_angle); // clamped
    EXPECT_DOUBLE_EQ(p.angle_to_pulse(0.0), 1500.0);
    EXPECT_DOUBLE_EQ(p.angle_to_pulse(p.min_angle), 1000.0);
    // in steps of 1 us: 0.1 rad is 547.7 us from the end
    EXPECT_DOUBLE_EQ(p.angle_to_pulse(0.1), 1548.0);
    EXPECT_NEAR(p.deadband_angle(), 4.0 * 2.0 * p.max_angle / 1000.0, 1.0e-15);

    const ServoParameters micro = ServoParameters::micro();
    EXPECT_DOUBLE_EQ(micro.stall_torque, 0.18);
    EXPECT_DOUBLE_EQ(micro.nominal_voltage, 4.8);

    ServoParameters read;
    read.read(nlohmann::json{{"stall_torque", 2.0}});
    EXPECT_DOUBLE_EQ(read.stall_torque, 2.0);
    EXPECT_DOUBLE_EQ(read.max_speed, ServoParameters().max_speed);
}

TEST(TestSimServoBackend, MovesAtItsTopSpeedAndSettles)
{
    SIM_ServoBackend servo;
    EXPECT_DOUBLE_EQ(servo.angle(), 0.0);
    servo.set_target_angle(servo.parameters().max_angle);
    const real_t fastest = run(servo, 0.1);
    const auto &p = servo.parameters();
    // flat out, less the speed the friction of the gears takes
    const real_t top = p.max_speed * (1.0 - p.friction_torque / p.stall_torque);
    EXPECT_NEAR(fastest, top, 1.0e-9);
    EXPECT_NEAR(servo.angle(), 0.1 * top, 0.01);

    run(servo, 0.5);
    EXPECT_NEAR(servo.angle(), servo.target_angle(), p.deadband_angle() + 1.0e-12);
    EXPECT_DOUBLE_EQ(servo.speed(), 0.0);
    // at rest with no load it draws only its idle current
    EXPECT_NEAR(servo.current(), p.idle_current, 1.0e-12);
}

TEST(TestSimServoBackend, SlowsUnderALoadAndHoldsAgainstIt)
{
    SIM_ServoBackend servo;
    const auto &p = servo.parameters();
    servo.set_load_torque(-0.5); // half the stall torque, against the motion
    servo.set_target_angle(0.5);
    const real_t fastest = run(servo, 1.0);
    EXPECT_NEAR(fastest, p.max_speed * (1.0 - 0.5 - p.friction_torque), 1.0e-9);
    // it gets there, short by what holding the load takes of a proportional controller, and
    // holds it pushing the load and up to the friction of the gears, which takes the rest
    EXPECT_NEAR(servo.angle(), servo.target_angle(), 0.03);
    EXPECT_NEAR(servo.speed(), 0.0, 1.0e-9); // at the edge of what the gears hold
    EXPECT_GE(servo.torque(), 0.5 - p.friction_torque);
    EXPECT_LE(servo.torque(), 0.5 + p.friction_torque + 0.01);
    EXPECT_NEAR(servo.current(), p.idle_current + p.stall_current * servo.torque() / p.stall_torque,
                1.0e-9);
}

TEST(TestSimServoBackend, IsDrivenBackByALoadOverItsStallTorque)
{
    SIM_ServoBackend servo;
    const auto &p = servo.parameters();
    servo.set_load_torque(1.5 * p.stall_torque);
    run(servo, 2.0);
    // pushed onto its end stop, it pushes back with all it has, at its stall current
    EXPECT_DOUBLE_EQ(servo.angle(), p.max_angle);
    EXPECT_DOUBLE_EQ(servo.speed(), 0.0);
    EXPECT_NEAR(servo.current(), p.idle_current + p.stall_current, 1.0e-12);
}

TEST(TestSimServoBackend, RunsFromABattery)
{
    // a receiver pack of 5 NiMH cells, about 6.3 V half charged
    const auto top_speed = [](real_t charge)
    {
        SIM_ServoBackend servo;
        auto pack = std::make_shared<Battery>(BatteryParameters::nimh(5, 2.0), charge);
        servo.connect(pack);
        servo.set_target_angle(servo.parameters().max_angle);
        real_t fastest = 0.0;
        for (int k = 0; k < 100; ++k)
        {
            servo.step(0.001);
            pack->step(0.001);
            fastest = std::max(fastest, servo.speed());
        }
        return std::make_pair(fastest, pack);
    };
    const auto [full, full_pack] = top_speed(1.0);
    const auto [low, low_pack] = top_speed(0.05);
    EXPECT_GT(full, low);
    EXPECT_GT(full_pack->charge_drawn(), 0.0);
    // the speed is in proportion to the voltage: near 7 V full, over its nominal 6 V
    EXPECT_GT(full, ServoParameters().max_speed);

    // a pack that is cut off gives nothing: the shaft stays put
    SIM_ServoBackend servo;
    auto empty = std::make_shared<Battery>(BatteryParameters::nimh(5, 2.0), 0.0);
    servo.connect(empty);
    servo.set_target_angle(0.5);
    for (int k = 0; k < 200; ++k)
    {
        servo.step(0.001);
        empty->step(0.001);
    }
    EXPECT_TRUE(empty->is_cut_off());
    EXPECT_LT(std::abs(servo.angle()), 0.01);
    EXPECT_THROW(servo.connect(nullptr), std::invalid_argument);
}

TEST(TestSimServoBackend, RejectsBadParameters)
{
    ServoParameters p;
    p.max_angle = p.min_angle;
    EXPECT_THROW(SIM_ServoBackend{p}, std::invalid_argument);
    p = ServoParameters();
    p.stall_torque = 0.0;
    EXPECT_THROW(SIM_ServoBackend{p}, std::invalid_argument);
    SIM_ServoBackend servo;
    EXPECT_THROW(servo.step(-1.0), std::invalid_argument);
}

TEST(TestServo, CommandsThroughTheBackend)
{
    auto servo = Servo::create_simulated(ServoParameters(), "steering");
    EXPECT_EQ(servo->name(), "steering");
    EXPECT_EQ(servo->backend_type_str(), SIM_ServoBackend::BACKEND_TYPE);
    servo->set_angle(0.3);
    for (int k = 0; k < 500; ++k)
    {
        servo->step(0.001);
    }
    EXPECT_NEAR(servo->angle(), 0.3, 0.01);
    auto backend = std::dynamic_pointer_cast<SIM_ServoBackend>(servo->backend_ptr());
    ASSERT_TRUE(backend);
    // the command went through a pulse width, in whole microseconds
    EXPECT_DOUBLE_EQ(backend->target_angle(), backend->parameters().pulse_to_angle(
                                                  backend->parameters().angle_to_pulse(0.3)));

    auto pack = std::make_shared<Battery>(BatteryParameters::nimh(5, 2.0));
    auto powered = Servo::create_simulated(ServoParameters(), pack, "pan");
    EXPECT_EQ(std::dynamic_pointer_cast<SIM_ServoBackend>(powered->backend_ptr())->battery(), pack);
    EXPECT_THROW(Servo(nullptr), std::logic_error);
}
