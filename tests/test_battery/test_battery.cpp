#include "bitsim/actuators/backends/sim_dc_motor_backend.h"
#include "bitsim/actuators/battery.h"
#include "bitsim/actuators/dc_motor.h"
#include "bitsim/actuators/h_bridge.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/sim_battery_monitor_backend.h"
#include "bitsim/sensors/battery_monitor_sensor.h"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <stdexcept>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using namespace bitsim::actuators;
using bitsim::actuators::backends::DCMotorParameters;
using bitsim::actuators::backends::SIM_DCMotorBackend;

// A battery with no resistance and a flat curve: exactly 12 V, whatever the load
BatteryParameters ideal_12v()
{
    BatteryParameters p;
    p.resistance = 0.0;
    p.polarisation_resistance = 0.0;
    p.cell_voltage = {{0.0, 4.0}, {1.0, 4.0}};
    p.cutoff_cell_voltage = 0.0;
    return p;
}

HBridgeParameters ideal_driver()
{
    HBridgeParameters p;
    p.on_resistance = 0.0;
    return p;
}

// Run the motor and its battery together for the duration, the battery after the motor
void run(SIM_DCMotorBackend &motor, Battery &battery, real_t duration, real_t dt = 0.001)
{
    for (int k = 0; k < static_cast<int>(std::lround(duration / dt)); ++k)
    {
        motor.step(dt);
        battery.step(dt);
    }
}
} // namespace

TEST(TestBattery, OpenCircuitVoltage)
{
    const BatteryParameters p; // 3S lithium polymer
    EXPECT_DOUBLE_EQ(p.open_circuit_voltage(1.0), 12.6);
    EXPECT_DOUBLE_EQ(p.open_circuit_voltage(0.0), 3 * 3.27);
    EXPECT_DOUBLE_EQ(p.open_circuit_voltage(0.5), 3 * 3.81);
    EXPECT_NEAR(p.open_circuit_voltage(0.25), 3 * 3.71, 1.0e-12); // between 3.69 and 3.73
    EXPECT_DOUBLE_EQ(p.open_circuit_voltage(1.5), 12.6);          // clamped
    EXPECT_DOUBLE_EQ(p.cutoff_voltage(), 9.0);

    const auto nimh = BatteryParameters::nimh(8, 2.0);
    EXPECT_DOUBLE_EQ(nimh.open_circuit_voltage(1.0), 8 * 1.4);
    const auto lipo = BatteryParameters::lipo(4, 5.0);
    EXPECT_DOUBLE_EQ(lipo.open_circuit_voltage(1.0), 4 * 4.2);
    EXPECT_LT(lipo.resistance, BatteryParameters().resistance); // a larger pack, less resistance

    // at rest the terminals show the open-circuit voltage
    const Battery battery(p, 0.5);
    EXPECT_DOUBLE_EQ(battery.voltage(), 3 * 3.81);
    EXPECT_FALSE(battery.is_cut_off());
}

TEST(TestBattery, CountsTheCharge)
{
    Battery battery; // 2.2 A h
    for (int k = 0; k < 1800; ++k)
    {
        battery.draw(2.2); // 1 C, for half an hour
        battery.step(1.0);
    }
    EXPECT_NEAR(battery.state_of_charge(), 0.5, 1.0e-12);
    EXPECT_NEAR(battery.charge_drawn(), 1.1, 1.0e-12);
    EXPECT_NEAR(battery.current(), 2.2, 1.0e-15);
    // the energy is the charge at the mean voltage, between the full and the half pack's
    EXPECT_GT(battery.energy_drawn(), 1.1 * 11.0);
    EXPECT_LT(battery.energy_drawn(), 1.1 * 12.6);

    // charging puts it back, up to full
    for (int k = 0; k < 4000; ++k)
    {
        battery.draw(-2.2);
        battery.step(1.0);
    }
    EXPECT_DOUBLE_EQ(battery.state_of_charge(), 1.0);
}

TEST(TestBattery, SagsUnderALoadAndRecovers)
{
    const BatteryParameters p; // R0 45 mOhm, R1 30 mOhm, R1 C1 = 45 s
    Battery battery(p, 0.8);
    const real_t rest = battery.voltage();

    battery.draw(10.0);
    battery.step(1.0e-3);
    // at once by R0 I, and a little of R1 I
    EXPECT_NEAR(battery.voltage(), rest - 0.45, 0.01);

    // then by R1 I more, over a few R1 C1
    for (int k = 0; k < 300; ++k)
    {
        battery.draw(10.0);
        battery.step(1.0);
    }
    EXPECT_NEAR(battery.polarisation_voltage(), 0.3, 0.01);
    const real_t loaded = battery.voltage();
    EXPECT_NEAR(loaded, battery.open_circuit_voltage() - 0.45 - 0.3, 0.01);

    // without the load it jumps back by R0 I, and recovers the rest with the time constant
    battery.step(45.0);
    EXPECT_NEAR(battery.polarisation_voltage(), 0.3 * std::exp(-1.0), 0.005);
    EXPECT_NEAR(battery.voltage(), battery.open_circuit_voltage() - 0.3 * std::exp(-1.0), 0.005);
}

TEST(TestBattery, CutsOffWhenEmpty)
{
    Battery battery(BatteryParameters(), 0.1);
    int steps = 0;
    while (!battery.is_cut_off() && steps < 100000)
    {
        battery.draw(20.0); // about 9 C, which sags it below the cut-off before it is empty
        battery.step(1.0);
        ++steps;
    }
    ASSERT_TRUE(battery.is_cut_off());
    EXPECT_GT(battery.state_of_charge(), 0.0); // under the load the voltage fell first
    EXPECT_DOUBLE_EQ(battery.voltage(), 0.0);
    // an open pack gives nothing
    battery.draw(20.0);
    battery.step(1.0);
    EXPECT_DOUBLE_EQ(battery.current(), 0.0);

    battery.reset(1.0);
    EXPECT_FALSE(battery.is_cut_off());
    EXPECT_DOUBLE_EQ(battery.voltage(), 12.6);
}

TEST(TestBattery, RejectsBadParametersAndReadsJson)
{
    BatteryParameters p;
    p.capacity = 0.0;
    EXPECT_THROW(Battery{p}, std::invalid_argument);
    p = BatteryParameters();
    p.cell_voltage = {{0.0, 3.0}};
    EXPECT_THROW(Battery{p}, std::invalid_argument);
    p.cell_voltage = {{0.5, 3.0}, {0.2, 3.5}};
    EXPECT_THROW(Battery{p}, std::invalid_argument);
    EXPECT_THROW(Battery(BatteryParameters(), 1.5), std::invalid_argument);

    BatteryParameters read;
    read.read(nlohmann::json{{"cells", 4}, {"capacity", 5.0}});
    EXPECT_EQ(read.cells, 4u);
    EXPECT_DOUBLE_EQ(read.capacity, 5.0);
    EXPECT_DOUBLE_EQ(read.resistance, BatteryParameters().resistance);
}

TEST(TestHBridge, VoltageAndCurrent)
{
    const HBridge tb6612(HBridgeParameters::tb6612());
    EXPECT_DOUBLE_EQ(tb6612.output_voltage(0.5, 12.0, 1.0), 6.0 - 0.5);
    EXPECT_DOUBLE_EQ(tb6612.output_voltage(-1.0, 12.0, -2.0), -12.0 + 1.0);
    EXPECT_DOUBLE_EQ(tb6612.output_voltage(2.0, 12.0, 0.0), 12.0); // the duty clamped
    EXPECT_DOUBLE_EQ(tb6612.supply_current(0.5, 1.0), 0.5);
    EXPECT_DOUBLE_EQ(tb6612.supply_current(0.5, -1.0), -0.5); // regenerating

    const HBridge l298n(HBridgeParameters::l298n());
    EXPECT_DOUBLE_EQ(l298n.output_voltage(0.5, 12.0, 1.0), 6.0 - 2.0 - 0.3);
    EXPECT_DOUBLE_EQ(l298n.output_voltage(-0.5, 12.0, -1.0), -6.0 + 2.0 + 0.3);
    // the drop cannot reverse the drive
    EXPECT_DOUBLE_EQ(l298n.output_voltage(0.1, 12.0, 0.0), 0.0);

    // over the current limit it does not drive
    EXPECT_TRUE(l298n.is_limiting(2.5));
    EXPECT_DOUBLE_EQ(l298n.output_voltage(1.0, 12.0, 2.5), 0.0);
    EXPECT_DOUBLE_EQ(l298n.supply_current(1.0, 2.5), 0.0);

    HBridgeParameters bad;
    bad.current_limit = 0.0;
    EXPECT_THROW(HBridge{bad}, std::invalid_argument);
}

TEST(TestMotorOnABattery, AnIdealBatteryIsTheIdealSupply)
{
    SIM_DCMotorBackend alone;
    SIM_DCMotorBackend connected;
    auto battery = std::make_shared<Battery>(ideal_12v());
    connected.connect(battery, ideal_driver());
    alone.set_target_speed(20.0);
    connected.set_target_speed(20.0);
    for (int k = 0; k < 1000; ++k)
    {
        alone.step(0.001);
        connected.step(0.001);
        battery->step(0.001);
    }
    EXPECT_DOUBLE_EQ(connected.speed(), alone.speed());
    EXPECT_DOUBLE_EQ(connected.current(), alone.current());
    EXPECT_DOUBLE_EQ(connected.voltage(), alone.voltage());
    EXPECT_DOUBLE_EQ(alone.supply_current(), 0.0); // the ideal supply draws on no battery
    EXPECT_GT(connected.supply_current(), 0.0);
    EXPECT_THROW(connected.connect(nullptr), std::invalid_argument);
}

TEST(TestMotorOnABattery, DrawsItsCurrentFromTheBattery)
{
    SIM_DCMotorBackend motor;
    auto battery = std::make_shared<Battery>();
    motor.connect(battery, HBridgeParameters::tb6612());
    motor.set_target_speed(20.0);
    motor.set_load_torque(0.2);
    real_t charge = 0.0;
    for (int k = 0; k < 2000; ++k)
    {
        motor.step(0.001);
        charge += motor.supply_current() * 0.001 / 3600.0;
        battery->step(0.001);
    }
    EXPECT_NEAR(motor.speed(), 20.0, 0.5);
    EXPECT_NEAR(battery->charge_drawn(), charge, 1.0e-15);
    EXPECT_LT(battery->voltage(), battery->open_circuit_voltage()); // it sags
    // the supply current is the duty cycle times the motor current
    EXPECT_NEAR(motor.supply_current(), motor.duty() * motor.current(), 0.02);
}

TEST(TestMotorOnABattery, SlowsAsTheBatteryDrains)
{
    // asked for nearly the no-load speed of the 12 V motor, 31.5 rad/s, with a load
    const auto top_speed = [](real_t state_of_charge, const HBridgeParameters &driver)
    {
        SIM_DCMotorBackend motor;
        auto battery = std::make_shared<Battery>(BatteryParameters(), state_of_charge);
        motor.connect(battery, driver);
        motor.set_target_speed(31.0);
        motor.set_load_torque(0.1);
        run(motor, *battery, 3.0);
        return motor.speed();
    };
    const real_t full = top_speed(1.0, HBridgeParameters::tb6612());
    const real_t half = top_speed(0.5, HBridgeParameters::tb6612());
    const real_t low = top_speed(0.05, HBridgeParameters::tb6612());
    EXPECT_GT(full, half);
    EXPECT_GT(half, low);
    EXPECT_LT(low, 31.0 * 0.9);
    // the L298N drops 2 V more, so the motor is slower on the same battery
    EXPECT_LT(top_speed(1.0, HBridgeParameters::l298n()), full - 2.0);
}

TEST(TestMotorOnABattery, StopsWhenTheBatteryIsCutOff)
{
    // an empty battery, cut off: the motor gets nothing and stops
    SIM_DCMotorBackend starved;
    auto empty = std::make_shared<Battery>(BatteryParameters(), 0.0);
    starved.connect(empty, HBridgeParameters::tb6612());
    starved.set_target_speed(25.0);
    run(starved, *empty, 1.0);
    EXPECT_TRUE(empty->is_cut_off());
    EXPECT_NEAR(starved.speed(), 0.0, 1.0e-6);
}

TEST(TestDCMotor, CreatedOnABattery)
{
    auto battery = std::make_shared<Battery>();
    auto motor = DCMotor::create_simulated(DCMotorParameters(), battery,
                                           HBridgeParameters::tb6612(), "left");
    auto backend = std::dynamic_pointer_cast<SIM_DCMotorBackend>(motor->backend_ptr());
    ASSERT_TRUE(backend);
    EXPECT_EQ(backend->battery(), battery);
    EXPECT_EQ(motor->name(), "left");
}

TEST(TestBattery, AMonitorReadsTheVoltageAndTheCurrent)
{
    using bitsim::sensors::BatteryMonitorSensor;
    using bitsim::sensors::backends::SIM_BatteryMonitorBackend;

    auto battery = std::make_shared<Battery>(BatteryParameters(), 0.8);
    auto backend = std::make_shared<SIM_BatteryMonitorBackend>();
    BatteryMonitorSensor monitor(backend, "battery");
    monitor.init();
    EXPECT_FALSE(monitor.state_of_charge());
    EXPECT_THROW(monitor.read_values(), std::logic_error); // no battery

    backend->set_battery(battery);
    battery->draw(2.0);
    battery->step(0.1);
    monitor.read_values();
    EXPECT_DOUBLE_EQ(monitor.voltage(), battery->voltage());
    EXPECT_DOUBLE_EQ(monitor.current(), 2.0);
    EXPECT_FALSE(monitor.state_of_charge()); // an INA219 does not know it
    EXPECT_FALSE(monitor.is_cut_off());
    EXPECT_EQ(monitor.sensor_units(), "V,A,1,1");

    // a monitor that knows the state of charge, and noise that repeats with its seed
    backend->load(nlohmann::json::parse(
        R"({"report_soc": true, "voltage_noise": 0.05, "current_noise": 0.01, "seed": 3, "update_rate": 10})"));
    EXPECT_DOUBLE_EQ(backend->sampling_period(), 0.1);
    monitor.read_values();
    ASSERT_TRUE(monitor.state_of_charge());
    EXPECT_DOUBLE_EQ(*monitor.state_of_charge(), battery->state_of_charge());
    EXPECT_NEAR(monitor.voltage(), battery->voltage(), 0.25);
    EXPECT_NE(monitor.voltage(), battery->voltage());
    const real_t first = monitor.voltage();
    backend->set_errors(backend->errors()); // the noise starts again from its seed
    monitor.read_values();
    EXPECT_DOUBLE_EQ(monitor.voltage(), first);

    auto negative = backend->errors();
    negative.current_noise = -1.0;
    EXPECT_THROW(backend->set_errors(negative), std::invalid_argument);
    EXPECT_EQ(bitsim::sensors::backends::BatteryMonitorBackendBase::create("SIMULATION")
                  ->backend_type_str(),
              "SIMULATION");
}
