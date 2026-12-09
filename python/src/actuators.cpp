// bitsim.actuators: a simulated DC gear motor with its speed controller, the battery and the
// driver it can run on, and a BLDC motor
#include "common.h"

#include "bitsim/actuators/backends/sim_dc_motor_backend.h"
#include "bitsim/actuators/battery.h"
#include "bitsim/actuators/bldc_motor.h"
#include "bitsim/actuators/dc_motor.h"
#include "bitsim/actuators/h_bridge.h"

#include <memory>
#include <stdexcept>

namespace bitsim::python
{

void bind_actuators(py::module_ m)
{
    using namespace bitsim::actuators;
    using backends::DCMotorParameters;

    py::class_<DCMotorParameters>(m, "DCMotorParameters",
                                  "A DC gear motor, its encoder and the speed controller of its "
                                  "board")
        .def(py::init<>())
        .def_readwrite("resistance", &DCMotorParameters::resistance)
        .def_readwrite("inductance", &DCMotorParameters::inductance)
        .def_readwrite("emf_constant", &DCMotorParameters::emf_constant)
        .def_readwrite("rotor_inertia", &DCMotorParameters::rotor_inertia)
        .def_readwrite("friction", &DCMotorParameters::friction)
        .def_readwrite("gear_ratio", &DCMotorParameters::gear_ratio)
        .def_readwrite("supply_voltage", &DCMotorParameters::supply_voltage)
        .def_readwrite("speed_kp", &DCMotorParameters::speed_kp)
        .def_readwrite("speed_ki", &DCMotorParameters::speed_ki)
        .def_readwrite("speed_filter", &DCMotorParameters::speed_filter)
        .def_readwrite("control_period", &DCMotorParameters::control_period)
        .def_readwrite("encoder_counts", &DCMotorParameters::encoder_counts)
        .def_property_readonly("no_load_speed", &DCMotorParameters::no_load_speed)
        .def_property_readonly("stall_torque", &DCMotorParameters::stall_torque);

    py::class_<ShaftState>(m, "ShaftState")
        .def(py::init(
                 [](real_t angle, real_t speed) {
                     return ShaftState{angle, speed};
                 }),
             py::arg("angle") = 0.0, py::arg("speed") = 0.0)
        .def_readwrite("angle", &ShaftState::angle)
        .def_readwrite("speed", &ShaftState::speed);

    py::class_<BatteryParameters>(
        m, "BatteryParameters", "A battery pack: by default a 3S lithium polymer pack of 2200 mAh")
        .def(py::init<>())
        .def_static("lipo", &BatteryParameters::lipo, py::arg("cells"), py::arg("capacity"),
                    "A lithium polymer pack of the cells and the capacity [A h]")
        .def_static("nimh", &BatteryParameters::nimh, py::arg("cells"), py::arg("capacity"),
                    "A nickel metal hydride pack of the cells and the capacity [A h]")
        .def_readwrite("cells", &BatteryParameters::cells)
        .def_readwrite("capacity", &BatteryParameters::capacity, "[A h]")
        .def_readwrite("resistance", &BatteryParameters::resistance, "R0 [Ohm]")
        .def_readwrite("polarisation_resistance", &BatteryParameters::polarisation_resistance,
                       "R1 [Ohm]")
        .def_readwrite("polarisation_capacitance", &BatteryParameters::polarisation_capacitance,
                       "C1 [F]")
        .def_readwrite("cell_voltage", &BatteryParameters::cell_voltage,
                       "(state of charge, open-circuit voltage of a cell) pairs")
        .def_readwrite("cutoff_cell_voltage", &BatteryParameters::cutoff_cell_voltage)
        .def("open_circuit_voltage", &BatteryParameters::open_circuit_voltage,
             py::arg("state_of_charge"))
        .def_property_readonly("cutoff_voltage", &BatteryParameters::cutoff_voltage);

    py::class_<Battery, std::shared_ptr<Battery>>(
        m, "Battery",
        "A battery pack whose voltage sags under a load and falls as it drains: loads draw() "
        "during a step, then step(dt)")
        .def(py::init<const BatteryParameters &, real_t>(),
             py::arg("parameters") = BatteryParameters(), py::arg("state_of_charge") = 1.0)
        .def("draw", &Battery::draw, py::arg("current"), "Add to this step's current [A]")
        .def("step", &Battery::step, py::arg("dt"))
        .def("reset", &Battery::reset, py::arg("state_of_charge"))
        .def_property_readonly("voltage", &Battery::voltage, "At the terminals [V]")
        .def_property_readonly("current", &Battery::current)
        .def_property_readonly("open_circuit_voltage",
                               py::overload_cast<>(&Battery::open_circuit_voltage, py::const_))
        .def_property_readonly("state_of_charge", &Battery::state_of_charge)
        .def_property_readonly("charge_drawn", &Battery::charge_drawn, "[A h]")
        .def_property_readonly("energy_drawn", &Battery::energy_drawn, "[W h]")
        .def_property_readonly("polarisation_voltage", &Battery::polarisation_voltage)
        .def_property_readonly("is_cut_off", &Battery::is_cut_off)
        .def_property_readonly("parameters", &Battery::parameters);

    py::class_<HBridgeParameters>(m, "HBridgeParameters", "An H-bridge motor driver")
        .def(py::init<>())
        .def_static("tb6612", &HBridgeParameters::tb6612)
        .def_static("l298n", &HBridgeParameters::l298n)
        .def_readwrite("on_resistance", &HBridgeParameters::on_resistance, "[Ohm]")
        .def_readwrite("voltage_drop", &HBridgeParameters::voltage_drop, "[V]")
        .def_readwrite("current_limit", &HBridgeParameters::current_limit, "[A]");

    py::class_<HBridge>(m, "HBridge")
        .def(py::init<const HBridgeParameters &>(), py::arg("parameters") = HBridgeParameters())
        .def("output_voltage", &HBridge::output_voltage, py::arg("duty"), py::arg("supply_voltage"),
             py::arg("current"))
        .def("supply_current", &HBridge::supply_current, py::arg("duty"), py::arg("current"))
        .def("is_limiting", &HBridge::is_limiting, py::arg("current"));

    // what only the model of a motor knows
    const auto model = [](const DCMotor &motor)
    {
        auto backend = std::dynamic_pointer_cast<backends::SIM_DCMotorBackend>(motor.backend_ptr());
        if (!backend)
        {
            throw std::logic_error("the motor is not simulated");
        }
        return backend;
    };

    py::class_<DCMotor, std::shared_ptr<DCMotor>>(m, "DCMotor",
                                                  "A simulated DC gear motor: set a speed, step "
                                                  "the time, read the angle, speed and encoder")
        .def(py::init(
                 [](const DCMotorParameters &parameters, const std::string &name,
                    std::shared_ptr<Battery> battery, const HBridgeParameters &driver)
                 {
                     return battery ? DCMotor::create_simulated(parameters, battery, driver, name)
                                    : DCMotor::create_simulated(parameters, name);
                 }),
             py::arg("parameters") = DCMotorParameters(), py::arg("name") = "motor",
             py::arg("battery") = nullptr, py::arg("driver") = HBridgeParameters(),
             "With a battery, the motor draws from it through the driver; without one, it has "
             "an ideal supply")
        .def_property_readonly(
            "current", [model](const DCMotor &m) { return model(m)->current(); }, "[A]")
        .def_property_readonly(
            "voltage", [model](const DCMotor &m) { return model(m)->voltage(); },
            "Across the motor [V]")
        .def_property_readonly("duty", [model](const DCMotor &m) { return model(m)->duty(); })
        .def_property_readonly(
            "supply_current", [model](const DCMotor &m) { return model(m)->supply_current(); },
            "Drawn from the battery over the last step [A]")
        .def_property_readonly("battery", [model](const DCMotor &m) { return model(m)->battery(); })
        .def_property(
            "load_torque", [model](const DCMotor &m) { return model(m)->load_torque(); },
            [model](const DCMotor &m, real_t torque) { model(m)->set_load_torque(torque); },
            "The load on the shaft when the motor moves its own rotor [N m]")
        .def("set_speed", &DCMotor::set_speed, py::arg("speed"), "Target output speed [rad/s]")
        .def_property_readonly("target_speed", &DCMotor::target_speed)
        .def_property("max_speed", &DCMotor::max_speed, &DCMotor::set_max_speed)
        .def("step", py::overload_cast<real_t>(&DCMotor::step), py::arg("dt"),
             "Advance dt seconds, the shaft driven by the motor alone")
        .def("step", py::overload_cast<real_t, const ShaftState &>(&DCMotor::step), py::arg("dt"),
             py::arg("shaft"))
        .def_property_readonly("angle", &DCMotor::angle)
        .def_property_readonly("speed", &DCMotor::speed)
        .def_property_readonly("encoder_angle", &DCMotor::encoder_angle)
        .def_property_readonly("torque", &DCMotor::torque)
        .def_property_readonly("name", &DCMotor::name);

    py::class_<BLDCMotorParameters>(m, "BLDCMotorParameters")
        .def(py::init<>())
        .def_readwrite("R", &BLDCMotorParameters::R)
        .def_readwrite("L", &BLDCMotorParameters::L)
        .def_readwrite("Ke", &BLDCMotorParameters::Ke)
        .def_readwrite("J", &BLDCMotorParameters::J)
        .def_readwrite("b", &BLDCMotorParameters::b)
        .def_readwrite("pole_pairs", &BLDCMotorParameters::pole_pairs)
        .def_readwrite("V_supply", &BLDCMotorParameters::V_supply)
        .def_property_readonly("Kt", &BLDCMotorParameters::Kt);

    py::class_<DCEquivalentState>(m, "DCEquivalentState")
        .def(py::init(
                 [](real_t i, real_t w) {
                     return DCEquivalentState{i, w};
                 }),
             py::arg("i") = 0.0, py::arg("w") = 0.0)
        .def_readwrite("i", &DCEquivalentState::i)
        .def_readwrite("w", &DCEquivalentState::w);
    m.def("dc_equivalent_step", &dc_equivalent_step, py::arg("motor"), py::arg("state"),
          py::arg("V"), py::arg("T_load"), py::arg("dt"),
          "One step of the DC-motor equivalent of a BLDC motor");

    py::class_<PhasePair>(m, "PhasePair")
        .def_readonly("high", &PhasePair::high)
        .def_readonly("low", &PhasePair::low);

    py::class_<BLDCMotor>(m, "BLDCMotor", "Trapezoidal BLDC motor with six-step commutation")
        .def(py::init<const BLDCMotorParameters &, real_t>(), py::arg("parameters"),
             py::arg("hall_offset") = 0.0)
        .def_static("hall_code", &BLDCMotor::hall_code, py::arg("theta_e"))
        .def_static("commutation", &BLDCMotor::commutation, py::arg("hall_code"))
        .def("phase_emf", &BLDCMotor::phase_emf, py::arg("phase"), py::arg("theta_e"))
        .def("sensed_angle", &BLDCMotor::sensed_angle, py::arg("theta"))
        .def("step", &BLDCMotor::step, py::arg("V"), py::arg("theta"), py::arg("w"), py::arg("dt"),
             "Returns the torque [N m]")
        .def_property_readonly("current", &BLDCMotor::current)
        .def_property_readonly("pair", &BLDCMotor::pair)
        .def_property_readonly("k_line", &BLDCMotor::k_line)
        .def_property_readonly("parameters", &BLDCMotor::parameters);

    py::class_<BLDCRotor>(m, "BLDCRotor")
        .def(py::init<>())
        .def_readwrite("theta", &BLDCRotor::theta)
        .def_readwrite("w", &BLDCRotor::w)
        .def("step", &BLDCRotor::step, py::arg("motor"), py::arg("T_motor"), py::arg("T_load"),
             py::arg("dt"));
}

} // namespace bitsim::python
