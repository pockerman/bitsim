// bitsim.actuators: a simulated DC gear motor with its speed controller, and a BLDC motor
#include "common.h"

#include "bitsim/actuators/backends/sim_dc_motor_backend.h"
#include "bitsim/actuators/bldc_motor.h"
#include "bitsim/actuators/dc_motor.h"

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

    py::class_<DCMotor, std::shared_ptr<DCMotor>>(m, "DCMotor",
                                                  "A simulated DC gear motor: set a speed, step "
                                                  "the time, read the angle, speed and encoder")
        .def(py::init([](const DCMotorParameters &parameters, const std::string &name)
                      { return DCMotor::create_simulated(parameters, name); }),
             py::arg("parameters") = DCMotorParameters(), py::arg("name") = "motor")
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
