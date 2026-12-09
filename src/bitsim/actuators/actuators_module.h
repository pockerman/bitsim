#ifndef BITSIM_ACTUATORS_ACTUATORS_MODULE_H
#define BITSIM_ACTUATORS_ACTUATORS_MODULE_H

/**
 * @defgroup bitsim_actuators bitsim::actuators
 * @brief What moves a robot, and what powers it.
 *
 * - DCMotor: a DC gear motor with an encoder, run in speed control, with a backend that is a
 *   model of the motor, backends::SIM_DCMotorBackend, or a real motor on a board,
 *   backends::MQTT_DCMotorBackend;
 * - BLDCMotor: a brushless DC motor with six-step commutation;
 * - Servo: a hobby servo, commanded with a pulse width to an angle, with a backend that is a model
 *   of the servo, backends::SIM_ServoBackend: its speed limit, its stall torque against a load,
 *   its deadband and the current it draws;
 * - Battery: a battery pack, as a Thevenin equivalent circuit, whose voltage sags under a load and
 *   falls as it drains, with presets for lithium polymer and nickel metal hydride packs;
 * - HBridge: the motor driver between a battery and a motor, with presets for the TB6612FNG and
 *   the L298N. A simulated DC motor connected to a battery through one draws its current from the
 *   battery, and slows as it drains.
 */

#endif // BITSIM_ACTUATORS_ACTUATORS_MODULE_H
