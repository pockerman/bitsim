#ifndef BITSIM_RUNTIME_DIFF_DRIVE_IO_H
#define BITSIM_RUNTIME_DIFF_DRIVE_IO_H

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/diff_drive_odometry.h"
#include "bitsim/sensors/sensor_manager.h"

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief What a robot application sees of a robot and can do with it: its sensors, and whatever
/// sync() needs to exchange with the robot
///
/// @details A Runner calls sync() at every tick, before it reads the sensors: a simulated robot
/// brings its odometry up to date; a robot on a board also sends its commands to the board and
/// receives what the board measured.
///
class RobotIO
{
  public:
    virtual ~RobotIO() = default;

    ///
    /// @brief The sensors of the robot, each read at its own rate
    ///
    virtual sensors::SensorManager &sensors() = 0;

    ///
    /// @brief Exchange with the robot what has changed up to the time t [s]
    ///
    virtual void sync(real_t /*t*/) {}

    ///
    /// @brief Whether the robot is ready to run: on a board, whether the board and the sensors
    /// are reporting
    ///
    virtual bool is_ready() const { return true; }

    ///
    /// @brief Stop moving
    ///
    virtual void stop() = 0;
};

///
/// @ingroup bitsim_runtime
/// @brief A differential drive robot, as a robot application sees it
///
/// @details The application commands the robot's velocity and knows where the robot is only from
/// its odometry, the wheels' encoders, as a real robot does: never from where a simulation knows
/// it is. The odometry starts at the origin, heading along x, where the robot is when it starts.
///
class DiffDriveIO : public RobotIO
{
  public:
    using Pose = estimation::DiffDriveOdometry::Pose;

    ///
    /// @brief Drive at v [m/s] and turn at omega [rad/s], counterclockwise positive
    ///
    virtual void set_velocity(real_t v, real_t omega) = 0;

    ///
    /// @brief Where the robot is, from its wheel encoders, as of the last sync()
    ///
    virtual Pose odometry() const = 0;

    void stop() override { set_velocity(0.0, 0.0); }
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_DIFF_DRIVE_IO_H
