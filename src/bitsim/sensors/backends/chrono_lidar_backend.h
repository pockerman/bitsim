#ifndef BITSIM_SENSORS_BACKENDS_CHRONO_LIDAR_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_CHRONO_LIDAR_BACKEND_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/sensors/backends/lidar_backend_base.h"

#include <chrono/physics/ChBody.h>
#include <chrono/physics/ChSystem.h>

#include <memory>
#include <random>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class CHRONO_LidarBackend
 * @ingroup bitsim_sensors_backends
 * @brief A simulated 2D lidar: it casts one ray per beam into the Chrono world.
 *
 * The lidar sits at position() on the body it is attached to and scans in the body's x-y plane,
 * see LidarBackendBase for the beams and what the readings mean. Only bodies with collision
 * enabled reflect the rays; the body the lidar is attached to never does, so the rays may start
 * inside it. Other bodies of the robot, such as its wheels, do: mount the lidar above them.
 *
 * Chrono takes bodies into its collision system at the system's first step: before it every beam
 * reads 0, no return. A body added after it is not seen until it joins the collision system,
 * with system.GetCollisionSystem()->BindItem(body). Build the world, then step.
 *
 * A real lidar is not exact. Set Errors to add normal noise to each range and to lose a fraction
 * of the returns; the noise comes from a generator with a fixed seed, so a simulation repeats.
 */
class CHRONO_LidarBackend final : public LidarBackendBase
{
  public:
    /// @brief The type of the backend
    static const std::string BACKEND_TYPE;

    ///
    /// @brief How a reading differs from the true range
    ///
    struct Errors
    {
        /// @brief The standard deviation of the normal noise added to each range [m]
        real_t range_noise{0.0};

        /// @brief The probability that a beam's return is lost, in [0, 1]: it then reads 0
        real_t dropout{0.0};

        /// @brief The seed of the noise generator
        uint_t seed{42};

        ///
        /// @brief Read the keys range_noise, dropout and seed, all optional
        /// @throws std::logic_error If range_noise is negative or dropout is outside [0, 1]
        ///
        void read(const nlohmann::json &j);
    };

    ///
    /// @brief Constructor. Attach a body with set_chrono_body() before reading; the system is the
    /// one the body is in
    ///
    CHRONO_LidarBackend();

    ///
    /// @brief Constructor
    /// @param sys The system the rays are cast in
    /// @param body The body the lidar is attached to
    ///
    CHRONO_LidarBackend(chrono::ChSystem &sys, std::shared_ptr<chrono::ChBody> body);

    ///
    /// @brief Scan
    /// @return n_beams() ranges, see LidarBackendBase
    /// @throws std::logic_error If no body is attached, or the body is in no system
    ///
    std::vector<real_t> read_values() override;

    ///
    /// @brief Read the settings, see LidarBackendBase::load() and Errors::read()
    ///
    void load(const nlohmann::json &j) override;

    /// @brief Set the errors of the readings, and restart the noise generator from their seed
    void set_errors(const Errors &errors);

    /// @return The errors of the readings
    const Errors &errors() const noexcept { return errors_; }

    ///
    /// @brief Draw the lidar in Irrlicht as a cylinder at position(): the properties
    /// "chrono::ChColor", and "x_length" (the diameter) and "z_length" (the height)
    ///
    void
    add_visual_shape(const std::unordered_map<std::string, std::any> &shape_properties) override;

  private:
    chrono::ChSystem *sys_ptr_{nullptr};
    Errors errors_;
    std::mt19937 generator_{42};
};

} // namespace sensors::backends
} // namespace bitsim

#endif
#endif // BITSIM_SENSORS_BACKENDS_CHRONO_LIDAR_BACKEND_H
