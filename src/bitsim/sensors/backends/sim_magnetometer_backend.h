#ifndef BITSIM_SENSORS_BACKENDS_SIM_MAGNETOMETER_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_SIM_MAGNETOMETER_BACKEND_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/sensors/backends/magnetometer_backend_base.h"

#include <array>
#include <functional>
#include <random>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class SIM_MagnetometerBackend
 * @ingroup bitsim_sensors_backends
 * @brief A simulated three axis magnetometer: the Earth's field, as the body it is on sees it,
 * distorted by the body and read with noise.
 *
 * The body's orientation comes from whatever simulates it, a physics engine or a motion model:
 * set_orientation() sets it, or set_orientation_source() gives a function that read_values()
 * asks for it. A reading is
 * \f[
 * b = S\,R^T b_{earth} + h + d + n ,
 * \f]
 * rounded to the resolution, with R the rotation from the body to the world, \f$b_{earth}\f$ the
 * Earth's field in the world, S the soft iron distortion, h the hard iron offset, d a
 * disturbance, such as the field of the robot's motors, and n noise.
 *
 * - *Hard iron* is magnetised material on the body, a motor's magnets or a steel screw: it adds a
 *   field that turns with the body, so it offsets every reading by the same h.
 * - *Soft iron* is material that the Earth's field magnetises, which bends that field: it turns
 *   the sphere the readings should lie on into an ellipsoid.
 *
 * estimation::MagnetometerCalibration finds both from readings in many orientations.
 *
 * By default the world's x axis is magnetic north, z is up, and the field is 20 uT north and
 * 45 uT down, about that of central Europe, so a level body at heading \f$\psi\f$ from x reads
 * \f$(20\cos\psi, -20\sin\psi, -45)\f$.
 */
class SIM_MagnetometerBackend final : public MagnetometerBackendBase
{
  public:
    static const std::string BACKEND_TYPE;

    using Vector = std::array<real_t, 3>;
    using Rotation = RealMat3d;

    ///
    /// @brief How the magnetometer and the body it is on distort its readings
    ///
    struct Errors
    {
        RealMat3d soft_iron{RealMat3d::Identity()}; ///< S
        Vector hard_iron{0.0, 0.0, 0.0};            ///< h [uT]
        real_t noise{0.0};                          ///< standard deviation, on each axis [uT]
        real_t resolution{0.0}; ///< readings are whole steps of this [uT]; 0 for none
        uint_t seed{42};

        ///
        /// @brief Read the keys soft_iron, a 3 x 3 array of rows, hard_iron, noise, resolution
        /// and seed, all optional
        ///
        void read(const nlohmann::json &j);
    };

    ///
    /// @param earth_field The Earth's field in the world [uT]
    ///
    explicit SIM_MagnetometerBackend(const Vector &earth_field = {20.0, 0.0, -45.0});

    const Vector &earth_field() const noexcept { return earth_field_; }
    void set_earth_field(const Vector &field) noexcept { earth_field_ = field; }

    ///
    /// @brief The rotation from the body to the world
    ///
    void set_orientation(const Rotation &rotation) { orientation_ = rotation; }
    const Rotation &orientation() const noexcept { return orientation_; }

    ///
    /// @brief Ask the function for the orientation each read, in place of set_orientation()
    ///
    void set_orientation_source(std::function<Rotation()> source) { source_ = std::move(source); }

    ///
    /// @brief A field added to every reading, along the body's axes [uT], such as that of the
    /// robot's motors, which depends on their current
    ///
    void set_disturbance(const Vector &disturbance) noexcept { disturbance_ = disturbance; }
    const Vector &disturbance() const noexcept { return disturbance_; }

    const Errors &errors() const noexcept { return errors_; }

    ///
    /// @brief Set the errors, and start the noise again from their seed. Throws
    /// std::invalid_argument for a negative noise or resolution
    ///
    void set_errors(const Errors &errors);

    ///
    /// @brief The Earth's field along the body's axes, without any error [uT]
    ///
    Vector true_field() const;

    ///
    /// @brief Read the field along the body's axes, with the errors [uT]
    ///
    std::vector<real_t> read_values() override;

    std::optional<uint_t> reading_count() const override { return std::nullopt; }

    ///
    /// @brief Read the settings, see MagnetometerBackendBase::load(), `earth_field`, and the
    /// errors, see Errors::read()
    ///
    void load(const nlohmann::json &j) override;

  private:
    Rotation current_orientation_() const;

    Vector earth_field_;
    Rotation orientation_{Rotation::Identity()};
    std::function<Rotation()> source_;
    Vector disturbance_{0.0, 0.0, 0.0};
    Errors errors_;
    std::mt19937 generator_{42};
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_SIM_MAGNETOMETER_BACKEND_H
