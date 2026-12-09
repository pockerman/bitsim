#ifndef BITSIM_SENSORS_MAGNETOMETER_SENSOR_H
#define BITSIM_SENSORS_MAGNETOMETER_SENSOR_H

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/magnetometer_backend_base.h"
#include "bitsim/sensors/sensor_base.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @class MagnetometerSensor
 * @ingroup bitsim_sensors
 * @brief A three axis magnetometer, along the axes of the body it is on.
 *
 * read_values() gives three values, the magnetic field [uT]; field() gives them as an array.
 * backends::SIM_MagnetometerBackend simulates the magnetometer, with the distortions of the body
 * it is on. estimation::MagnetometerCalibration corrects them, and estimation::magnetic_heading()
 * turns a reading into a heading.
 */
class MagnetometerSensor final : public SensorBase
{
  public:
    static const std::string SENSOR_TYPE;

    ///
    /// @brief A sensor with a new backend of the given type, see
    /// backends::MagnetometerBackendBase::create
    ///
    static std::shared_ptr<MagnetometerSensor> create(const std::string &backend_type,
                                                      const std::string &name);

    ///
    /// @brief Throws std::logic_error for no backend
    ///
    explicit MagnetometerSensor(std::shared_ptr<backends::MagnetometerBackendBase> backend,
                                const std::string &name = consts::INVALID_STR);

    /// Enable the sensor, reading zeros until the first read
    void init() override;

    /// Read the backend, if the sensor is enabled
    const std::vector<real_t> &read_values() override;

    std::string backend_type_str() const override { return backend_->backend_type_str(); }
    std::string sensor_units() const override { return backend_->sensor_units(); }
    std::shared_ptr<backends::SensorBackendBase> backend_ptr() const override { return backend_; }
    std::shared_ptr<backends::MagnetometerBackendBase> magnetometer_backend() const noexcept
    {
        return backend_;
    }

    /// The field at the last read [uT]
    std::array<real_t, 3> field() const;

  private:
    std::shared_ptr<backends::MagnetometerBackendBase> backend_;
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_MAGNETOMETER_SENSOR_H
