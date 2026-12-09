#ifndef BITSIM_SENSORS_GPS_SENSOR_H
#define BITSIM_SENSORS_GPS_SENSOR_H

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/backends/gps_backend_base.h"
#include "bitsim/sensors/sensor_base.h"

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @class GPSSensor
 * @ingroup bitsim_sensors
 * @brief A GPS receiver.
 *
 * read_values() gives seven values: whether it has a fix, the latitude and the longitude
 * [degrees], the altitude [m], and the velocity east, north and up [m/s]. fix() gives them as a
 * GPSFix. backends::SIM_GPSBackend simulates the receiver.
 */
class GPSSensor final : public SensorBase
{
  public:
    static const std::string SENSOR_TYPE;

    ///
    /// @brief A sensor with a new backend of the given type, see backends::GPSBackendBase::create
    ///
    static std::shared_ptr<GPSSensor> create(const std::string &backend_type,
                                             const std::string &name);

    ///
    /// @brief Throws std::logic_error for no backend
    ///
    explicit GPSSensor(std::shared_ptr<backends::GPSBackendBase> backend,
                       const std::string &name = consts::INVALID_STR);

    /// Enable the sensor, with no fix until the first read
    void init() override;

    /// Read the backend, if the sensor is enabled
    const std::vector<real_t> &read_values() override;

    std::string backend_type_str() const override { return backend_->backend_type_str(); }
    std::string sensor_units() const override { return backend_->sensor_units(); }
    std::shared_ptr<backends::SensorBackendBase> backend_ptr() const override { return backend_; }
    std::shared_ptr<backends::GPSBackendBase> gps_backend() const noexcept { return backend_; }

    /// The fix at the last read, with the time the backend gave it
    GPSFix fix() const;

  private:
    std::shared_ptr<backends::GPSBackendBase> backend_;
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_GPS_SENSOR_H
