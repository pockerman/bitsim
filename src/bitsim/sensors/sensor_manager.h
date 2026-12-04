#ifndef BITSIM_SENSORS_SENSOR_MANAGER_H
#define BITSIM_SENSORS_SENSOR_MANAGER_H

#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/sensor_base.h"

#include <boost/noncopyable.hpp>

#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors
{

/**
 * @class SensorManager
 * @ingroup bitsim_sensors
 * @brief The sensors of a robot, and the schedule on which they are read.
 *
 * Each sensor has its own sampling period, SensorBase::sampling_period. Call update() with the
 * simulation time at every step: it reads the enabled sensors that are due, each at its own rate,
 * and returns the ones it read, so that the caller acts only on fresh values:
 *
 * @code{.cpp}
 * while (system.GetChTime() < end)
 * {
 *     system.DoStepDynamics(dt);
 *     for (const auto &sensor : sensors.update(system.GetChTime()))
 *     {
 *         // sensor has just been read; its values are sensor->last_read_values()
 *     }
 * }
 * @endcode
 *
 * A sensor with a sampling period of zero is read at every update(). The sensors can be found by
 * name, get(), or by name and type, get<T>().
 */
class SensorManager : private boost::noncopyable
{
  public:
    using sensor_ptr = std::shared_ptr<SensorBase>;
    using iterator = std::vector<sensor_ptr>::iterator;
    using const_iterator = std::vector<sensor_ptr>::const_iterator;

    SensorManager() = default;
    virtual ~SensorManager() = default;

    /**
     * @brief Add a sensor to manage. Its name must not be taken by another sensor of the manager,
     * unless the sensor has no name
     * @throws std::invalid_argument if the sensor is null or its name is taken
     */
    void add(sensor_ptr sensor);

    /**
     * @brief Forget all the sensors and their schedule
     */
    void clear();

    /**
     * @brief Read the enabled sensors that are due at time t [s], each at its own rate
     *
     * A sensor is due at its first update, and then every sampling period after its last read.
     * If the updates come further apart than a sensor's period, the sensor is read once, not once
     * for every period missed.
     *
     * @return The sensors read, in the order they were added
     */
    const std::vector<sensor_ptr> &update(real_t t);

    /**
     * @brief Read every enabled sensor now, whatever its schedule. The schedule does not change
     */
    void read_all();

    /**
     * @brief Start the schedule again: every sensor is due at the next update(). Use it when the
     * time starts again, as at the start of an episode
     */
    void reset();

    /**
     * @return The sensors that the last update() read
     */
    const std::vector<sensor_ptr> &last_read() const noexcept { return read_; }

    /**
     * @return The sensor with the given name, or null if there is none
     */
    sensor_ptr get(const std::string &name) const;

    /**
     * @return The sensor with the given name as a T, or null if there is none or it is not a T
     */
    template <typename T> std::shared_ptr<T> get(const std::string &name) const
    {
        return std::dynamic_pointer_cast<T>(get(name));
    }

    /**
     * @return The number of sensors the manager handles
     */
    uint_t n_sensors() const noexcept { return sensors_.size(); }

    iterator begin() { return sensors_.begin(); }
    iterator end() { return sensors_.end(); }

    const_iterator begin() const { return sensors_.begin(); }
    const_iterator end() const { return sensors_.end(); }

  private:
    std::vector<sensor_ptr> sensors_;

    /// When each sensor is due next [s]; NaN until its first read
    std::vector<real_t> next_read_;

    /// The sensors the last update() read
    std::vector<sensor_ptr> read_;
};

} // namespace sensors
} // namespace bitsim

#endif // BITSIM_SENSORS_SENSOR_MANAGER_H
