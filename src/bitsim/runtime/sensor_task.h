#ifndef BITSIM_RUNTIME_SENSOR_TASK_H
#define BITSIM_RUNTIME_SENSOR_TASK_H

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/task_base.h"
#include "bitsim/runtime/topic_endpoints.h"
#include "bitsim/sensors/messages/sensor_reading.h"
#include "bitsim/sensors/sensor_base.h"

#include <memory>
#include <string>

namespace bitsim
{
namespace runtime
{

///
/// @ingroup bitsim_runtime
/// @brief A sensor's driver: publish the latest sensors::SensorReading only
/// when a new sample has arrived since the previous publication.
///
/// @details The sensor is read when the job starts, so in a StackSimulation it measures the plant
/// as it was then. Give the task a period; the sensor's own, SensorBase::sampling_period(), is
/// what the robot file sets. The message's stamp is the driver's clock at the read, and its origin
/// the true time of the read.
///
class SensorTask final : public TaskBase
{
  public:
    ///
    /// @throws std::invalid_argument for no sensor or an empty topic
    ///
    SensorTask(std::shared_ptr<sensors::SensorBase> sensor, std::string topic);

    void setup(TaskContextBase &context) override;
    void run(TaskContextBase &context) override;

    /// @return How many enabled periods passed without a new reading to publish
    uint_t n_missed() const noexcept { return n_missed_; }

    const sensors::SensorBase &sensor() const noexcept { return *sensor_; }
    const std::string &topic() const noexcept { return topic_; }

  private:
    std::shared_ptr<sensors::SensorBase> sensor_;
    std::string topic_;
    Publisher<sensors::SensorReading> reading_;
    uint_t last_published_count_{0};
    uint_t n_missed_{0};
};

} // namespace runtime
} // namespace bitsim

#endif // BITSIM_RUNTIME_SENSOR_TASK_H
