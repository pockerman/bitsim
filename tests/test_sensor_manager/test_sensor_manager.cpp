#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/sensors/sensor_base.h"
#include "bitsim/sensors/sensor_manager.h"

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::sensors::SensorBase;
using bitsim::sensors::SensorManager;

// A sensor that counts its reads
class CountingSensor : public SensorBase
{
  public:
    explicit CountingSensor(const std::string &name, real_t rate = 0.0)
        : SensorBase("CountingSensor", name)
    {
        set_update_rate(rate);
    }

    void init() override
    {
        values_.assign(1, 0.0);
        enable();
    }

    const std::vector<real_t> &read_values() override
    {
        ++n_reads;
        values_.assign(1, static_cast<real_t>(n_reads));
        return values_;
    }

    std::string backend_type_str() const override { return bitsim::consts::INVALID_STR; }
    std::string sensor_units() const override { return "reads"; }

    uint_t n_reads{0};
};

// Another type of sensor, to look up by type
class OtherSensor : public CountingSensor
{
  public:
    using CountingSensor::CountingSensor;
};

std::shared_ptr<CountingSensor> make(const std::string &name, real_t rate)
{
    auto s = std::make_shared<CountingSensor>(name, rate);
    s->init();
    return s;
}
} // namespace

TEST(TestSensorBase, SamplingPeriodAndRate)
{
    CountingSensor s("s");
    EXPECT_DOUBLE_EQ(s.sampling_period(), 0.0);
    EXPECT_DOUBLE_EQ(s.update_rate(), 0.0);
    s.set_update_rate(20.0);
    EXPECT_DOUBLE_EQ(s.sampling_period(), 0.05);
    EXPECT_DOUBLE_EQ(s.update_rate(), 20.0);
    s.set_sampling_period(0.01);
    EXPECT_DOUBLE_EQ(s.update_rate(), 100.0);
    EXPECT_THROW(s.set_update_rate(-1.0), std::invalid_argument);
    EXPECT_THROW(s.set_sampling_period(-0.1), std::invalid_argument);
}

TEST(TestSensorManager, ReadsEachSensorAtItsOwnRate)
{
    SensorManager manager;
    auto sonar = make("sonar", 20.0);
    auto imu = make("imu", 100.0);
    auto every = make("every", 0.0);
    manager.add(sonar);
    manager.add(imu);
    manager.add(every);
    EXPECT_EQ(manager.n_sensors(), 3u);

    // One second in steps of 1 ms
    uint_t n_updates = 0;
    for (int k = 0; k < 1000; ++k)
    {
        manager.update(k * 0.001);
        ++n_updates;
    }
    EXPECT_EQ(sonar->n_reads, 20u);
    EXPECT_EQ(imu->n_reads, 100u);
    EXPECT_EQ(every->n_reads, n_updates);
}

TEST(TestSensorManager, ReturnsTheSensorsItRead)
{
    SensorManager manager;
    auto slow = make("slow", 10.0);
    auto fast = make("fast", 50.0);
    manager.add(slow);
    manager.add(fast);

    // Both are due at the first update, in the order they were added
    auto read = manager.update(0.0);
    ASSERT_EQ(read.size(), 2u);
    EXPECT_EQ(read[0], slow);
    EXPECT_EQ(read[1], fast);

    // Only the fast one after 20 ms, and nothing in between
    EXPECT_TRUE(manager.update(0.01).empty());
    read = manager.update(0.02);
    ASSERT_EQ(read.size(), 1u);
    EXPECT_EQ(read[0], fast);
    EXPECT_EQ(manager.last_read().size(), 1u);
}

TEST(TestSensorManager, SkipsDisabledSensors)
{
    SensorManager manager;
    auto s = make("s", 0.0);
    manager.add(s);
    s->disable();
    EXPECT_TRUE(manager.update(0.0).empty());
    manager.read_all();
    EXPECT_EQ(s->n_reads, 0u);
    s->enable();
    EXPECT_EQ(manager.update(0.1).size(), 1u);
}

TEST(TestSensorManager, AGapDoesNotCatchUp)
{
    SensorManager manager;
    auto s = make("s", 10.0);
    manager.add(s);
    manager.update(0.0);
    // Half a second later: one read, not five, and the schedule starts again from then
    EXPECT_EQ(manager.update(0.5).size(), 1u);
    EXPECT_TRUE(manager.update(0.55).empty());
    EXPECT_EQ(manager.update(0.6).size(), 1u);
    EXPECT_EQ(s->n_reads, 3u);
}

TEST(TestSensorManager, ResetStartsTheScheduleAgain)
{
    SensorManager manager;
    auto s = make("s", 1.0);
    manager.add(s);
    manager.update(5.0);
    // The time starts again, as in a new episode: without reset the sensor would wait for t = 6
    manager.reset();
    EXPECT_EQ(manager.update(0.0).size(), 1u);
    EXPECT_TRUE(manager.update(0.5).empty());
}

TEST(TestSensorManager, ReadAllIgnoresTheSchedule)
{
    SensorManager manager;
    auto s = make("s", 1.0);
    manager.add(s);
    manager.update(0.0);
    manager.read_all();
    manager.read_all();
    EXPECT_EQ(s->n_reads, 3u);
    // and leaves it as it was
    EXPECT_TRUE(manager.update(0.5).empty());
    EXPECT_EQ(manager.update(1.0).size(), 1u);
}

TEST(TestSensorManager, FindsSensorsByNameAndType)
{
    SensorManager manager;
    auto counting = make("counting", 0.0);
    auto other = std::make_shared<OtherSensor>("other");
    manager.add(counting);
    manager.add(other);

    EXPECT_EQ(manager.get("counting"), counting);
    EXPECT_EQ(manager.get("missing"), nullptr);
    EXPECT_EQ(manager.get<OtherSensor>("other"), other);
    EXPECT_EQ(manager.get<OtherSensor>("counting"), nullptr); // not an OtherSensor
    EXPECT_EQ(manager.get<CountingSensor>("other"), other);   // but an OtherSensor is a Counting

    uint_t n = 0;
    for (const auto &s : manager)
    {
        EXPECT_TRUE(s);
        ++n;
    }
    EXPECT_EQ(n, 2u);
}

TEST(TestSensorManager, RejectsNullAndTakenNames)
{
    SensorManager manager;
    EXPECT_THROW(manager.add(nullptr), std::invalid_argument);
    manager.add(make("s", 0.0));
    EXPECT_THROW(manager.add(make("s", 0.0)), std::invalid_argument);

    // Sensors without names are allowed, any number of them
    manager.add(std::make_shared<CountingSensor>(bitsim::consts::INVALID_STR));
    manager.add(std::make_shared<CountingSensor>(bitsim::consts::INVALID_STR));
    EXPECT_EQ(manager.n_sensors(), 3u);

    manager.clear();
    EXPECT_EQ(manager.n_sensors(), 0u);
    EXPECT_TRUE(manager.update(0.0).empty());
}
