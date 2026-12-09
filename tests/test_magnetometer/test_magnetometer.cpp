#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/magnetometer_calibration.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/sensors/backends/sim_magnetometer_backend.h"
#include "bitsim/sensors/magnetometer_sensor.h"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::RealMat3d;
using bitsim::estimation::magnetic_heading;
using bitsim::estimation::MagnetometerCalibration;
using bitsim::estimation::tilt_compensated_heading;
using bitsim::geometry::from_yaw_pitch_roll;
using bitsim::geometry::rot_z;
using bitsim::sensors::MagnetometerSensor;
using bitsim::sensors::backends::MagnetometerBackendBase;
using bitsim::sensors::backends::SIM_MagnetometerBackend;

const real_t PI = 3.14159265358979323846;

std::array<real_t, 3> read(SIM_MagnetometerBackend &m)
{
    const auto v = m.read_values();
    return {v[0], v[1], v[2]};
}

// The difference of two angles, in [-pi, pi]
real_t angle_difference(real_t a, real_t b) { return std::remainder(a - b, 2.0 * PI); }

// A body with a symmetric soft iron and a hard iron offset
SIM_MagnetometerBackend::Errors distorted()
{
    SIM_MagnetometerBackend::Errors e;
    e.soft_iron << 1.10, 0.05, 0.02, 0.05, 0.90, -0.03, 0.02, -0.03, 1.02;
    e.hard_iron = {15.0, -8.0, 5.0};
    return e;
}
} // namespace

TEST(TestSimMagnetometer, ReadsTheEarthsFieldInTheBody)
{
    SIM_MagnetometerBackend m; // 20 uT north along x, 45 uT down
    EXPECT_EQ(m.n_read_values(), 3u);
    EXPECT_EQ(m.sensor_units(), "UT");
    for (const real_t psi : {0.0, 0.7, -2.0, 3.0})
    {
        m.set_orientation(rot_z(psi));
        const auto b = read(m);
        EXPECT_NEAR(b[0], 20.0 * std::cos(psi), 1.0e-12);
        EXPECT_NEAR(b[1], -20.0 * std::sin(psi), 1.0e-12);
        EXPECT_NEAR(b[2], -45.0, 1.0e-12);
        EXPECT_NEAR(magnetic_heading(b), psi, 1.0e-12);
    }
    // the orientation from a source, each read
    real_t yaw = 0.3;
    m.set_orientation_source([&yaw]() { return rot_z(yaw); });
    EXPECT_NEAR(magnetic_heading(read(m)), 0.3, 1.0e-12);
    yaw = -1.1;
    EXPECT_NEAR(magnetic_heading(read(m)), -1.1, 1.0e-12);
}

TEST(TestSimMagnetometer, DistortionsNoiseAndResolution)
{
    SIM_MagnetometerBackend m;
    m.set_errors(distorted());
    const auto truth = m.true_field();
    auto b = read(m);
    const auto &e = m.errors();
    for (int i = 0; i < 3; ++i)
    {
        const real_t expected = e.soft_iron(i, 0) * truth[0] + e.soft_iron(i, 1) * truth[1] +
                                e.soft_iron(i, 2) * truth[2] + e.hard_iron[i];
        EXPECT_NEAR(b[i], expected, 1.0e-12);
    }
    m.set_disturbance({1.0, 2.0, 3.0});
    const auto disturbed = read(m);
    EXPECT_NEAR(disturbed[1] - b[1], 2.0, 1.0e-12);

    // noise of the standard deviation, the same from the same seed
    SIM_MagnetometerBackend noisy;
    SIM_MagnetometerBackend::Errors n;
    n.noise = 0.5;
    noisy.set_errors(n);
    real_t sum = 0.0;
    real_t squares = 0.0;
    const int count = 20000;
    std::vector<real_t> first;
    for (int k = 0; k < count; ++k)
    {
        const real_t x = read(noisy)[0] - 20.0;
        if (k < 3)
        {
            first.push_back(x);
        }
        sum += x;
        squares += x * x;
    }
    EXPECT_NEAR(sum / count, 0.0, 0.02);
    EXPECT_NEAR(std::sqrt(squares / count), 0.5, 0.02);
    noisy.set_errors(n); // the seed again
    EXPECT_DOUBLE_EQ(read(noisy)[0] - 20.0, first[0]);

    SIM_MagnetometerBackend coarse;
    SIM_MagnetometerBackend::Errors r;
    r.resolution = 0.3;
    coarse.set_errors(r);
    coarse.set_orientation(rot_z(0.4));
    const auto q = read(coarse);
    EXPECT_NEAR(std::remainder(q[0], 0.3), 0.0, 1.0e-9);

    r.noise = -1.0;
    EXPECT_THROW(coarse.set_errors(r), std::invalid_argument);
}

TEST(TestSimMagnetometer, LoadsAndIsCreatedByName)
{
    SIM_MagnetometerBackend m;
    m.load(nlohmann::json{{"update_rate", 50.0},
                          {"earth_field", {0.0, 25.0, -40.0}},
                          {"hard_iron", {1.0, 2.0, 3.0}},
                          {"soft_iron", {{2.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
                          {"noise", 0.1}});
    EXPECT_DOUBLE_EQ(m.sampling_period(), 0.02);
    EXPECT_DOUBLE_EQ(m.earth_field()[1], 25.0);
    EXPECT_DOUBLE_EQ(m.errors().hard_iron[2], 3.0);
    EXPECT_DOUBLE_EQ(m.errors().soft_iron(0, 0), 2.0);
    EXPECT_DOUBLE_EQ(m.errors().noise, 0.1);
    EXPECT_THROW(m.load(nlohmann::json{{"update_rate", 0.0}}), std::logic_error);

    auto created = MagnetometerBackendBase::create("SIMULATION");
    EXPECT_TRUE(std::dynamic_pointer_cast<SIM_MagnetometerBackend>(created));
    EXPECT_THROW(MagnetometerBackendBase::create("CARRIER_PIGEON"), std::runtime_error);
}

TEST(TestMagneticHeading, TiltCompensation)
{
    SIM_MagnetometerBackend m;
    for (const real_t yaw : {0.0, 1.2, -2.5})
    {
        for (const real_t pitch : {-0.3, 0.0, 0.4})
        {
            for (const real_t roll : {-0.5, 0.2})
            {
                m.set_orientation(from_yaw_pitch_roll({yaw, pitch, roll}));
                const auto b = read(m);
                EXPECT_NEAR(angle_difference(tilt_compensated_heading(b, roll, pitch), yaw), 0.0,
                            1.0e-12);
            }
        }
    }
    // level, the two agree
    m.set_orientation(rot_z(0.8));
    EXPECT_NEAR(tilt_compensated_heading(read(m), 0.0, 0.0), magnetic_heading(read(m)), 1.0e-15);
}

TEST(TestMagnetometerCalibration, FitsAnEllipsoid)
{
    SIM_MagnetometerBackend m;
    m.set_errors(distorted());
    MagnetometerCalibration calibration;
    EXPECT_FALSE(calibration.fit()); // no readings yet
    // readings with the body turned every way
    for (int i = 0; i < 12; ++i)
    {
        for (int j = -3; j <= 3; ++j)
        {
            for (int k = 0; k < 2; ++k)
            {
                m.set_orientation(from_yaw_pitch_roll({i * PI / 6.0, j * 0.4, k * 1.3 - 0.6}));
                calibration.add(read(m));
            }
        }
    }
    ASSERT_TRUE(calibration.fit());
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(calibration.offset()[i], m.errors().hard_iron[i], 1.0e-9);
    }
    // corrected, every reading has the same magnitude, and a level body its true heading
    for (const real_t psi : {0.0, 1.0, 2.5, -1.7})
    {
        m.set_orientation(from_yaw_pitch_roll({psi, 0.3, -0.2}));
        const auto c = calibration.apply(read(m));
        EXPECT_NEAR(std::hypot(c[0], c[1], c[2]), calibration.radius(), 1.0e-9);
        m.set_orientation(rot_z(psi));
        EXPECT_NEAR(angle_difference(magnetic_heading(calibration.apply(read(m))), psi), 0.0,
                    1.0e-9);
    }
}

TEST(TestMagnetometerCalibration, FitsAnEllipseForAGroundRobot)
{
    SIM_MagnetometerBackend m;
    m.set_errors(distorted());
    MagnetometerCalibration calibration;
    // a robot spinning on the spot: level, every heading
    for (int i = 0; i < 72; ++i)
    {
        m.set_orientation(rot_z(i * PI / 36.0));
        calibration.add(read(m));
    }
    // all in one plane, it is no ellipsoid
    EXPECT_FALSE(calibration.fit());
    EXPECT_FALSE(calibration.is_fitted());
    ASSERT_TRUE(calibration.fit_planar());
    for (const real_t psi : {0.1, 1.9, -3.0, -0.8})
    {
        m.set_orientation(rot_z(psi));
        const auto raw = read(m);
        EXPECT_NEAR(angle_difference(magnetic_heading(calibration.apply(raw)), psi), 0.0, 1.0e-9);
    }
    // uncorrected, the heading is far off
    m.set_orientation(rot_z(1.0));
    EXPECT_GT(std::abs(angle_difference(magnetic_heading(read(m)), 1.0)), 0.2); // 11 degrees

    MagnetometerCalibration few;
    few.add({1.0, 2.0, 3.0});
    EXPECT_FALSE(few.fit_planar());
    EXPECT_EQ(few.apply({1.0, 2.0, 3.0})[1], 2.0); // no fit: as it is
    calibration.clear();
    EXPECT_EQ(calibration.n_readings(), 0u);
    EXPECT_FALSE(calibration.is_fitted());
}

TEST(TestMagnetometerSensor, ReadsItsBackend)
{
    auto backend = std::make_shared<SIM_MagnetometerBackend>();
    backend->set_orientation(rot_z(0.5));
    MagnetometerSensor sensor(backend, "compass");
    sensor.init();
    EXPECT_EQ(sensor.field()[0], 0.0); // zeros before the first read
    sensor.read_values();
    EXPECT_NEAR(magnetic_heading(sensor.field()), 0.5, 1.0e-12);
    EXPECT_EQ(sensor.sensor_units(), "UT");
    EXPECT_EQ(sensor.backend_type_str(), SIM_MagnetometerBackend::BACKEND_TYPE);
    EXPECT_THROW(MagnetometerSensor(nullptr), std::logic_error);
    auto created = MagnetometerSensor::create("SIMULATION", "mag");
    EXPECT_EQ(created->sensor_name(), "mag");
}
