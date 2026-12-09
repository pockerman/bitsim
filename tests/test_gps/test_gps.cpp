#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/diff_drive_ekf.h"
#include "bitsim/geometry/geodetic.h"
#include "bitsim/sensors/backends/sim_gps_backend.h"
#include "bitsim/sensors/gps_sensor.h"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>

namespace
{
using bitsim::real_t;
using namespace bitsim::geometry;
using bitsim::sensors::GPSFix;
using bitsim::sensors::GPSSensor;
using bitsim::sensors::backends::GPSBackendBase;
using bitsim::sensors::backends::SIM_GPSBackend;

const Geodetic GREENWICH{51.4779, -0.0015, 45.0};

SIM_GPSBackend::Errors no_errors()
{
    SIM_GPSBackend::Errors e;
    e.horizontal_noise = 0.0;
    e.vertical_noise = 0.0;
    e.horizontal_drift = 0.0;
    e.vertical_drift = 0.0;
    e.velocity_noise = 0.0;
    e.latency = 0.0;
    return e;
}
} // namespace

TEST(TestGeodetic, EarthCentredEarthFixed)
{
    const auto equator = geodetic_to_ecef({0.0, 0.0, 0.0});
    EXPECT_NEAR(equator[0], WGS84_A, 1.0e-6);
    EXPECT_NEAR(equator[1], 0.0, 1.0e-6);
    const auto pole = geodetic_to_ecef({90.0, 0.0, 0.0});
    EXPECT_NEAR(pole[2], WGS84_A * (1.0 - WGS84_F), 1.0e-6); // the semi-minor axis
    EXPECT_NEAR(std::hypot(pole[0], pole[1]), 0.0, 1.0e-6);

    for (const Geodetic &g :
         {GREENWICH, Geodetic{-33.86, 151.21, 10.0}, Geodetic{89.9999, 45.0, 1000.0},
          Geodetic{-90.0, 0.0, -20.0}, Geodetic{0.0, -179.99, 8848.0}})
    {
        const Geodetic back = ecef_to_geodetic(geodetic_to_ecef(g));
        EXPECT_NEAR(back.latitude, g.latitude, 1.0e-9);
        if (std::abs(g.latitude) < 89.0)
        {
            EXPECT_NEAR(back.longitude, g.longitude, 1.0e-9);
        }
        EXPECT_NEAR(back.altitude, g.altitude, 1.0e-6);
    }
}

TEST(TestGeodetic, LocalTangentPlane)
{
    const LocalTangentPlane plane(GREENWICH);
    const auto zero = plane.to_enu(GREENWICH);
    EXPECT_NEAR(std::hypot(zero[0], zero[1], zero[2]), 0.0, 1.0e-6);

    // a thousandth of a degree north is about 111.25 m at this latitude, east about 69.4 m
    const auto north = plane.to_enu({GREENWICH.latitude + 0.001, GREENWICH.longitude, 45.0});
    EXPECT_NEAR(north[1], 111.25, 0.05);
    EXPECT_NEAR(north[0], 0.0, 1.0e-6);
    const auto east = plane.to_enu({GREENWICH.latitude, GREENWICH.longitude + 0.001, 45.0});
    EXPECT_NEAR(east[0], 69.44, 0.05);

    for (const std::array<real_t, 3> &enu :
         {std::array<real_t, 3>{100.0, -250.0, 3.0}, std::array<real_t, 3>{-1500.0, 800.0, -10.0}})
    {
        const auto back = plane.to_enu(plane.to_geodetic(enu));
        for (int i = 0; i < 3; ++i)
        {
            EXPECT_NEAR(back[i], enu[i], 1.0e-6);
        }
    }
}

TEST(TestSimGPS, WithNoErrorsTheFixIsTheTruth)
{
    SIM_GPSBackend gps(GREENWICH, 5.0);
    gps.set_errors(no_errors());
    EXPECT_EQ(gps.n_read_values(), 7u);
    EXPECT_FALSE(gps.fix().valid); // nothing yet
    gps.update(0.0, {12.0, -7.0, 2.0}, {1.0, 0.5, 0.0});
    ASSERT_TRUE(gps.fix().valid);
    const auto p = gps.fix_position();
    EXPECT_NEAR(p[0], 12.0, 1.0e-6);
    EXPECT_NEAR(p[1], -7.0, 1.0e-6);
    EXPECT_NEAR(p[2], 2.0, 1.0e-6);
    EXPECT_DOUBLE_EQ(gps.fix().velocity[1], 0.5);
    const auto v = gps.read_values();
    EXPECT_DOUBLE_EQ(v[0], 1.0);
    EXPECT_DOUBLE_EQ(v[1], gps.fix().position.latitude);
}

TEST(TestSimGPS, UpdateRateAndLatency)
{
    SIM_GPSBackend gps(GREENWICH, 5.0);
    auto e = no_errors();
    e.latency = 0.1;
    gps.set_errors(e);
    std::set<long> fix_times;
    for (int k = 0; k <= 300; ++k)
    {
        const real_t t = k * 0.01;
        gps.update(t, {1.0 * t, 0.0, 0.0}, {1.0, 0.0, 0.0}); // east at 1 m/s
        if (gps.fix().valid)
        {
            fix_times.insert(std::lround(gps.fix().time * 1000.0));
            // the fix measures where the receiver was when it measured, latency before
            EXPECT_LE(gps.fix().time, t - 0.1 + 1.0e-9);
            EXPECT_NEAR(gps.fix_position()[0], gps.fix().time, 1.0e-6);
        }
    }
    // five a second: 0, 0.2, ..., 2.8, ready by 2.9
    EXPECT_EQ(fix_times.size(), 15u);
    EXPECT_EQ(*fix_times.rbegin(), 2800);
}

TEST(TestSimGPS, TheDriftWandersSlowly)
{
    SIM_GPSBackend gps(GREENWICH, 1.0);
    auto e = no_errors();
    e.horizontal_drift = 2.0;
    e.drift_time = 60.0;
    gps.set_errors(e);
    std::vector<real_t> east;
    for (int k = 0; k < 40000; ++k)
    {
        gps.update(k * 1.0, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
        east.push_back(gps.drift()[0]);
    }
    real_t mean = 0.0;
    for (const real_t x : east)
    {
        mean += x;
    }
    mean /= east.size();
    real_t variance = 0.0;
    real_t lagged = 0.0;
    for (std::size_t i = 0; i < east.size(); ++i)
    {
        variance += (east[i] - mean) * (east[i] - mean);
        if (i >= 60)
        {
            lagged += (east[i] - mean) * (east[i - 60] - mean);
        }
    }
    variance /= east.size();
    lagged /= (east.size() - 60);
    EXPECT_NEAR(std::sqrt(variance), 2.0, 0.25);
    // over one time constant it keeps 1/e of itself
    EXPECT_NEAR(lagged / variance, std::exp(-1.0), 0.1);
}

TEST(TestSimGPS, NoiseVelocityAndOutages)
{
    SIM_GPSBackend gps(GREENWICH, 10.0);
    auto e = no_errors();
    e.horizontal_noise = 0.8;
    e.velocity_noise = 0.05;
    gps.set_errors(e);
    real_t squares = 0.0;
    real_t speed_squares = 0.0;
    int n = 0;
    int invalid = 0;
    for (int k = 0; k < 20000; ++k)
    {
        const real_t t = k * 0.1;
        gps.set_outage(k >= 5000 && k < 6000);
        gps.update(t, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
        if (!gps.fix().valid)
        {
            ++invalid;
            continue;
        }
        const auto p = gps.fix_position();
        squares += p[0] * p[0];
        speed_squares += gps.fix().velocity[0] * gps.fix().velocity[0];
        ++n;
    }
    EXPECT_EQ(invalid, 1000);
    EXPECT_NEAR(std::sqrt(squares / n), 0.8, 0.03);
    EXPECT_NEAR(std::sqrt(speed_squares / n), 0.05, 0.003);
    EXPECT_FALSE(gps.is_in_outage());
}

TEST(TestSimGPS, ChecksLoadsAndIsCreatedByName)
{
    SIM_GPSBackend gps;
    auto e = no_errors();
    e.drift_time = 0.0;
    EXPECT_THROW(gps.set_errors(e), std::invalid_argument);
    e = no_errors();
    e.latency = -1.0;
    EXPECT_THROW(gps.set_errors(e), std::invalid_argument);
    EXPECT_THROW(SIM_GPSBackend(GREENWICH, 0.0), std::invalid_argument);
    gps.update(1.0, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
    EXPECT_THROW(gps.update(0.5, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}), std::invalid_argument);

    SIM_GPSBackend loaded;
    loaded.load(nlohmann::json{{"update_rate", 10.0},
                               {"origin", {-33.86, 151.21, 10.0}},
                               {"horizontal_noise", 0.5},
                               {"latency", 0.2}});
    EXPECT_DOUBLE_EQ(loaded.update_rate(), 10.0);
    EXPECT_DOUBLE_EQ(loaded.plane().origin().latitude, -33.86);
    EXPECT_DOUBLE_EQ(loaded.errors().horizontal_noise, 0.5);
    EXPECT_DOUBLE_EQ(loaded.errors().latency, 0.2);

    EXPECT_TRUE(std::dynamic_pointer_cast<SIM_GPSBackend>(GPSBackendBase::create("SIMULATION")));
    EXPECT_THROW(GPSBackendBase::create("SEXTANT"), std::runtime_error);
}

TEST(TestGPSSensor, ReadsTheFix)
{
    auto backend = std::make_shared<SIM_GPSBackend>(GREENWICH, 5.0);
    backend->set_errors(no_errors());
    GPSSensor sensor(backend, "gps");
    sensor.init();
    EXPECT_FALSE(sensor.fix().valid);
    backend->update(0.0, {0.0, 100.0, 0.0}, {0.0, 0.0, 0.0});
    sensor.read_values();
    const GPSFix fix = sensor.fix();
    ASSERT_TRUE(fix.valid);
    EXPECT_NEAR(backend->plane().to_enu(fix.position)[1], 100.0, 1.0e-6);
    EXPECT_EQ(sensor.sensor_units(), "FIX,DEG,DEG,M,M/S,M/S,M/S");
    EXPECT_THROW(GPSSensor(nullptr), std::logic_error);
    EXPECT_THROW(GPSFix::from_values({1.0, 2.0}), std::invalid_argument);
}

TEST(TestDiffDriveEKF, CorrectsWithAPosition)
{
    using bitsim::estimation::DiffDriveEKF;
    using bitsim::estimation::DiffDriveMap;
    const DiffDriveMap map(bitsim::trajectory::RoundedRectangle(1.0, 1.0, 0.2), {});
    // it thinks it starts 3 m off, and is not sure of it
    DiffDriveEKF ekf(map, {3.0, -2.0, 0.0}, DiffDriveEKF::Parameters(), {5.0, 0.01, 0.001});
    for (int k = 0; k < 20; ++k)
    {
        ekf.predict(0.0, 0.0, 0.1);
        const auto result = ekf.update_position(0.0, 0.0, 1.0);
        EXPECT_TRUE(result.accepted);
    }
    EXPECT_NEAR(ekf.pose().x, 0.0, 0.1);
    EXPECT_NEAR(ekf.pose().y, 0.0, 0.1);
    // a fix far beyond what it believes is gated out
    EXPECT_FALSE(ekf.update_position(500.0, 0.0, 1.0).accepted);
}
