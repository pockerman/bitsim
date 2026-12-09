// The heading of a robot from its magnetometer. A ground robot drives two laps of a square, and
// works out which way it faces from a gyroscope, which drifts by its bias, and from a
// magnetometer, which reads the Earth's field distorted by the robot itself: the magnets of its
// motors and its steel offset the readings, its iron bends them. Before it drives, the robot
// spins twice on the spot and fits an ellipse to the readings, which takes most of that off. The
// example compares the heading from the gyroscope alone, from the raw and the calibrated
// magnetometer, and from the two fused with a complementary filter.
//
// Usage: magnetometer_heading

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/gyro_heading.h"
#include "bitsim/estimation/magnetometer_calibration.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/sensors/backends/sim_magnetometer_backend.h"
#include "bitsim/utils/io/print_utils.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace magnetometer_heading
{

using bitsim::real_t;
using bitsim::estimation::GyroHeading;
using bitsim::estimation::magnetic_heading;
using bitsim::estimation::MagnetometerCalibration;
using bitsim::sensors::backends::SIM_MagnetometerBackend;

const real_t PI = 3.14159265358979323846;
const real_t DT = 0.02;                    // 50 readings a second [s]
const real_t GYRO_BIAS = 0.5 * PI / 180.0; // [rad/s]
const real_t GYRO_NOISE = 0.003;           // [rad/s]
const real_t TAU = 2.0;                    // the time constant of the complementary filter [s]
const real_t SPEED = 0.5;                  // on the straight legs [m/s]

// The difference of two angles, in degrees in [-180, 180]
real_t error_degrees(real_t estimate, real_t truth)
{
    return std::remainder(estimate - truth, 2.0 * PI) * 180.0 / PI;
}

// The heading in degrees, in [-180, 180], with no -0 for what rounds to zero
real_t heading_degrees(real_t heading)
{
    const real_t d = std::remainder(heading, 2.0 * PI) * 180.0 / PI;
    return std::abs(d) < 0.5 ? 0.0 : d;
}

// A part of the drive: how long, how fast the robot turns [rad/s], and how fast it drives [m/s]
struct Leg
{
    real_t duration;
    real_t turn_rate;
    real_t speed;
};

struct Errors
{
    real_t squares{0.0};
    real_t worst{0.0};
    void add(real_t e)
    {
        squares += e * e;
        worst = std::max(worst, std::abs(e));
    }
};

void run()
{
    // the magnetometer on the robot: its soft and hard iron, noise and resolution
    SIM_MagnetometerBackend magnetometer;
    SIM_MagnetometerBackend::Errors e;
    e.soft_iron << 1.10, 0.05, 0.02, 0.05, 0.90, -0.03, 0.02, -0.03, 1.02;
    e.hard_iron = {15.0, -8.0, 5.0};
    e.noise = 0.3;
    e.resolution = 0.1;
    magnetometer.set_errors(e);
    std::mt19937 rng(1);
    std::normal_distribution<real_t> gyro_noise(0.0, GYRO_NOISE);

    real_t heading = 0.0; // the truth [rad]
    const auto read_magnetometer = [&](real_t speed)
    {
        magnetometer.set_orientation(bitsim::geometry::rot_z(heading));
        // the motors' field grows with their current, with the speed the robot drives at
        const real_t load = speed / SPEED;
        magnetometer.set_disturbance({1.2 * load, -0.6 * load, 0.4 * load});
        const auto v = magnetometer.read_values();
        return std::array<real_t, 3>{v[0], v[1], v[2]};
    };

    bitsim::utils::io::print_title("1. Calibrating: two turns on the spot");
    MagnetometerCalibration calibration;
    std::vector<std::pair<real_t, std::array<real_t, 3>>> spin;
    const real_t spin_rate = PI / 2.0;
    for (int k = 0; k < static_cast<int>(std::lround(8.0 / DT)); ++k)
    {
        const auto b = read_magnetometer(0.0);
        calibration.add(b);
        spin.emplace_back(heading, b);
        heading += spin_rate * DT;
    }
    calibration.fit_planar();
    Errors raw_spin;
    Errors calibrated_spin;
    for (const auto &[truth, b] : spin)
    {
        raw_spin.add(error_degrees(magnetic_heading(b), truth));
        calibrated_spin.add(error_degrees(magnetic_heading(calibration.apply(b)), truth));
    }
    std::cout << std::fixed << std::setprecision(1) << "  " << calibration.n_readings()
              << " readings; the hard iron is (" << e.hard_iron[0] << ", " << e.hard_iron[1]
              << ") uT, the fit finds (" << calibration.offset()[0] << ", "
              << calibration.offset()[1] << ")\n"
              << "  over the spin the heading is off by up to " << raw_spin.worst
              << " degrees raw, " << calibrated_spin.worst << " calibrated\n";

    bitsim::utils::io::print_title(
        "2. Two laps of a square: 10 s legs at 0.5 m/s, 90 degree turns");
    std::cout << "  the heading's error [degrees]\n"
              << "    time [s]  heading  gyroscope     raw  calibrated   fused\n";
    std::vector<Leg> legs;
    for (int i = 0; i < 8; ++i)
    {
        legs.push_back({10.0, 0.0, SPEED});
        legs.push_back({2.0, PI / 4.0, 0.0});
    }
    heading = std::remainder(heading, 2.0 * PI);
    GyroHeading gyro(heading, 0.0); // no calibration: the bias stays in
    real_t fused = heading;
    Errors gyro_errors, raw_errors, calibrated_errors, fused_errors;
    real_t time = 0.0;
    int step = 0;
    for (const Leg &leg : legs)
    {
        for (int k = 0; k < static_cast<int>(std::lround(leg.duration / DT)); ++k)
        {
            heading += leg.turn_rate * DT;
            const real_t rate = leg.turn_rate + GYRO_BIAS + gyro_noise(rng);
            gyro.update(rate, DT);
            const auto b = read_magnetometer(leg.speed);
            const real_t raw = magnetic_heading(b);
            const real_t calibrated = magnetic_heading(calibration.apply(b));
            // the gyroscope over seconds, the magnetometer over the long run
            fused += rate * DT;
            fused += DT / TAU * std::remainder(calibrated - fused, 2.0 * PI);
            time += DT;
            ++step;

            const real_t g = error_degrees(gyro.heading(), heading);
            const real_t r = error_degrees(raw, heading);
            const real_t c = error_degrees(calibrated, heading);
            const real_t f = error_degrees(fused, heading);
            gyro_errors.add(g);
            raw_errors.add(r);
            calibrated_errors.add(c);
            fused_errors.add(f);
            // halfway along each straight leg
            if (leg.speed > 0.0 && k == static_cast<int>(std::lround(5.0 / DT)))
            {
                std::cout << std::setw(12) << std::setprecision(1) << time << std::setw(9)
                          << std::setprecision(0) << heading_degrees(heading)
                          << std::setprecision(1) << std::setw(11) << g << std::setw(8) << r
                          << std::setw(12) << c << std::setw(8) << f << "\n";
            }
        }
    }

    bitsim::utils::io::print_title("3. Over the whole drive");
    std::cout << "    heading from       rms [degrees]  worst [degrees]\n";
    const auto summary = [step](const std::string &name, const Errors &errors)
    {
        std::cout << "    " << std::left << std::setw(19) << name << std::right
                  << std::setprecision(1) << std::setw(13) << std::sqrt(errors.squares / step)
                  << std::setw(17) << errors.worst << "\n";
    };
    summary("gyroscope", gyro_errors);
    summary("raw magnetometer", raw_errors);
    summary("calibrated", calibrated_errors);
    summary("fused", fused_errors);
}

} // namespace magnetometer_heading

int main()
{
    magnetometer_heading::run();
    return 0;
}
