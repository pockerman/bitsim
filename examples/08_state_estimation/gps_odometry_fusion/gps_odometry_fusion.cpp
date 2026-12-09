// GPS and odometry, fused. A robot drives three laps of a square around a field, and works out
// where it is from its wheel encoders and gyroscope, which drift, and from a GPS receiver, which
// does not drift but is metres off and stops when the robot drives under the trees for half a
// minute. An extended Kalman filter fuses the two: the encoders and the gyroscope carry it from
// one fix to the next, and through the outage, and every fix pulls it back. The example compares
// the robot's position from dead reckoning, from GPS alone and from the filter.
//
// Usage: gps_odometry_fusion

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/diff_drive_ekf.h"
#include "bitsim/geometry/geodetic.h"
#include "bitsim/sensors/backends/sim_gps_backend.h"
#include "bitsim/trajectory/rounded_rectangle.h"
#include "bitsim/utils/io/print_utils.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace gps_odometry_fusion
{

using bitsim::real_t;
using bitsim::estimation::DiffDriveEKF;
using bitsim::estimation::DiffDriveMap;
using bitsim::sensors::backends::SIM_GPSBackend;

const real_t PI = 3.14159265358979323846;
const real_t DT = 0.02;                    // 50 steps a second [s]
const real_t SPEED = 1.5;                  // [m/s]
const real_t SCALE_ERROR = 0.02;           // the encoders read 2 % long
const real_t GYRO_BIAS = 0.3 * PI / 180.0; // [rad/s]
const real_t GYRO_NOISE = 0.002;           // [rad/s]
const real_t OUTAGE_FROM = 120.0;          // under the trees [s]
const real_t OUTAGE_TO = 150.0;

// A part of the drive: how long [s], and how fast the robot turns [rad/s]
struct Leg
{
    real_t duration;
    real_t turn_rate;
};

struct Errors
{
    real_t squares{0.0};
    real_t worst{0.0};
    int n{0};
    void add(real_t e)
    {
        squares += e * e;
        worst = std::max(worst, e);
        ++n;
    }
    real_t rms() const { return n > 0 ? std::sqrt(squares / n) : 0.0; }
};

void run()
{
    // three laps of a square: 20 s straight, then 90 degrees in 4 s
    std::vector<Leg> legs;
    for (int i = 0; i < 12; ++i)
    {
        legs.push_back({20.0, 0.0});
        legs.push_back({4.0, PI / 8.0});
    }

    SIM_GPSBackend gps; // 5 fixes a second, about 2 m off, from the Royal Observatory
    const real_t gps_sigma =
        std::hypot(gps.errors().horizontal_noise, gps.errors().horizontal_drift);
    std::mt19937 rng(7);
    std::normal_distribution<real_t> gyro_noise(0.0, GYRO_NOISE);

    // the filter needs a map; it uses no line and no walls here
    const DiffDriveMap map(bitsim::trajectory::RoundedRectangle(1.0, 1.0, 0.2), {});
    DiffDriveEKF ekf(map, {0.0, 0.0, 0.0}, DiffDriveEKF::Parameters(), {0.1, 0.01, 0.01});

    // the truth, and dead reckoning: x east, y north, the heading from east
    real_t x = 0.0, y = 0.0, heading = 0.0;
    real_t dx = 0.0, dy = 0.0, dheading = 0.0;
    real_t time = 0.0;
    real_t last_fix = -1.0;
    Errors reckoned, gps_only, fused_with_gps, fused_outage;

    bitsim::utils::io::print_title("1. Three laps of a square at 1.5 m/s");
    std::cout << "  the encoders read 2 % long, the gyroscope has a bias of 0.3 degrees/s;\n"
              << "  GPS at 5 Hz, about " << std::fixed << std::setprecision(1) << gps_sigma
              << " m off, and none from " << std::setprecision(0) << OUTAGE_FROM << " to "
              << OUTAGE_TO << " s\n\n"
              << "    time [s]   off by [m]: dead reckoning     GPS  fused   fused sigma [m]\n";
    int step = 0;
    for (const Leg &leg : legs)
    {
        for (int k = 0; k < static_cast<int>(std::lround(leg.duration / DT)); ++k)
        {
            // the truth moves
            heading += leg.turn_rate * DT;
            x += SPEED * std::cos(heading) * DT;
            y += SPEED * std::sin(heading) * DT;
            time += DT;
            ++step;

            // what the encoders and the gyroscope say
            const real_t distance = SPEED * DT * (1.0 + SCALE_ERROR);
            const real_t rate = leg.turn_rate + GYRO_BIAS + gyro_noise(rng);
            dheading += rate * DT;
            dx += distance * std::cos(dheading);
            dy += distance * std::sin(dheading);
            ekf.predict(distance, rate, DT);

            // the GPS, and a new fix for the filter
            gps.set_outage(time >= OUTAGE_FROM && time < OUTAGE_TO);
            gps.update(time, {x, y, 0.0},
                       {SPEED * std::cos(heading), SPEED * std::sin(heading), 0.0});
            const auto &fix = gps.fix();
            const bool new_fix = fix.valid && fix.time > last_fix;
            if (new_fix)
            {
                last_fix = fix.time;
                const auto p = gps.fix_position();
                ekf.update_position(p[0], p[1], gps_sigma);
            }

            const auto pose = ekf.pose();
            const real_t e_reckoned = std::hypot(dx - x, dy - y);
            const real_t e_fused = std::hypot(pose.x - x, pose.y - y);
            reckoned.add(e_reckoned);
            (time >= OUTAGE_FROM && time < OUTAGE_TO ? fused_outage : fused_with_gps).add(e_fused);
            std::string gps_error = "     -";
            if (fix.valid)
            {
                const auto p = gps.fix_position();
                const real_t e = std::hypot(p[0] - x, p[1] - y);
                if (new_fix)
                {
                    gps_only.add(e);
                }
                std::ostringstream text;
                text << std::fixed << std::setprecision(1) << std::setw(6) << e;
                gps_error = text.str();
            }
            if (step % static_cast<int>(std::lround(24.0 / DT)) == 0)
            {
                const auto &P = ekf.covariance();
                std::cout << std::setw(12) << std::setprecision(0) << time << std::setprecision(1)
                          << std::setw(29) << e_reckoned << "  " << gps_error << std::setw(7)
                          << e_fused << std::setw(18) << std::sqrt(P(0, 0) + P(1, 1)) << "\n";
            }
        }
    }

    bitsim::utils::io::print_title("2. Over the whole drive");
    std::cout << "    position from      rms [m]  worst [m]\n";
    const auto row = [](const std::string &name, const Errors &e)
    {
        std::cout << "    " << std::left << std::setw(18) << name << std::right
                  << std::setprecision(2) << std::setw(8) << e.rms() << std::setw(11) << e.worst
                  << "\n";
    };
    row("dead reckoning", reckoned);
    row("GPS", gps_only);
    row("fused, with GPS", fused_with_gps);
    row("fused, no GPS", fused_outage);
    std::cout << std::setprecision(3) << "\n  the gyroscope's bias: " << GYRO_BIAS * 180.0 / PI
              << " degrees/s, the filter's estimate " << ekf.gyro_bias() * 180.0 / PI << "\n";
}

} // namespace gps_odometry_fusion

int main()
{
    gps_odometry_fusion::run();
    return 0;
}
