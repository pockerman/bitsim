#ifndef BITSIM_SENSORS_BACKENDS_SIM_GPS_BACKEND_H
#define BITSIM_SENSORS_BACKENDS_SIM_GPS_BACKEND_H

#include "bitsim/bitsim_types.h"
#include "bitsim/extern/nlohmann/json/json.hpp"
#include "bitsim/geometry/geodetic.h"
#include "bitsim/sensors/backends/gps_backend_base.h"

#include <array>
#include <deque>
#include <random>
#include <string>
#include <vector>

namespace bitsim
{
namespace sensors::backends
{

/**
 * @class SIM_GPSBackend
 * @ingroup bitsim_sensors_backends
 * @brief A simulated GPS receiver: fixes at its update rate, late by its latency, with the errors
 * a receiver has, in latitude, longitude and altitude.
 *
 * The simulation gives it the truth every step, with update(): the time, and the position and
 * velocity east, north and up from the origin of its LocalTangentPlane [m, m/s]. A fix measures
 * where the receiver was latency seconds before it is ready, and its position is off by
 *
 * - a **drift**, a first-order Gauss-Markov process of standard deviation horizontal_drift and
 *   vertical_drift and time constant drift_time: the error of the satellites' orbits and clocks and
 *   of the atmosphere, which wanders slowly, so that a receiver standing still sees its fix wander
 *   over minutes, by metres;
 * - **noise**, new each fix, horizontal_noise and vertical_noise.
 *
 * Its velocity, from the Doppler shift, is off by velocity_noise only. During an outage, as under
 * a bridge or in a tunnel, set_outage(true), its fixes are not valid; the drift goes on.
 */
class SIM_GPSBackend final : public GPSBackendBase
{
  public:
    static const std::string BACKEND_TYPE;

    using Vector = std::array<real_t, 3>;

    ///
    /// @brief How the receiver errs. The defaults are those of a good single-frequency receiver in
    /// the open: about 2 m horizontally
    ///
    struct Errors
    {
        real_t horizontal_noise{0.8}; ///< east and north, each [m]
        real_t vertical_noise{1.5};   ///< [m]
        real_t horizontal_drift{1.5}; ///< east and north, each [m]
        real_t vertical_drift{3.0};   ///< [m]
        real_t drift_time{60.0};      ///< the time constant of the drift [s]
        real_t velocity_noise{0.05};  ///< east, north and up, each [m/s]
        real_t latency{0.1};          ///< from the measurement to the fix [s]
        uint_t seed{42};

        ///
        /// @brief Read the keys of the members, all optional
        ///
        void read(const nlohmann::json &j);
    };

    ///
    /// @param origin Where the simulation's east, north and up start
    /// @param update_rate Fixes a second [1/s]
    ///
    explicit SIM_GPSBackend(const geometry::Geodetic &origin = geometry::Geodetic{51.4779, -0.0015,
                                                                                  45.0},
                            real_t update_rate = 5.0);

    const geometry::LocalTangentPlane &plane() const noexcept { return plane_; }

    real_t update_rate() const noexcept { return 1.0 / sampling_period(); }

    ///
    /// @brief Set the errors, and start the noise and the drift again from their seed. Throws
    /// std::invalid_argument for a negative error, or a drift time that is not positive
    ///
    void set_errors(const Errors &errors);
    const Errors &errors() const noexcept { return errors_; }

    /// No valid fix while in an outage
    void set_outage(bool outage) noexcept { outage_ = outage; }
    bool is_in_outage() const noexcept { return outage_; }

    ///
    /// @brief The truth at the time [s]: the position and the velocity east, north and up [m, m/s].
    /// Call it every step of the simulation, with the time increasing
    ///
    void update(real_t time, const Vector &position, const Vector &velocity);

    /// The last fix, as seven values; see GPSBackendBase
    std::vector<real_t> read_values() override { return fix_.values(); }

    std::optional<uint_t> reading_count() const override { return std::nullopt; }

    const GPSFix &fix() const override { return fix_; }

    /// The position of the last fix, east, north and up from the origin [m]
    Vector fix_position() const { return plane_.to_enu(fix_.position); }

    /// The drift now, east, north and up [m]
    const Vector &drift() const noexcept { return drift_; }

    ///
    /// @brief Read `update_rate` [1/s], `origin`, [latitude, longitude, altitude], and the errors,
    /// see Errors::read(), all optional
    ///
    void load(const nlohmann::json &j) override;

  private:
    struct Truth
    {
        real_t time;
        Vector position;
        Vector velocity;
    };

    Truth truth_at_(real_t time) const;

    geometry::LocalTangentPlane plane_;
    Errors errors_;
    std::mt19937 generator_{42};
    std::normal_distribution<real_t> normal_{0.0, 1.0};
    bool outage_{false};
    std::deque<Truth> history_;
    Vector drift_{0.0, 0.0, 0.0};
    bool started_{false};
    real_t next_fix_{0.0};
    GPSFix fix_;
};

} // namespace sensors::backends
} // namespace bitsim

#endif // BITSIM_SENSORS_BACKENDS_SIM_GPS_BACKEND_H
