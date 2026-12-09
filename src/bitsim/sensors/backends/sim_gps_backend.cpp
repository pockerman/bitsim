#include "bitsim/sensors/backends/sim_gps_backend.h"

#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

namespace
{
void read_if_present(const nlohmann::json &j, const std::string &key, real_t &value)
{
    if (j.contains(key))
    {
        value = j.at(key).get<real_t>();
    }
}
} // namespace

const std::string SIM_GPSBackend::BACKEND_TYPE = "SIMULATION";

void SIM_GPSBackend::Errors::read(const nlohmann::json &j)
{
    read_if_present(j, "horizontal_noise", horizontal_noise);
    read_if_present(j, "vertical_noise", vertical_noise);
    read_if_present(j, "horizontal_drift", horizontal_drift);
    read_if_present(j, "vertical_drift", vertical_drift);
    read_if_present(j, "drift_time", drift_time);
    read_if_present(j, "velocity_noise", velocity_noise);
    read_if_present(j, "latency", latency);
    if (j.contains("seed"))
    {
        seed = j.at("seed").get<uint_t>();
    }
}

SIM_GPSBackend::SIM_GPSBackend(const geometry::Geodetic &origin, real_t update_rate)
    : GPSBackendBase(BACKEND_TYPE), plane_(origin)
{
    if (!(update_rate > 0.0))
    {
        throw std::invalid_argument("SIM_GPSBackend: the update rate must be positive");
    }
    set_sampling_period(1.0 / update_rate);
    set_errors(Errors());
}

void SIM_GPSBackend::set_errors(const Errors &errors)
{
    if (errors.horizontal_noise < 0.0 || errors.vertical_noise < 0.0 ||
        errors.horizontal_drift < 0.0 || errors.vertical_drift < 0.0 ||
        errors.velocity_noise < 0.0 || errors.latency < 0.0 || !(errors.drift_time > 0.0))
    {
        throw std::invalid_argument("SIM_GPSBackend: the errors must not be negative, and the "
                                    "drift time must be positive");
    }
    errors_ = errors;
    generator_.seed(static_cast<std::mt19937::result_type>(errors_.seed));
    normal_.reset();
    // the drift starts where it would be after a long time: anywhere in its spread
    const Vector sigma{errors_.horizontal_drift, errors_.horizontal_drift, errors_.vertical_drift};
    for (int i = 0; i < 3; ++i)
    {
        drift_[i] = sigma[i] * normal_(generator_);
    }
    history_.clear();
    started_ = false;
    fix_ = GPSFix();
}

SIM_GPSBackend::Truth SIM_GPSBackend::truth_at_(real_t time) const
{
    if (time <= history_.front().time)
    {
        return history_.front();
    }
    if (time >= history_.back().time)
    {
        return history_.back();
    }
    for (std::size_t i = 1; i < history_.size(); ++i)
    {
        const Truth &b = history_[i];
        if (b.time >= time)
        {
            const Truth &a = history_[i - 1];
            const real_t t = b.time > a.time ? (time - a.time) / (b.time - a.time) : 1.0;
            Truth truth{time, {}, {}};
            for (int k = 0; k < 3; ++k)
            {
                truth.position[k] = a.position[k] + t * (b.position[k] - a.position[k]);
                truth.velocity[k] = a.velocity[k] + t * (b.velocity[k] - a.velocity[k]);
            }
            return truth;
        }
    }
    return history_.back();
}

void SIM_GPSBackend::update(real_t time, const Vector &position, const Vector &velocity)
{
    const auto &e = errors_;
    if (started_)
    {
        const real_t dt = time - history_.back().time;
        if (dt < 0.0)
        {
            throw std::invalid_argument("SIM_GPSBackend::update: the time went back");
        }
        // the exact step of a first-order Gauss-Markov process, so its spread stays the same
        // whatever the step
        const real_t a = std::exp(-dt / e.drift_time);
        const real_t q = std::sqrt(1.0 - a * a);
        const Vector sigma{e.horizontal_drift, e.horizontal_drift, e.vertical_drift};
        for (int i = 0; i < 3; ++i)
        {
            drift_[i] = a * drift_[i] + sigma[i] * q * normal_(generator_);
        }
    }
    history_.push_back({time, position, velocity});
    // enough of the past to measure the latency back
    while (history_.size() > 2 && history_[1].time < time - e.latency - 1.0)
    {
        history_.pop_front();
    }
    if (!started_)
    {
        started_ = true;
        next_fix_ = time + e.latency; // the first fix measures where the receiver started
    }

    const real_t period = sampling_period();
    while (time >= next_fix_ - 1.0e-9)
    {
        const Truth truth = truth_at_(next_fix_ - e.latency);
        // the noise is drawn in an outage too, so an outage leaves the rest of the run as it was
        Vector measured;
        const Vector noise_sigma{e.horizontal_noise, e.horizontal_noise, e.vertical_noise};
        for (int i = 0; i < 3; ++i)
        {
            measured[i] = truth.position[i] + drift_[i] + noise_sigma[i] * normal_(generator_);
        }
        Vector speed;
        for (int i = 0; i < 3; ++i)
        {
            speed[i] = truth.velocity[i] + e.velocity_noise * normal_(generator_);
        }
        fix_.time = truth.time;
        fix_.valid = !outage_;
        if (fix_.valid)
        {
            fix_.position = plane_.to_geodetic(measured);
            fix_.velocity = speed;
        }
        next_fix_ += period;
    }
}

void SIM_GPSBackend::load(const nlohmann::json &j)
{
    if (j.contains("update_rate"))
    {
        const auto rate = j.at("update_rate").get<real_t>();
        if (!(rate > 0.0))
        {
            throw std::logic_error("A GPS receiver needs a positive update_rate");
        }
        set_sampling_period(1.0 / rate);
    }
    if (j.contains("origin"))
    {
        const auto &o = j.at("origin");
        plane_ = geometry::LocalTangentPlane(
            {o.at(0).get<real_t>(), o.at(1).get<real_t>(), o.at(2).get<real_t>()});
    }
    Errors errors = errors_;
    errors.read(j);
    set_errors(errors);
}

} // namespace sensors::backends
} // namespace bitsim
