#include "bitsim/sensors/backends/sim_magnetometer_backend.h"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace sensors::backends
{

namespace
{
using Vector = SIM_MagnetometerBackend::Vector;

Vector read_vector(const nlohmann::json &j)
{
    return {j.at(0).get<real_t>(), j.at(1).get<real_t>(), j.at(2).get<real_t>()};
}
} // namespace

const std::string SIM_MagnetometerBackend::BACKEND_TYPE = "SIMULATION";

void SIM_MagnetometerBackend::Errors::read(const nlohmann::json &j)
{
    if (j.contains("soft_iron"))
    {
        const auto &rows = j.at("soft_iron");
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                soft_iron(r, c) = rows.at(r).at(c).get<real_t>();
            }
        }
    }
    if (j.contains("hard_iron"))
    {
        hard_iron = read_vector(j.at("hard_iron"));
    }
    if (j.contains("noise"))
    {
        noise = j.at("noise").get<real_t>();
    }
    if (j.contains("resolution"))
    {
        resolution = j.at("resolution").get<real_t>();
    }
    if (j.contains("seed"))
    {
        seed = j.at("seed").get<uint_t>();
    }
}

SIM_MagnetometerBackend::SIM_MagnetometerBackend(const Vector &earth_field)
    : MagnetometerBackendBase(BACKEND_TYPE), earth_field_(earth_field)
{
}

void SIM_MagnetometerBackend::set_errors(const Errors &errors)
{
    if (errors.noise < 0.0 || errors.resolution < 0.0)
    {
        throw std::invalid_argument("SIM_MagnetometerBackend: the noise and the resolution must "
                                    "not be negative");
    }
    errors_ = errors;
    generator_.seed(static_cast<std::mt19937::result_type>(errors_.seed));
}

SIM_MagnetometerBackend::Rotation SIM_MagnetometerBackend::current_orientation_() const
{
    return source_ ? source_() : orientation_;
}

Vector SIM_MagnetometerBackend::true_field() const
{
    const Eigen::Vector3d world(earth_field_[0], earth_field_[1], earth_field_[2]);
    const Eigen::Vector3d body = current_orientation_().transpose() * world;
    return {body[0], body[1], body[2]};
}

std::vector<real_t> SIM_MagnetometerBackend::read_values()
{
    const Vector b = true_field();
    const Eigen::Vector3d distorted = errors_.soft_iron * Eigen::Vector3d(b[0], b[1], b[2]);
    std::normal_distribution<real_t> noise(0.0, 1.0);
    std::vector<real_t> values(3);
    for (int i = 0; i < 3; ++i)
    {
        real_t v = distorted[i] + errors_.hard_iron[i] + disturbance_[i];
        if (errors_.noise > 0.0)
        {
            v += errors_.noise * noise(generator_);
        }
        if (errors_.resolution > 0.0)
        {
            v = std::round(v / errors_.resolution) * errors_.resolution;
        }
        values[i] = v;
    }
    return values;
}

void SIM_MagnetometerBackend::load(const nlohmann::json &j)
{
    MagnetometerBackendBase::load(j);
    if (j.contains("earth_field"))
    {
        earth_field_ = read_vector(j.at("earth_field"));
    }
    Errors errors = errors_;
    errors.read(j);
    set_errors(errors);
}

} // namespace sensors::backends
} // namespace bitsim
