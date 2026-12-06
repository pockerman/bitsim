#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/sensors/backends/chrono_lidar_backend.h"
#include "bitsim/sensors/backends/chrono_ray_cast.h"
#include "bitsim/utils/std_map_utils.h"

#include <chrono/assets/ChVisualShapeCylinder.h>
#include <chrono/collision/ChCollisionSystem.h>

#ifdef BITSIM_LOG
#include "bitsim/utils/logger.h"
#endif

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace sensors::backends
{

const std::string CHRONO_LidarBackend::BACKEND_TYPE = "SIMULATION";

void CHRONO_LidarBackend::Errors::read(const nlohmann::json &j)
{
    range_noise = j.value("range_noise", range_noise);
    dropout = j.value("dropout", dropout);
    seed = j.value("seed", seed);
    if (!(range_noise >= 0.0))
    {
        throw std::logic_error("A lidar's range_noise must not be negative");
    }
    if (!(dropout >= 0.0 && dropout <= 1.0))
    {
        throw std::logic_error("A lidar's dropout must be in [0, 1]");
    }
}

CHRONO_LidarBackend::CHRONO_LidarBackend() : LidarBackendBase(CHRONO_LidarBackend::BACKEND_TYPE) {}

CHRONO_LidarBackend::CHRONO_LidarBackend(chrono::ChSystem &sys,
                                         std::shared_ptr<chrono::ChBody> body)
    : LidarBackendBase(CHRONO_LidarBackend::BACKEND_TYPE), sys_ptr_(&sys)
{
    this->set_chrono_body(body);
}

void CHRONO_LidarBackend::load(const nlohmann::json &j)
{
    LidarBackendBase::load(j);
    Errors errors = errors_;
    errors.read(j);
    set_errors(errors);

#ifdef BITSIM_LOG
    BITSIM_LOG_INFO << "Loaded sensor backend: CHRONO_LidarBackend";
#endif
}

void CHRONO_LidarBackend::set_errors(const Errors &errors)
{
    errors_ = errors;
    generator_.seed(errors_.seed);
}

std::vector<real_t> CHRONO_LidarBackend::read_values()
{
    if (!body_)
    {
        throw std::logic_error("CHRONO_LidarBackend has no body: call set_chrono_body()");
    }

    chrono::ChSystem *system = sys_ptr_ ? sys_ptr_ : body_->GetSystem();
    if (system == nullptr)
    {
        throw std::logic_error("The body of the CHRONO_LidarBackend is in no system");
    }

    // Chrono takes the bodies into its collision system at its first step. Before it, as at the
    // start of a run, every ray would miss, and a miss means free space to a mapper: report no
    // return at all instead
    if (system->GetNumSteps() == 0)
    {
        return std::vector<real_t>(n_beams(), 0.0);
    }

    std::vector<real_t> ranges(n_beams(), max_range());
    auto collision_sys = system->GetCollisionSystem();
    if (collision_sys == nullptr)
    {
#ifdef BITSIM_LOG
        BITSIM_LOG_WARN << "The Chrono system has no collision system: the lidar sees nothing";
#endif
        return ranges;
    }

    const auto &frame = body_->GetFrameRefToAbs();
    const auto &p = position();
    const chrono::ChVector3d start =
        frame.TransformPointLocalToParent(chrono::ChVector3d(p[0], p[1], p[2]));

    std::normal_distribution<real_t> noise(0.0, errors_.range_noise);
    std::uniform_real_distribution<real_t> uniform(0.0, 1.0);
    for (uint_t i = 0; i < n_beams(); ++i)
    {
        const real_t a = angle(i);
        const chrono::ChVector3d dir = frame.TransformDirectionLocalToParent(
            chrono::ChVector3d(std::cos(a), std::sin(a), 0.0));
        const auto hit =
            chrono_ray_cast(*collision_sys, start, dir.GetNormalized(), max_range(), body_.get());

        // Draw the same numbers for every beam, hit or not, so that what one beam sees does not
        // change the noise of the others
        const real_t error = errors_.range_noise > 0.0 ? noise(generator_) : 0.0;
        const bool lost = errors_.dropout > 0.0 && uniform(generator_) < errors_.dropout;

        if (!hit.hit)
        {
            ranges[i] = max_range();
            continue;
        }
        const real_t range = hit.distance + error;
        if (lost || range < min_range())
        {
            ranges[i] = 0.0;
        }
        else
        {
            ranges[i] = std::min(range, max_range());
        }
    }
    return ranges;
}

void CHRONO_LidarBackend::add_visual_shape(
    const std::unordered_map<std::string, std::any> &shape_properties)
{
    if (!body_)
    {
        throw std::logic_error("CHRONO_LidarBackend has no body: call set_chrono_body()");
    }
    const auto diameter = utils::resolve<float_t>("x_length", shape_properties);
    const auto height = utils::resolve<float_t>("z_length", shape_properties);
    const auto color = utils::resolve<chrono::ChColor>("chrono::ChColor", shape_properties);

    auto shape = chrono_types::make_shared<chrono::ChVisualShapeCylinder>(diameter / 2.0, height);
    shape->SetColor(color);
    const auto &p = position();
    body_->AddVisualShape(shape, chrono::ChFrame<>(chrono::ChVector3d(p[0], p[1], p[2])));
}

} // namespace sensors::backends
} // namespace bitsim

#endif
