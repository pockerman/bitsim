#ifndef BITSIM_SENSORS_BACKENDS_CHRONO_RAY_CAST_H
#define BITSIM_SENSORS_BACKENDS_CHRONO_RAY_CAST_H

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_CHRONO

#include "bitsim/bitsim_types.h"

#include <chrono/collision/ChCollisionSystem.h>
#include <chrono/core/ChVector3.h>
#include <chrono/physics/ChBody.h>

namespace bitsim
{
namespace sensors::backends
{

///
/// @brief What a ray found
///
struct ChronoRayHit
{
    bool hit{false}; ///< false if the ray reached its maximum distance without striking anything
    real_t distance{0.0}; ///< the distance to what it struck, or the maximum distance on a miss [m]
};

///
/// @ingroup bitsim_sensors_backends
/// @brief Cast one ray in a Chrono collision system, as a range sensor sees: from start along the
/// unit vector dir, up to max_distance, ignoring the body the sensor sits on.
///
/// A ray that starts inside the sensor's own body would strike it at once; it goes on from where
/// it leaves the body instead, a few times at most. Only bodies with collision enabled stop rays.
///
/// @param collision_sys The collision system of the Chrono system the rays are cast in
/// @param start Where the ray starts, in the absolute frame [m]
/// @param dir The direction of the ray, a unit vector in the absolute frame
/// @param max_distance How far the ray reaches [m]
/// @param own_body The body the sensor sits on, which the ray passes through; may be null
///
ChronoRayHit chrono_ray_cast(const chrono::ChCollisionSystem &collision_sys,
                             const chrono::ChVector3d &start, const chrono::ChVector3d &dir,
                             real_t max_distance, const chrono::ChBody *own_body);

} // namespace sensors::backends
} // namespace bitsim

#endif
#endif // BITSIM_SENSORS_BACKENDS_CHRONO_RAY_CAST_H
