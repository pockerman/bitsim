#include "bitsim/sensors/backends/chrono_ray_cast.h"

#ifdef BITSIM_CHRONO

namespace bitsim
{
namespace sensors::backends
{

namespace
{
// How far past a hit on the sensor's own body the ray starts again [m]
const real_t SELF_HIT_STEP = 1.0e-4;

// The ray gives up after passing through the sensor's own body this often
const uint_t MAX_SELF_HITS = 4;
} // namespace

ChronoRayHit chrono_ray_cast(const chrono::ChCollisionSystem &collision_sys,
                             const chrono::ChVector3d &start, const chrono::ChVector3d &dir,
                             real_t max_distance, const chrono::ChBody *own_body)
{
    const chrono::ChVector3d end = start + dir * max_distance;
    chrono::ChVector3d from = start;
    for (uint_t i = 0; i <= MAX_SELF_HITS; ++i)
    {
        chrono::ChCollisionSystem::ChRayhitResult hit;
        if (!collision_sys.RayHit(from, end, hit))
        {
            return {false, max_distance};
        }

        const bool on_own_body =
            own_body != nullptr && hit.hitModel &&
            hit.hitModel->GetContactable() == static_cast<const chrono::ChContactable *>(own_body);
        if (!on_own_body)
        {
            return {true, (hit.abs_hitPoint - start).Length()};
        }

        // The ray starts inside the sensor's own body: go on from where it leaves it
        from = hit.abs_hitPoint + dir * SELF_HIT_STEP;
    }
    return {false, max_distance};
}

} // namespace sensors::backends
} // namespace bitsim

#endif
