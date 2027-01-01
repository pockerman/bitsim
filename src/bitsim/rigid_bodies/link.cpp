#include "bitsim/rigid_bodies/link.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/utils/require.h"

#include <cmath>

namespace bitsim
{
namespace rb
{

namespace
{

using utils::require;

void check_inertial(const Inertial &inertial, const std::string &where)
{
    geometry::check_origin(inertial.origin, where);
    require(std::isfinite(inertial.mass) && inertial.mass >= 0.0,
            where + " must have a mass that is not negative");
    require(inertial.inertia.allFinite(), where + " has an inertia that is not finite");
    const real_t tolerance = consts::TOLERANCE * inertial.inertia.cwiseAbs().maxCoeff();
    require((inertial.inertia - inertial.inertia.transpose()).cwiseAbs().maxCoeff() <= tolerance,
            where + " must have a symmetric inertia");
    require(inertial.inertia.diagonal().minCoeff() >= 0.0,
            where + " must have moments of inertia that are not negative");
}

} // namespace

void check_material(const Material &material)
{
    if (material.color)
    {
        require(material.color->allFinite() && material.color->minCoeff() >= 0.0 &&
                    material.color->maxCoeff() <= 1.0,
                "the color of the material '" + material.name + "' must be from 0 to 1");
    }
}

void check_link(const Link &link)
{
    const std::string where = "the link '" + link.name + "'";
    if (link.inertial)
    {
        check_inertial(*link.inertial, where);
    }
    for (const auto &visual : link.visuals)
    {
        geometry::check_origin(visual.origin, where);
        if (visual.material)
        {
            check_material(*visual.material);
        }
    }
    for (const auto &collision : link.collisions)
    {
        geometry::check_origin(collision.origin, where);
    }
}

} // namespace rb
} // namespace bitsim
