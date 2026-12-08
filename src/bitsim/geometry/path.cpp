#include "bitsim/geometry/path.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace bitsim
{
namespace geometry
{

real_t Segment::length() const { return std::hypot(b[0] - a[0], b[1] - a[1]); }

Segment::Point Segment::middle() const { return {0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])}; }

real_t Segment::heading() const { return std::atan2(b[1] - a[1], b[0] - a[0]); }

Segment::Point Segment::closest_point(const Point &p) const
{
    const real_t dx = b[0] - a[0];
    const real_t dy = b[1] - a[1];
    const real_t length2 = dx * dx + dy * dy;
    if (length2 == 0.0)
    {
        return a;
    }
    // how far along the segment, 0 at a and 1 at b
    const real_t s = std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2, 0.0, 1.0);
    return {a[0] + s * dx, a[1] + s * dy};
}

real_t Segment::distance(const Point &p) const
{
    const real_t dx = b[0] - a[0];
    const real_t dy = b[1] - a[1];
    const real_t length2 = dx * dx + dy * dy;
    if (length2 == 0.0)
    {
        return std::hypot(p[0] - a[0], p[1] - a[1]);
    }
    const real_t s = std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2, 0.0, 1.0);
    return std::hypot(p[0] - a[0] - s * dx, p[1] - a[1] - s * dy);
}

Path::Nearest Path::nearest(const Point &p) const
{
    if (segments_.empty())
    {
        throw std::logic_error("Path::nearest: the path has no segments");
    }
    Nearest best{0, segments_.front().distance(p)};
    for (uint_t i = 1; i < segments_.size(); ++i)
    {
        const real_t d = segments_[i].distance(p);
        if (d < best.distance)
        {
            best = {i, d};
        }
    }
    return best;
}

real_t Path::distance(const Point &p) const
{
    return segments_.empty() ? std::numeric_limits<real_t>::infinity() : nearest(p).distance;
}

real_t Path::length() const
{
    real_t total = 0.0;
    for (const auto &segment : segments_)
    {
        total += segment.length();
    }
    return total;
}

} // namespace geometry
} // namespace bitsim
