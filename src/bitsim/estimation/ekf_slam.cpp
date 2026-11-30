#include "bitsim/estimation/ekf_slam.h"
#include "bitsim/maths/math_utils.h"

#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace estimation
{

using maths::wrap_angle;

// ---------------------------------------------------------------------------
// The state
// ---------------------------------------------------------------------------

real_t SlamState::get(const std::string &name) const
{
    if (name == "x")
    {
        return v_[0];
    }
    if (name == "y")
    {
        return v_[1];
    }
    if (name == "yaw")
    {
        return v_[2];
    }
    throw std::invalid_argument("SlamState has no " + name);
}

void SlamState::append(real_t x, real_t y)
{
    const index_t n = v_.size();
    v_.conservativeResize(n + 2);
    v_[n] = x;
    v_[n + 1] = y;
}

// ---------------------------------------------------------------------------
// The motion model
// ---------------------------------------------------------------------------

SlamMotionModel::state_type &SlamMotionModel::evaluate(const Input &u)
{
    const index_t n = state_.size();
    const real_t yaw = state_[2];
    const real_t mid = yaw + 0.5 * u.turn;
    const real_t c = std::cos(mid);
    const real_t s = std::sin(mid);

    // only the pose moves: F is the identity but for the pose's own rows
    F_ = matrix_type::Identity(n, n);
    F_(0, 2) = -u.distance * s;
    F_(1, 2) = u.distance * c;

    L_ = matrix_type::Zero(n, 2);
    L_(0, 0) = c;
    L_(1, 0) = s;
    L_(0, 1) = -0.5 * u.distance * s;
    L_(1, 1) = 0.5 * u.distance * c;
    L_(2, 1) = 1.0;

    state_[0] += u.distance * c;
    state_[1] += u.distance * s;
    state_[2] = wrap_angle(yaw + u.turn);
    return state_;
}

const SlamMotionModel::matrix_type &SlamMotionModel::get_matrix(const std::string &name) const
{
    if (name == "F")
    {
        return F_;
    }
    if (name == "L")
    {
        return L_;
    }
    throw std::invalid_argument("SlamMotionModel has no matrix " + name);
}

// ---------------------------------------------------------------------------
// The observation model: the range and bearing of one landmark
// ---------------------------------------------------------------------------

namespace
{
class RangeBearing
{
  public:
    explicit RangeBearing(index_t offset) : k_(offset) {}

    DynVec<real_t> evaluate(const DynVec<real_t> &x) const
    {
        const real_t dx = x[k_] - x[0];
        const real_t dy = x[k_ + 1] - x[1];
        const real_t q = dx * dx + dy * dy;
        const real_t r = std::sqrt(q);

        H_ = DynMat<real_t>::Zero(2, x.size());
        H_(0, 0) = -dx / r;
        H_(0, 1) = -dy / r;
        H_(0, k_) = dx / r;
        H_(0, k_ + 1) = dy / r;
        H_(1, 0) = dy / q;
        H_(1, 1) = -dx / q;
        H_(1, 2) = -1.0;
        H_(1, k_) = -dy / q;
        H_(1, k_ + 1) = dx / q;

        DynVec<real_t> z(2);
        z[0] = r;
        z[1] = wrap_angle(std::atan2(dy, dx) - x[2]);
        return z;
    }

    // the bearing's difference is wrapped, so that 179 and -179 degrees are 2 apart
    DynVec<real_t> residual(const DynVec<real_t> &z, const DynVec<real_t> &zpred) const
    {
        DynVec<real_t> nu(2);
        nu[0] = z[0] - zpred[0];
        nu[1] = wrap_angle(z[1] - zpred[1]);
        return nu;
    }

    const DynMat<real_t> &get_matrix(const std::string &name) const
    {
        if (name != "H")
        {
            throw std::invalid_argument("The range-bearing model has no matrix " + name);
        }
        return H_;
    }

  private:
    index_t k_;
    mutable DynMat<real_t> H_;
};
} // namespace

// ---------------------------------------------------------------------------
// The filter
// ---------------------------------------------------------------------------

EKFSlam::EKFSlam(const Pose &start, const Parameters &parameters) : p_(parameters), ekf_(model_)
{
    if (p_.range_noise <= 0.0 || p_.bearing_noise <= 0.0)
    {
        throw std::invalid_argument("EKFSlam: the sightings' noises must be positive");
    }
    auto &state = model_.get_state();
    state[0] = start.x;
    state[1] = start.y;
    state[2] = wrap_angle(start.yaw);
    // the start is the origin of the map: it is known exactly
    ekf_.set_matrix("P", DynMat<real_t>::Zero(3, 3));
}

void EKFSlam::predict(real_t distance, real_t turn)
{
    // the noise grows with the square root of the distance driven and of the angle turned
    DynMat<real_t> Q = DynMat<real_t>::Zero(2, 2);
    Q(0, 0) = p_.distance_noise * p_.distance_noise * std::abs(distance);
    Q(1, 1) = p_.turn_noise * p_.turn_noise * std::abs(turn) +
              p_.turn_drift * p_.turn_drift * std::abs(distance);
    ekf_.predict({distance, turn}, Q);
}

uint_t EKFSlam::update(const std::vector<Observation> &sightings)
{
    DynMat<real_t> R = DynMat<real_t>::Zero(2, 2);
    R(0, 0) = p_.range_noise * p_.range_noise;
    R(1, 1) = p_.bearing_noise * p_.bearing_noise;

    uint_t used = 0;
    for (const auto &s : sightings)
    {
        if (!has_landmark(s.id))
        {
            add_landmark_(s);
            ++used;
            continue;
        }
        DynVec<real_t> z(2);
        z[0] = s.range;
        z[1] = wrap_angle(s.bearing);
        const auto result = ekf_.update(RangeBearing(offset_(s.id)), z, R, p_.gate);
        auto &state = model_.get_state();
        state[2] = wrap_angle(state[2]);
        if (result.accepted)
        {
            ++used;
        }
        else
        {
            ++n_rejected_;
        }
    }
    return used;
}

void EKFSlam::add_landmark_(const Observation &s)
{
    auto &state = model_.get_state();
    const real_t x = state[0];
    const real_t y = state[1];
    const real_t a = state[2] + s.bearing;
    const real_t c = std::cos(a);
    const real_t sn = std::sin(a);

    // where the sighting puts the landmark, and how that depends on the pose and the sighting
    DynMat<real_t> Gx = DynMat<real_t>::Zero(2, 3);
    Gx(0, 0) = 1.0;
    Gx(0, 2) = -s.range * sn;
    Gx(1, 1) = 1.0;
    Gx(1, 2) = s.range * c;
    DynMat<real_t> Gz(2, 2);
    Gz << c, -s.range * sn, sn, s.range * c;
    DynMat<real_t> R = DynMat<real_t>::Zero(2, 2);
    R(0, 0) = p_.range_noise * p_.range_noise;
    R(1, 1) = p_.bearing_noise * p_.bearing_noise;

    const DynMat<real_t> &P = ekf_["P"];
    const index_t n = P.rows();
    DynMat<real_t> grown = DynMat<real_t>::Zero(n + 2, n + 2);
    grown.topLeftCorner(n, n) = P;
    // the new landmark is correlated with everything the robot's pose is correlated with
    const DynMat<real_t> cross = Gx * P.topRows(3); // 2 x n
    grown.block(n, 0, 2, n) = cross;
    grown.block(0, n, n, 2) = cross.transpose();
    grown.block(n, n, 2, 2) = Gx * P.topLeftCorner(3, 3) * Gx.transpose() + Gz * R * Gz.transpose();

    state.append(x + s.range * c, y + s.range * sn);
    ekf_.set_matrix("P", grown);
    index_[s.id] = n;
    order_.push_back(s.id);
}

index_t EKFSlam::offset_(uint_t id) const
{
    const auto itr = index_.find(id);
    if (itr == index_.end())
    {
        throw std::out_of_range("EKFSlam: no landmark " + std::to_string(id));
    }
    return itr->second;
}

EKFSlam::Pose EKFSlam::pose() const
{
    const auto &state = model_.get_state();
    return {state[0], state[1], state[2]};
}

DynMat<real_t> EKFSlam::pose_covariance() const { return ekf_["P"].topLeftCorner(3, 3); }

std::array<real_t, 2> EKFSlam::landmark(uint_t id) const
{
    const index_t k = offset_(id);
    const auto &state = model_.get_state();
    return {state[k], state[k + 1]};
}

DynMat<real_t> EKFSlam::landmark_covariance(uint_t id) const
{
    const index_t k = offset_(id);
    return ekf_["P"].block(k, k, 2, 2);
}

} // namespace estimation
} // namespace bitsim
