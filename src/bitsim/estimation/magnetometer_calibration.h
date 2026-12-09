#ifndef BITSIM_ESTIMATION_MAGNETOMETER_CALIBRATION_H
#define BITSIM_ESTIMATION_MAGNETOMETER_CALIBRATION_H

#include "bitsim/bitsim_types.h"

#include <array>
#include <vector>

namespace bitsim
{
namespace estimation
{

///
/// @ingroup bitsim_estimation
/// @brief The heading of a level body from a magnetometer reading along its axes: the angle from
/// magnetic north to the body's x axis, anticlockwise seen from above, \f$\psi =
/// \mathrm{atan2}(-b_y, b_x)\f$, in \f$[-\pi, \pi]\f$ [rad]. Add the declination for the heading
/// from true north
///
real_t magnetic_heading(const std::array<real_t, 3> &field);

///
/// @ingroup bitsim_estimation
/// @brief The heading of a body that is not level, with its roll and pitch [rad], as an
/// accelerometer at rest gives them: the reading is turned back to level, \f$R_y(\theta) R_x(\phi)
/// b\f$, before magnetic_heading()
///
real_t tilt_compensated_heading(const std::array<real_t, 3> &field, real_t roll, real_t pitch);

/**
 * @class MagnetometerCalibration
 * @ingroup bitsim_estimation
 * @brief Finds the hard and soft iron distortions of a magnetometer from its readings, and takes
 * them off.
 *
 * Without distortion the readings of a magnetometer turned every way lie on a sphere centred on
 * zero, of the radius of the Earth's field. Hard iron moves the centre; soft iron stretches the
 * sphere into an ellipsoid. fit() finds the ellipsoid that fits the readings best, by least
 * squares of the quadric
 * \f$ b^T M b + 2 n^T b = 1 \f$: its centre, the hard iron offset c, and its shape A. Then
 * \f$ W (b - c) \f$, with \f$ W = r \sqrt{A} \f$, lies on a sphere of the ellipsoid's mean radius
 * r. Soft iron can only be found up to a rotation; for the usual symmetric soft iron, there is
 * none.
 *
 * A robot that only turns about its vertical axis gives readings on an ellipse, not an
 * ellipsoid, as z stays the same: fit_planar() fits that ellipse, for the heading of a level
 * body, and leaves z as it is less its mean.
 */
class MagnetometerCalibration
{
  public:
    using Vector = std::array<real_t, 3>;

    /// Add a reading [uT]
    void add(const Vector &reading) { readings_.push_back(reading); }

    uint_t n_readings() const noexcept { return static_cast<uint_t>(readings_.size()); }

    /// Forget the readings and the fit
    void clear();

    ///
    /// @brief Fit an ellipsoid to the readings, which have to be spread over many orientations:
    /// nine at least, not all in one plane. False, and no fit, if they do not make an ellipsoid
    ///
    bool fit();

    ///
    /// @brief Fit an ellipse to the readings in x and y, of a body turning about its vertical
    /// axis: five readings at least. False, and no fit, if they do not make an ellipse
    ///
    bool fit_planar();

    bool is_fitted() const noexcept { return fitted_; }

    /// The hard iron offset found [uT]
    const Vector &offset() const noexcept { return offset_; }

    /// W: a reading is corrected to W (b - offset)
    const RealMat3d &correction() const noexcept { return correction_; }

    /// The magnitude of the corrected readings: in x and y alone after fit_planar() [uT]
    real_t radius() const noexcept { return radius_; }

    ///
    /// @brief The reading with the distortions taken off [uT]: as it is, before a fit
    ///
    Vector apply(const Vector &reading) const;

  private:
    std::vector<Vector> readings_;
    bool fitted_{false};
    Vector offset_{0.0, 0.0, 0.0};
    RealMat3d correction_{RealMat3d::Identity()};
    real_t radius_{0.0};
};

} // namespace estimation
} // namespace bitsim

#endif // BITSIM_ESTIMATION_MAGNETOMETER_CALIBRATION_H
