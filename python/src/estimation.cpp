// bitsim.estimation: odometry, heading from a gyro, the EKF of a differential-drive robot and
// EKF-SLAM
#include "common.h"

#include "bitsim/estimation/diff_drive_ekf.h"
#include "bitsim/estimation/diff_drive_odometry.h"
#include "bitsim/estimation/ekf_slam.h"
#include "bitsim/estimation/extended_kalman_filter.h"
#include "bitsim/estimation/gyro_heading.h"

namespace bitsim::python
{
namespace
{
using namespace bitsim::estimation;

/// The Pose structs of the estimators: x, y, yaw, built from keywords and unpacked as a tuple
template <typename Pose> void bind_pose(py::handle scope, const char *name)
{
    py::class_<Pose>(scope, name)
        .def(py::init(
                 [](real_t x, real_t y, real_t yaw) {
                     return Pose{x, y, yaw};
                 }),
             py::arg("x") = 0.0, py::arg("y") = 0.0, py::arg("yaw") = 0.0)
        .def_readwrite("x", &Pose::x)
        .def_readwrite("y", &Pose::y)
        .def_readwrite("yaw", &Pose::yaw)
        .def("__iter__", [](const Pose &p) { return py::iter(py::make_tuple(p.x, p.y, p.yaw)); })
        .def("__repr__",
             [name](const Pose &p)
             {
                 std::ostringstream out;
                 out << name << "(x=" << p.x << ", y=" << p.y << ", yaw=" << p.yaw << ")";
                 return out.str();
             });
}

void bind_odometry(py::module_ &m)
{
    py::class_<DiffDriveOdometry> odo(
        m, "DiffDriveOdometry",
        "Dead reckoning from the wheel angles [rad], optionally with the heading from a gyro");
    bind_pose<DiffDriveOdometry::Pose>(odo, "Pose");
    odo.def(py::init<real_t, real_t>(), py::arg("wheel_radius"), py::arg("axle_length"))
        .def("reset", &DiffDriveOdometry::reset, py::arg("pose"), py::arg("left_angle"),
             py::arg("right_angle"))
        .def("update", py::overload_cast<real_t, real_t>(&DiffDriveOdometry::update),
             py::arg("left_angle"), py::arg("right_angle"))
        .def("update", py::overload_cast<real_t, real_t, real_t>(&DiffDriveOdometry::update),
             py::arg("left_angle"), py::arg("right_angle"), py::arg("heading"))
        .def_property_readonly("pose", &DiffDriveOdometry::pose)
        .def_property_readonly("distance", &DiffDriveOdometry::distance)
        .def_property_readonly("wheel_radius", &DiffDriveOdometry::wheel_radius)
        .def_property_readonly("axle_length", &DiffDriveOdometry::axle_length);

    py::class_<GyroHeading>(m, "GyroHeading",
                            "Heading from a z gyro: the bias is the mean rate while standing "
                            "still for the calibration time, then the rate minus the bias is "
                            "integrated")
        .def(py::init<real_t, real_t>(), py::arg("start_heading"),
             py::arg("calibration_time") = 1.0)
        .def("update", &GyroHeading::update, py::arg("gyro_z"), py::arg("dt"))
        .def_property_readonly("is_calibrating", &GyroHeading::is_calibrating)
        .def_property_readonly("heading", &GyroHeading::heading)
        .def_property_readonly("bias", &GyroHeading::bias);
}

void bind_ekfs(py::module_ &m)
{
    py::class_<EKFUpdateResult>(m, "EKFUpdateResult")
        .def_readonly("accepted", &EKFUpdateResult::accepted)
        .def_readonly("mahalanobis", &EKFUpdateResult::mahalanobis)
        .def_readonly("innovation", &EKFUpdateResult::innovation);

    py::class_<Box2d>(m, "Box2d")
        .def(py::init(
                 [](real_t x_min, real_t y_min, real_t x_max, real_t y_max) {
                     return Box2d{x_min, y_min, x_max, y_max};
                 }),
             py::arg("x_min"), py::arg("y_min"), py::arg("x_max"), py::arg("y_max"))
        .def_readwrite("x_min", &Box2d::x_min)
        .def_readwrite("y_min", &Box2d::y_min)
        .def_readwrite("x_max", &Box2d::x_max)
        .def_readwrite("y_max", &Box2d::y_max);

    py::class_<DiffDriveMap>(m, "DiffDriveMap",
                             "What the robot knows of its world: the line of the track on the "
                             "floor and the boxes around it")
        .def(py::init<const trajectory::RoundedRectangle &, std::vector<Box2d>>(), py::arg("track"),
             py::arg("obstacles") = std::vector<Box2d>{})
        .def_property_readonly("track", &DiffDriveMap::track)
        .def_property_readonly("obstacles", &DiffDriveMap::obstacles)
        .def("ray_cast", &DiffDriveMap::ray_cast, py::arg("x"), py::arg("y"), py::arg("angle"),
             py::arg("max_range"));

    py::class_<DiffDriveEKF> ekf(
        m, "DiffDriveEKF",
        "EKF of x, y, yaw and the gyro bias: predicts with the distance from the wheels and the "
        "gyro, corrects with the line under the robot and with range sensors on the map");
    py::class_<DiffDriveEKF::Parameters>(ekf, "Parameters")
        .def(py::init<>())
        .def_readwrite("distance_noise", &DiffDriveEKF::Parameters::distance_noise)
        .def_readwrite("gyro_noise", &DiffDriveEKF::Parameters::gyro_noise)
        .def_readwrite("bias_walk", &DiffDriveEKF::Parameters::bias_walk)
        .def_readwrite("line_noise", &DiffDriveEKF::Parameters::line_noise)
        .def_readwrite("range_noise", &DiffDriveEKF::Parameters::range_noise)
        .def_readwrite("gate", &DiffDriveEKF::Parameters::gate);
    bind_pose<DiffDriveEKF::Pose>(ekf, "Pose");
    py::class_<DiffDriveEKF::RangeSensor>(ekf, "RangeSensor")
        .def(py::init<>())
        .def_readwrite("x", &DiffDriveEKF::RangeSensor::x)
        .def_readwrite("y", &DiffDriveEKF::RangeSensor::y)
        .def_readwrite("yaw", &DiffDriveEKF::RangeSensor::yaw)
        .def_readwrite("beam_angle", &DiffDriveEKF::RangeSensor::beam_angle)
        .def_readwrite("n_rays", &DiffDriveEKF::RangeSensor::n_rays)
        .def_readwrite("min_range", &DiffDriveEKF::RangeSensor::min_range)
        .def_readwrite("max_range", &DiffDriveEKF::RangeSensor::max_range);
    ekf.def(py::init<const DiffDriveMap &, const DiffDriveEKF::Pose &,
                     const DiffDriveEKF::Parameters &, const std::array<real_t, 3> &>(),
            py::arg("map"), py::arg("start"), py::arg("parameters") = DiffDriveEKF::Parameters(),
            py::arg("start_sigma") = std::array<real_t, 3>{0.02, 0.02, 0.005})
        .def("predict", &DiffDriveEKF::predict, py::arg("distance"), py::arg("gyro_z"),
             py::arg("dt"))
        .def("update_line", &DiffDriveEKF::update_line, py::arg("points"), py::arg("sigma"),
             "Correct with the points of the line seen under the robot, in its frame")
        .def("update_range", &DiffDriveEKF::update_range, py::arg("sensor"), py::arg("measured"))
        .def("predicted_range", &DiffDriveEKF::predicted_range, py::arg("sensor"), py::arg("pose"))
        .def_property_readonly("pose", &DiffDriveEKF::pose)
        .def_property_readonly("gyro_bias", &DiffDriveEKF::gyro_bias)
        .def_property_readonly("covariance", &DiffDriveEKF::covariance)
        .def_property_readonly("parameters", &DiffDriveEKF::parameters);

    py::class_<EKFSlam> slam(m, "EKFSlam",
                             "EKF-SLAM with point landmarks seen by range and bearing, with "
                             "known or unknown correspondences");
    py::class_<EKFSlam::Parameters>(slam, "Parameters")
        .def(py::init<>())
        .def_readwrite("distance_noise", &EKFSlam::Parameters::distance_noise)
        .def_readwrite("turn_noise", &EKFSlam::Parameters::turn_noise)
        .def_readwrite("turn_drift", &EKFSlam::Parameters::turn_drift)
        .def_readwrite("range_noise", &EKFSlam::Parameters::range_noise)
        .def_readwrite("bearing_noise", &EKFSlam::Parameters::bearing_noise)
        .def_readwrite("gate", &EKFSlam::Parameters::gate);
    bind_pose<EKFSlam::Pose>(slam, "Pose");
    py::class_<EKFSlam::Observation>(slam, "Observation")
        .def(py::init(
                 [](uint_t id, real_t range, real_t bearing) {
                     return EKFSlam::Observation{id, range, bearing};
                 }),
             py::arg("id"), py::arg("range"), py::arg("bearing"))
        .def_readwrite("id", &EKFSlam::Observation::id)
        .def_readwrite("range", &EKFSlam::Observation::range)
        .def_readwrite("bearing", &EKFSlam::Observation::bearing);
    py::class_<EKFSlam::Sighting>(slam, "Sighting")
        .def(py::init(
                 [](real_t range, real_t bearing) {
                     return EKFSlam::Sighting{range, bearing};
                 }),
             py::arg("range"), py::arg("bearing"))
        .def_readwrite("range", &EKFSlam::Sighting::range)
        .def_readwrite("bearing", &EKFSlam::Sighting::bearing);
    py::class_<EKFSlam::Association>(slam, "Association")
        .def(py::init<>())
        .def_readwrite("match_gate", &EKFSlam::Association::match_gate)
        .def_readwrite("new_gate", &EKFSlam::Association::new_gate);
    py::class_<EKFSlam::AssociationResult> association(slam, "AssociationResult");
    py::enum_<EKFSlam::AssociationResult::Kind>(association, "Kind")
        .value("matched", EKFSlam::AssociationResult::Kind::matched)
        .value("added", EKFSlam::AssociationResult::Kind::added)
        .value("discarded", EKFSlam::AssociationResult::Kind::discarded);
    association.def_readonly("kinds", &EKFSlam::AssociationResult::kinds)
        .def_readonly("ids", &EKFSlam::AssociationResult::ids)
        .def_readonly("n_matched", &EKFSlam::AssociationResult::n_matched)
        .def_readonly("n_added", &EKFSlam::AssociationResult::n_added)
        .def_readonly("n_discarded", &EKFSlam::AssociationResult::n_discarded);
    slam.def(py::init<const EKFSlam::Pose &, const EKFSlam::Parameters &>(), py::arg("start"),
             py::arg("parameters") = EKFSlam::Parameters())
        .def("predict", &EKFSlam::predict, py::arg("distance"), py::arg("turn"))
        .def("update", &EKFSlam::update, py::arg("sightings"),
             "Landmarks with known ids; returns how many were used")
        .def(
            "update_unknown",
            py::overload_cast<const std::vector<EKFSlam::Sighting> &, const EKFSlam::Association &>(
                &EKFSlam::update_unknown),
            py::arg("sightings"), py::arg("association") = EKFSlam::Association(),
            "Landmarks without ids, associated by Mahalanobis distance")
        .def("mahalanobis", &EKFSlam::mahalanobis, py::arg("id"), py::arg("sighting"))
        .def_property_readonly("pose", &EKFSlam::pose)
        .def_property_readonly("pose_covariance", &EKFSlam::pose_covariance)
        .def_property_readonly("n_landmarks", &EKFSlam::n_landmarks)
        .def("has_landmark", &EKFSlam::has_landmark, py::arg("id"))
        .def_property_readonly("landmark_ids", &EKFSlam::landmark_ids)
        .def("landmark", &EKFSlam::landmark, py::arg("id"))
        .def("landmark_covariance", &EKFSlam::landmark_covariance, py::arg("id"))
        .def_property_readonly("covariance", &EKFSlam::covariance)
        .def_property_readonly("n_rejected", &EKFSlam::n_rejected)
        .def_property_readonly("parameters", &EKFSlam::parameters);
}

} // namespace

void bind_estimation(py::module_ m)
{
    bind_odometry(m);
    bind_ekfs(m);
}

} // namespace bitsim::python
