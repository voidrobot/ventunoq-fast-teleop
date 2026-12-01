#include "teleop_detection/hand_pose_backend.hpp"

#include <cmath>
#include <stdexcept>

namespace teleop_detection
{

namespace
{
void validate_camera_params(const CameraParams & cam, const char * label)
{
  if (cam.K.rows != 3 || cam.K.cols != 3 || cam.K.type() != CV_64F ||
    cam.R.rows != 3 || cam.R.cols != 3 || cam.R.type() != CV_64F ||
    cam.t.rows != 3 || cam.t.cols != 1 || cam.t.type() != CV_64F ||
    cam.rvec.rows != 3 || cam.rvec.cols != 1 || cam.rvec.type() != CV_64F ||
    cam.P.rows != 3 || cam.P.cols != 4 || cam.P.type() != CV_64F)
  {
    throw std::invalid_argument(std::string("Invalid CameraParams matrix shape/type for ") + label);
  }
  const double det_k = cv::determinant(cam.K);
  if (!std::isfinite(det_k) || std::abs(det_k) < 1e-12) {
    throw std::invalid_argument(std::string("Singular CameraParams K matrix for ") + label);
  }
}
}  // namespace

StereoCalibration build_stereo_calibration(
  const CameraParams & left,
  const CameraParams & right)
{
  validate_camera_params(left, "left");
  validate_camera_params(right, "right");

  StereoCalibration cal;
  cal.left = left;
  cal.right = right;
  cv::Mat c_l = -left.R.t() * left.t;
  cv::Mat c_r = -right.R.t() * right.t;
  cal.baseline_m = cv::norm(c_r - c_l);

  cv::Mat R_rel = right.R * left.R.t();
  cv::Mat t_rel = right.t - R_rel * left.t;
  const double tx = t_rel.at<double>(0, 0);
  const double ty = t_rel.at<double>(1, 0);
  const double tz = t_rel.at<double>(2, 0);
  cv::Mat tx_skew = (cv::Mat_<double>(3, 3) <<
    0.0, -tz, ty,
    tz, 0.0, -tx,
    -ty, tx, 0.0);
  cv::Mat E = tx_skew * R_rel;
  cal.F = right.K.inv().t() * E * left.K.inv();
  return cal;
}

}  // namespace teleop_detection
