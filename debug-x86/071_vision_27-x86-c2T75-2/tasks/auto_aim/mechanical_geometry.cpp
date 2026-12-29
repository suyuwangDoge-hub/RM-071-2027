#include "mechanical_geometry.hpp"

#include <Eigen/LU>

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace auto_aim
{
namespace
{
constexpr double MAX_REFERENCE_OFFSET_METERS = 2.0;
constexpr double ROTATION_TOLERANCE = 1e-6;

void require_finite(const Eigen::Vector3d & value, const char * name)
{
  if (!value.allFinite()) throw std::invalid_argument(std::string(name) + " must be finite");
}

void require_rotation(const Eigen::Matrix3d & rotation)
{
  if (!rotation.allFinite()) throw std::invalid_argument("R_gimbal2world must be finite");
  const auto orthogonality_error =
    (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff();
  if (orthogonality_error > ROTATION_TOLERANCE ||
      std::abs(rotation.determinant() - 1.0) > ROTATION_TOLERANCE)
    throw std::invalid_argument("R_gimbal2world must be a proper orthonormal rotation");
}

Eigen::Vector3d read_translation(const YAML::Node & root, bool & was_configured)
{
  const auto node = root["muzzle_translation_gimbal"];
  if (!node) {
    was_configured = false;
    return Eigen::Vector3d::Zero();
  }
  if (!node.IsSequence() || node.size() != 3)
    throw std::invalid_argument("muzzle_translation_gimbal must contain exactly 3 numbers");

  Eigen::Vector3d value;
  for (std::size_t index = 0; index < 3; ++index) value[index] = node[index].as<double>();
  was_configured = true;
  return value;
}
}  // namespace

MechanicalGeometry::MechanicalGeometry(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  bool was_configured = false;
  translation_gimbal_ = read_translation(yaml, was_configured);
  require_finite(translation_gimbal_, "muzzle_translation_gimbal");
  if (translation_gimbal_.norm() > MAX_REFERENCE_OFFSET_METERS)
    throw std::invalid_argument(
      "muzzle_translation_gimbal magnitude exceeds 2 m; values must be in meters, "
      "so check for millimeter input");

  std::ostringstream message;
  message << std::fixed << std::setprecision(6)
          << "[MechanicalGeometry] muzzle_translation_gimbal=[" << translation_gimbal_.x() << ", "
          << translation_gimbal_.y() << ", " << translation_gimbal_.z() << "] m; field_present="
          << (was_configured ? "true" : "false")
          << "; calibration_status=UNVERIFIED (CAD measurement pending)";
  if (!was_configured) message << "; legacy YAML uses zero translation";
  std::clog << message.str() << '\n';
}

Eigen::Vector3d MechanicalGeometry::point_gimbal_to_muzzle(
  const Eigen::Vector3d & point_gimbal) const
{
  require_finite(point_gimbal, "point_gimbal");
  return point_gimbal - translation_gimbal_;
}

Eigen::Vector3d MechanicalGeometry::point_muzzle_to_gimbal(
  const Eigen::Vector3d & point_muzzle) const
{
  require_finite(point_muzzle, "point_muzzle");
  return point_muzzle + translation_gimbal_;
}

Eigen::Vector3d MechanicalGeometry::muzzle_origin_in_world(
  const Eigen::Matrix3d & R_gimbal2world, const Eigen::Vector3d & gimbal_origin_world) const
{
  require_rotation(R_gimbal2world);
  require_finite(gimbal_origin_world, "gimbal_origin_world");
  return gimbal_origin_world + R_gimbal2world * translation_gimbal_;
}

Eigen::Vector3d MechanicalGeometry::point_muzzle_to_world(
  const Eigen::Vector3d & point_muzzle, const Eigen::Matrix3d & R_gimbal2world,
  const Eigen::Vector3d & gimbal_origin_world) const
{
  require_finite(point_muzzle, "point_muzzle");
  return muzzle_origin_in_world(R_gimbal2world, gimbal_origin_world) +
         R_gimbal2world * point_muzzle;
}

Eigen::Vector3d MechanicalGeometry::point_world_to_muzzle(
  const Eigen::Vector3d & point_world, const Eigen::Matrix3d & R_gimbal2world,
  const Eigen::Vector3d & gimbal_origin_world) const
{
  require_finite(point_world, "point_world");
  require_rotation(R_gimbal2world);
  require_finite(gimbal_origin_world, "gimbal_origin_world");
  const Eigen::Vector3d muzzle_origin_world =
    gimbal_origin_world + R_gimbal2world * translation_gimbal_;
  return R_gimbal2world.transpose() * (point_world - muzzle_origin_world);
}

}  // namespace auto_aim
