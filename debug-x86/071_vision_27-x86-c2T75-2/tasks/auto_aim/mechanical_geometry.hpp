#ifndef AUTO_AIM__MECHANICAL_GEOMETRY_HPP
#define AUTO_AIM__MECHANICAL_GEOMETRY_HPP

#include <Eigen/Core>

#include <string>

namespace auto_aim
{
// A mechanical reference frame whose axes are assumed parallel to the gimbal axes.
// The configured translation is expressed in gimbal coordinates and measured in meters.
class MechanicalGeometry
{
public:
  explicit MechanicalGeometry(const std::string & config_path);

  const Eigen::Vector3d & translation_gimbal() const { return translation_gimbal_; }

  Eigen::Vector3d point_gimbal_to_muzzle(const Eigen::Vector3d & point_gimbal) const;
  Eigen::Vector3d point_muzzle_to_gimbal(const Eigen::Vector3d & point_muzzle) const;

  Eigen::Vector3d muzzle_origin_in_world(
    const Eigen::Matrix3d & R_gimbal2world,
    const Eigen::Vector3d & gimbal_origin_world) const;
  Eigen::Vector3d point_muzzle_to_world(
    const Eigen::Vector3d & point_muzzle, const Eigen::Matrix3d & R_gimbal2world,
    const Eigen::Vector3d & gimbal_origin_world) const;
  Eigen::Vector3d point_world_to_muzzle(
    const Eigen::Vector3d & point_world, const Eigen::Matrix3d & R_gimbal2world,
    const Eigen::Vector3d & gimbal_origin_world) const;

private:
  Eigen::Vector3d translation_gimbal_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__MECHANICAL_GEOMETRY_HPP
