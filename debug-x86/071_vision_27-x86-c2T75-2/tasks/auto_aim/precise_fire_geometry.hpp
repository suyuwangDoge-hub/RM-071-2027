#ifndef AUTO_AIM__PRECISE_FIRE_GEOMETRY_HPP
#define AUTO_AIM__PRECISE_FIRE_GEOMETRY_HPP

#include <Eigen/Dense>

#include <cmath>
#include <limits>
#include <vector>

namespace auto_aim
{

struct CenterLineAlignment
{
  int nearest_armor = -1;
  double nearest_error_rad = std::numeric_limits<double>::infinity();
  int aligned_armor = -1;
  double aligned_error_rad = std::numeric_limits<double>::infinity();
  double z_error_m = std::numeric_limits<double>::infinity();
  bool aligned = false;
};

inline double wrap_angle_pi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// 云台位于世界坐标系原点，中心瞄准的枪线是“原点 -> 目标旋转中心”。
// armor_xyza_list 中每块装甲板都位于“中心 - r * (cos a, sin a)”。
// 因此当装甲板相对中心的半径向量指向枪口（-center）时，它正压在预计枪线上。
// C2T75-2 的开火选板只取中心线右侧（相对枪线的有符号角误差 >= 0）的板；
// 在这些板中再取绝对误差最小者，左侧板永远不获得开火资格。
inline CenterLineAlignment evaluate_center_line_alignment(
  const std::vector<Eigen::Vector4d> & armors, const Eigen::Vector2d & target_center,
  double aim_z, double alignment_tolerance_rad, double vertical_tolerance_m)
{
  CenterLineAlignment result;
  if (armors.empty() || target_center.norm() < 1e-3) return result;

  const double toward_shooter = std::atan2(-target_center.y(), -target_center.x());
  double nearest_error = std::numeric_limits<double>::infinity();
  double aligned_error = std::numeric_limits<double>::infinity();
  double aligned_z_error = std::numeric_limits<double>::infinity();

  for (std::size_t i = 0; i < armors.size(); ++i) {
    const Eigen::Vector2d radial(armors[i].x() - target_center.x(), armors[i].y() - target_center.y());
    if (radial.norm() < 1e-6) continue;

    const double signed_error =
      wrap_angle_pi(std::atan2(radial.y(), radial.x()) - toward_shooter);
    // 中心线本身（角度误差为 0）属于右侧窗口；只过滤严格位于左侧的板。
    // 按 2027-01-02 02:33 要求，开火只取枪线右侧；云台仍锁中心。
    if (signed_error < -1e-9) continue;
    const double error = std::abs(signed_error);
    const double z_error = std::abs(armors[i].z() - aim_z);

    if (error < nearest_error) {
      nearest_error = error;
      result.nearest_armor = static_cast<int>(i);
      result.nearest_error_rad = error;
      result.z_error_m = z_error;
    }

    if (
      error <= alignment_tolerance_rad && z_error <= vertical_tolerance_m && error < aligned_error) {
      aligned_error = error;
      aligned_z_error = z_error;
      result.aligned_armor = static_cast<int>(i);
    }
  }

  if (result.aligned_armor >= 0) {
    result.aligned = true;
    result.aligned_error_rad = aligned_error;
    result.z_error_m = aligned_z_error;
  }

  return result;
}

}  // namespace auto_aim

#endif  // AUTO_AIM__PRECISE_FIRE_GEOMETRY_HPP
