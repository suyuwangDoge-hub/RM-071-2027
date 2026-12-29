// Local offline front end for the archived MechanicalGeometry implementation.
#include "tasks/auto_aim/mechanical_geometry.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
double number(const char * arg)
{
  const std::string text(arg);
  std::size_t end = 0;
  const double result = std::stod(text, &end);
  if (end != text.size() || !std::isfinite(result)) throw std::invalid_argument("invalid number: " + text);
  return result;
}
}

int main(int argc, char ** argv)
{
  if ((argc != 2 && argc != 5 && argc != 8) || std::string(argv[1]) == "--help") {
    std::cerr << "Usage: muzzle_geometry_diagnostic CONFIG [x_m y_m z_m [yaw_deg pitch_deg roll_deg]]\n";
    return argc == 2 ? 0 : 2;
  }
  try {
    const auto_aim::MechanicalGeometry geometry(argv[1]);
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    if (argc >= 5) p = Eigen::Vector3d(number(argv[2]), number(argv[3]), number(argv[4]));
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    if (argc == 8) {
      const double scale = std::acos(-1.0) / 180.0;
      R = (Eigen::AngleAxisd(number(argv[5]) * scale, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(number(argv[6]) * scale, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(number(argv[7]) * scale, Eigen::Vector3d::UnitX())).toRotationMatrix();
    }
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    const auto local = geometry.point_gimbal_to_muzzle(p);
    const auto world = geometry.point_muzzle_to_world(local, R, origin);
    const auto back = geometry.point_muzzle_to_gimbal(geometry.point_world_to_muzzle(world, R, origin));
    const double error = (p - back).norm();
    std::cout << std::setprecision(12)
              << "reference_world_m " << geometry.muzzle_origin_in_world(R, origin).transpose()
              << "\npoint_reference_m " << local.transpose()
              << "\npoint_world_m " << world.transpose()
              << "\nround_trip_error_m " << error << '\n';
    return std::isfinite(error) && error <= 1e-9 * (1.0 + p.norm()) ? 0 : 1;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
