#include "tasks/auto_aim/mechanical_geometry.hpp"

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
void require(bool condition, const std::string & message)
{
  if (!condition) throw std::runtime_error(message);
}

bool close(const Eigen::Vector3d & lhs, const Eigen::Vector3d & rhs, double tolerance = 1e-10)
{
  return (lhs - rhs).norm() <= tolerance;
}

std::filesystem::path write_config(const std::string & body)
{
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto path = std::filesystem::temp_directory_path() /
                    ("mechanical_geometry_" + std::to_string(stamp) + ".yaml");
  std::ofstream output(path);
  output << body;
  output.close();
  return path;
}

bool rejects(const std::filesystem::path & path)
{
  try {
    const auto unused = auto_aim::MechanicalGeometry(path.string());
    (void)unused;
    return false;
  } catch (const std::exception &) {
    return true;
  }
}
}  // namespace

int main()
{
  std::vector<std::filesystem::path> temporary_files;
  try {
    const auto valid_path = write_config("muzzle_translation_gimbal: [0.185, -0.012, 0.038]\n");
    temporary_files.push_back(valid_path);
    const auto geometry = auto_aim::MechanicalGeometry(valid_path.string());
    const Eigen::Vector3d translation(0.185, -0.012, 0.038);
    const Eigen::Vector3d point_gimbal(1.2, -0.4, 0.7);
    const Eigen::Vector3d point_muzzle(1.015, -0.388, 0.662);
    require(close(geometry.translation_gimbal(), translation), "YAML parameter read mismatch");
    require(close(geometry.point_gimbal_to_muzzle(point_gimbal), point_muzzle),
            "gimbal-to-muzzle translation mismatch");
    require(close(geometry.point_muzzle_to_gimbal(point_muzzle), point_gimbal),
            "muzzle-to-gimbal inverse mismatch");

    const auto legacy_path = write_config("legacy_parameter: 1\n");
    temporary_files.push_back(legacy_path);
    const auto legacy_geometry = auto_aim::MechanicalGeometry(legacy_path.string());
    require(close(legacy_geometry.translation_gimbal(), Eigen::Vector3d::Zero()),
            "missing YAML field must default to zero");
    require(close(legacy_geometry.point_gimbal_to_muzzle(point_gimbal), point_gimbal),
            "zero translation must preserve existing coordinates");

    const auto zero_path = write_config("muzzle_translation_gimbal: [0.0, 0.0, 0.0]\n");
    temporary_files.push_back(zero_path);
    const auto zero_geometry = auto_aim::MechanicalGeometry(zero_path.string());
    require(close(zero_geometry.point_gimbal_to_muzzle(point_gimbal), point_gimbal),
            "explicit zero translation must preserve existing coordinates");

    const auto short_path = write_config("muzzle_translation_gimbal: [0.1, 0.2]\n");
    temporary_files.push_back(short_path);
    const auto nonfinite_path = write_config("muzzle_translation_gimbal: [0.1, .nan, 0.3]\n");
    temporary_files.push_back(nonfinite_path);
    const auto millimeter_path = write_config("muzzle_translation_gimbal: [185, -12, 38]\n");
    temporary_files.push_back(millimeter_path);
    require(rejects(short_path), "array length other than three must be rejected");
    require(rejects(nonfinite_path), "non-finite YAML values must be rejected");
    require(rejects(millimeter_path), "large millimeter values must be rejected");

    const Eigen::Vector3d gimbal_origin_world(4.0, -2.0, 0.3);
    const std::vector<Eigen::Vector3d> ypr_degrees{
      {0.0, 0.0, 0.0}, {90.0, 0.0, 0.0}, {0.0, -35.0, 0.0}, {15.0, -30.0, 40.0}};
    for (const auto & ypr : ypr_degrees) {
      const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(ypr.x() * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
        Eigen::AngleAxisd(ypr.y() * M_PI / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix() *
        Eigen::AngleAxisd(ypr.z() * M_PI / 180.0, Eigen::Vector3d::UnitX()).toRotationMatrix();
      const Eigen::Vector3d muzzle_origin_world =
        gimbal_origin_world + rotation * translation;
      const Eigen::Vector3d expected_world = gimbal_origin_world + rotation * point_gimbal;
      const Eigen::Vector3d actual_world =
        geometry.point_muzzle_to_world(point_muzzle, rotation, gimbal_origin_world);
      require(close(geometry.muzzle_origin_in_world(rotation, gimbal_origin_world),
                    muzzle_origin_world),
              "muzzle origin pose transform mismatch");
      require(close(actual_world, expected_world), "muzzle-to-world pose transform mismatch");
      require(close(geometry.point_world_to_muzzle(actual_world, rotation, gimbal_origin_world),
                    point_muzzle),
              "world-to-muzzle inverse mismatch");
    }

    Eigen::Matrix3d invalid_rotation = Eigen::Matrix3d::Identity();
    invalid_rotation(0, 0) = 2.0;
    bool bad_rotation_rejected = false;
    try {
      geometry.muzzle_origin_in_world(invalid_rotation, gimbal_origin_world);
    } catch (const std::invalid_argument &) {
      bad_rotation_rejected = true;
    }
    require(bad_rotation_rejected, "non-rotation pose matrix must be rejected");

    for (const auto & path : temporary_files) std::filesystem::remove(path);
    std::cout << "mechanical_geometry_test: PASS\n";
    return 0;
  } catch (const std::exception & error) {
    for (const auto & path : temporary_files) {
      std::error_code ignored;
      std::filesystem::remove(path, ignored);
    }
    std::cerr << "mechanical_geometry_test: FAIL: " << error.what() << '\n';
    return 1;
  }
}
