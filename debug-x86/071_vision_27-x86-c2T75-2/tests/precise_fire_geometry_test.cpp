#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "tasks/auto_aim/precise_fire_geometry.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

std::vector<Eigen::Vector4d> make_armors(
  const Eigen::Vector2d & center, double radius, double phase, double z)
{
  std::vector<Eigen::Vector4d> armors;
  for (int i = 0; i < 4; ++i) {
    const double angle = phase + i * kPi / 2;
    armors.emplace_back(
      center.x() - radius * std::cos(angle), center.y() - radius * std::sin(angle), z, angle);
  }
  return armors;
}

void require(bool condition, const char * message)
{
  if (!condition) throw std::runtime_error(message);
}

void test_front_plate_on_center_line()
{
  const Eigen::Vector2d center(4.0, 0.0);
  const auto armors = make_armors(center, 0.2, 0.0, 0.1);
  const auto result = auto_aim::evaluate_center_line_alignment(
    armors, center, 0.1, 6.0 / 57.3, 0.06);

  require(result.nearest_armor == 0, "phase 0 should be the nearest front plate");
  require(result.aligned, "phase 0 should be accepted as on the center line");
  require(result.aligned_armor == 0, "aligned plate index mismatch");
  require(result.aligned_error_rad < 1e-9, "aligned error should be zero");
  require(result.z_error_m < 1e-9, "z error should be zero");
}

void test_quarter_turn_switches_plate()
{
  const Eigen::Vector2d center(4.0, 0.0);
  const auto armors = make_armors(center, 0.2, kPi / 2, 0.1);
  const auto result = auto_aim::evaluate_center_line_alignment(
    armors, center, 0.1, 6.0 / 57.3, 0.06);

  require(result.nearest_armor == 3, "after a quarter turn armor 3 should be at the front");
  require(result.aligned, "quarter-turn front plate should be aligned");
  require(result.aligned_armor == 3, "quarter-turn aligned plate index mismatch");
}

void test_between_plates_blocks_trigger()
{
  const Eigen::Vector2d center(4.0, 0.0);
  const auto armors = make_armors(center, 0.2, kPi / 4, 0.1);
  const auto result = auto_aim::evaluate_center_line_alignment(
    armors, center, 0.1, 6.0 / 57.3, 0.06);

  require(result.nearest_armor >= 0, "a nearest plate should still be reported");
  require(!result.aligned, "no plate should be accepted at 45 degrees between plates");
  require(result.nearest_error_rad > kPi / 4 - 1e-9, "nearest error should be 45 degrees");
}

void test_off_axis_center_uses_true_line_of_fire()
{
  const Eigen::Vector2d center(4.0, 1.0);
  const double center_bearing = std::atan2(center.y(), center.x());
  const auto armors = make_armors(center, 0.2, center_bearing, 0.1);
  const auto result = auto_aim::evaluate_center_line_alignment(
    armors, center, 0.1, 6.0 / 57.3, 0.06);

  require(result.aligned_armor == 0, "front plate should follow the shooter-to-center line");
  require(result.aligned, "the off-axis center line should be accepted");
}

void test_height_mismatch_blocks_trigger()
{
  const Eigen::Vector2d center(4.0, 0.0);
  const auto armors = make_armors(center, 0.2, 0.0, 0.2);
  const auto result = auto_aim::evaluate_center_line_alignment(
    armors, center, 0.1, 6.0 / 57.3, 0.06);

  require(result.nearest_armor == 0, "front plate should still be identified");
  require(!result.aligned, "a 0.1 m vertical mismatch must not pass a 0.06 m gate");
  require(std::abs(result.z_error_m - 0.1) < 1e-9, "vertical error mismatch");
}
}  // namespace

int main()
{
  try {
    test_front_plate_on_center_line();
    test_quarter_turn_switches_plate();
    test_between_plates_blocks_trigger();
    test_off_axis_center_uses_true_line_of_fire();
    test_height_mismatch_blocks_trigger();
  } catch (const std::exception & error) {
    std::cerr << "precise_fire_geometry_test failed: " << error.what() << '\n';
    return 1;
  }
  std::cout << "precise_fire_geometry_test passed\n";
  return 0;
}
