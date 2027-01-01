#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>

#include <chrono>
#include <cmath>
#include <iostream>
#include <list>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
void require(bool condition, const std::string & message)
{
  if (!condition) throw std::runtime_error(message);
}

bool close(const Eigen::Vector3d & lhs, const Eigen::Vector3d & rhs, double tolerance = 1e-4)
{
  return (lhs - rhs).norm() <= tolerance;
}
}  // namespace

int main(int argc, char * argv[])
{
  try {
    const std::string config_path =
      argc > 1 ? argv[1] : "configs/standard3.yaml";
    const auto yaml = YAML::LoadFile(config_path);
    const auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
    const auto distortion_data = yaml["distort_coeffs"].as<std::vector<double>>();
    const auto camera_to_gimbal_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
    const auto camera_translation_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
    const Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_to_gimbal(
      camera_to_gimbal_data.data());
    const Eigen::Vector3d camera_translation(
      camera_translation_data[0], camera_translation_data[1], camera_translation_data[2]);
    const cv::Mat camera_matrix(3, 3, CV_64F, const_cast<double *>(camera_matrix_data.data()));
    const cv::Mat distortion(1, 5, CV_64F, const_cast<double *>(distortion_data.data()));

    const std::vector<cv::Point3f> armor_points{
      {0.0F, 0.0675F, 0.028F}, {0.0F, -0.0675F, 0.028F},
      {0.0F, -0.0675F, -0.028F}, {0.0F, 0.0675F, -0.028F}};
    const cv::Vec3d rotation_vector(0.0, 0.0, 0.0);
    const cv::Vec3d translation_vector(0.08, 0.03, 3.0);
    std::vector<cv::Point2f> image_corners;
    cv::projectPoints(
      armor_points, rotation_vector, translation_vector, camera_matrix, distortion, image_corners);

    const int enemy_color_id = yaml["enemy_color"].as<std::string>() == "red" ? 1 : 0;
    auto_aim::Solver solver(config_path);
    solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());
    auto_aim::Armor pnp_probe(enemy_color_id, 2, 0.99F, cv::Rect(0, 0, 1, 1), image_corners);
    solver.solve(pnp_probe);
    const Eigen::Vector3d expected_camera(
      translation_vector[0], translation_vector[1], translation_vector[2]);
    require(pnp_probe.pnp_ok, "synthetic PnP must succeed with positive depth");
    require(close(pnp_probe.xyz_in_camera, expected_camera), "PnP camera coordinates changed");
    require(close(pnp_probe.xyz_in_gimbal, camera_to_gimbal * expected_camera + camera_translation),
            "existing camera-to-gimbal transform changed");
    require(close(pnp_probe.xyz_in_world, pnp_probe.xyz_in_gimbal),
            "identity gimbal pose must preserve existing world-vector semantics");

    auto_aim::Tracker tracker(config_path, solver);
    const auto first_timestamp = std::chrono::steady_clock::now() + std::chrono::milliseconds(5);
    std::list<auto_aim::Target> targets;
    for (int frame = 0; frame < 10; ++frame) {
      std::list<auto_aim::Armor> detections;
      detections.emplace_back(enemy_color_id, 2, 0.99F, cv::Rect(0, 0, 1, 1), image_corners);
      targets = tracker.track(detections, first_timestamp + std::chrono::milliseconds(frame * 10));
    }
    require(tracker.state() == "tracking", "synthetic frames must advance Tracker to tracking");
    require(!targets.empty(), "Tracker must return an EKF target");
    require(targets.front().ekf_x().allFinite(), "EKF state must remain finite");
    const auto fixed_state = targets.front().ekf_x();
    const auto fixed_covariance = targets.front().ekf().P.diagonal();
    require(
      fixed_state.size() == 11 && fixed_covariance.size() == 11 &&
        std::abs(fixed_state[8] - 0.2) < 1e-12 && std::abs(fixed_state[9]) < 1e-12 &&
        std::abs(fixed_state[10]) < 1e-12 && std::abs(fixed_covariance[8]) < 1e-12 &&
        std::abs(fixed_covariance[9]) < 1e-12 && std::abs(fixed_covariance[10]) < 1e-12,
      "numbered-robot fixed geometry must force r=0.2, l=h=0 and their P0=0");

    // 2027-01-02: tracking tolerates two consecutive missed detections with
    // prediction-only output; the third miss enters temp_lost.
    std::list<auto_aim::Armor> missed_detections;
    for (int miss = 1; miss <= 2; ++miss) {
      targets = tracker.track(
        missed_detections, first_timestamp + std::chrono::milliseconds(90 + miss * 10));
      require(
        tracker.state() == "tracking",
        "first two consecutive missed detections must keep tracking");
      require(!targets.empty(), "tracking hold must still output a predicted target");
      require(
        std::string(tracker.observation_source()) == "prediction_only",
        "tracking hold must be marked prediction_only");
    }
    targets = tracker.track(
      missed_detections, first_timestamp + std::chrono::milliseconds(120));
    require(
      tracker.state() == "temp_lost",
      "the third consecutive missed detection must enter temp_lost");

    std::list<auto_aim::Armor> recovered_detections;
    recovered_detections.emplace_back(
      enemy_color_id, 2, 0.99F, cv::Rect(0, 0, 1, 1), image_corners);
    targets = tracker.track(
      recovered_detections, first_timestamp + std::chrono::milliseconds(130));
    require(tracker.state() == "tracking", "fresh detection must recover tracking");
    require(
      std::string(tracker.observation_source()) == "current_observation",
      "recovered tracking must be marked current_observation");

    auto_aim::Aimer aimer(config_path);
    const auto command = aimer.aim(
      targets, first_timestamp + std::chrono::milliseconds(100), 15.0);
    require(std::isfinite(command.yaw) && std::isfinite(command.pitch),
            "offline Aimer interface must return finite angles");
    std::cout << "coordinate_pipeline_regression_test: PASS state=" << tracker.state()
              << " ekf_dim=" << targets.front().ekf_x().size()
              << " command_finite=true control_not_sent=true\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "coordinate_pipeline_regression_test: FAIL: " << error.what() << '\n';
    return 1;
  }
}
