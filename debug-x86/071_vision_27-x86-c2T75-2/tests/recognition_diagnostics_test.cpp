#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

#include "tasks/auto_aim/yolos/yolov5.hpp"

namespace
{
void require(bool condition, const char * message)
{
  if (!condition) throw std::runtime_error(message);
}

void candidate(cv::Mat & rows, int index, float x, double score, int number)
{
  const float corners[] = {x, 100, x, 130, x + 60, 130, x + 60, 100};
  for (int c = 0; c < 8; ++c) rows.at<float>(index, c) = corners[c];
  rows.at<float>(index, 8) = std::log(score / (1 - score));
  rows.at<float>(index, 10) = 4;  // Red argmax, kept separate from objectness.
  rows.at<float>(index, 13 + number) = 5;
}
}  // namespace

int main(int argc, char * argv[])
{
  const auto directory = std::filesystem::temp_directory_path() /
    ("recognition_diagnostics_test_" + std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count()));
  try {
    require(std::filesystem::create_directory(directory), "Fixture directory already exists");
    auto config = YAML::LoadFile(argc > 1 ? argv[1] : "configs/standard4_T75.yaml");
    config["use_traditional"] = false;
    config["use_roi"] = false;
    config["min_confidence"] = 0.8;
    const auto config_path = directory / "fixture.yaml";
    {
      std::ofstream out(config_path);
      out << config;
      require(bool(out), "Cannot write fixture config");
    }

    auto_aim::YOLOV5 yolo(config_path.string(), false);
    yolo.set_diagnostics(true);
    cv::Mat image(640, 960, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::Mat rows(6, 22, CV_32F, cv::Scalar(-10));
    candidate(rows, 0, 20, 0.65, 3);   // Below objectness threshold.
    candidate(rows, 1, 100, 0.96, 3);  // Kept.
    candidate(rows, 2, 100, 0.94, 3);  // Same box, NMS suppression.
    candidate(rows, 3, 300, 0.93, 8);  // Not-armor class.
    candidate(rows, 4, 500, 0.75, 3);  // Below min_confidence.
    candidate(rows, 5, 700, 0.92, 7);  // Base with incompatible small size.

    const auto armors = yolo.postprocess(1.0, rows, image, 42);
    const auto d = yolo.diagnostics();
    require(armors.size() == 1, "Expected one valid armor");
    require(std::abs(armors.front().confidence - 0.96) < 1e-6, "Score is not sigmoid objectness");
    require(d.at("frame_id") == 42, "Frame ID lost");
    require(d.at("keypoint_confidence").is_null(), "Invented keypoint confidence");
    require(d.at("timing_ms").at("inference").is_null(), "Invented inference timing for postprocess");
    const auto counts = d.at("counts");
    require(counts.at("network_rows") == 6, "Wrong network-row count");
    require(counts.at("objectness_pass") == 5, "Wrong objectness count");
    require(counts.at("nms_keep") == 4, "Wrong NMS count");
    require(counts.at("after_name_confidence") == 2, "Wrong name/confidence count");
    require(counts.at("valid_armors") == 1, "Wrong retained count");
    require(counts.at("rejected_name") == 1, "Missing name rejection");
    require(counts.at("rejected_confidence") == 1, "Missing confidence rejection");
    require(counts.at("rejected_type") == 1, "Missing class/size rejection");
    const auto entries = d.at("candidates");
    require(entries.size() == 5, "Should record thresholded candidates only");
    require(entries.at(0).at("output_row") == 1, "Wrong source-row mapping");
    require(entries.at(0).at("status") == "kept", "Kept candidate misclassified");
    require(entries.at(0).at("corner_scores").is_null(), "YOLO score substituted for corner scores");
    require(entries.at(0).at("class_raw_max") == 5, "Class raw output changed");
    require(entries.at(0).at("corners_raw") == entries.at(0).at("corners_refined"),
      "Corners changed with traditional refinement disabled");
    require(entries.at(0).at("traditional_refinement_succeeded").is_null(),
      "Invented refinement result");
    require(entries.at(1).at("reason") == "nms_suppressed", "NMS reason wrong");
    require(entries.at(2).at("reason") == "not_armor_class", "Class reason wrong");
    require(entries.at(3).at("reason") == "below_min_confidence", "Confidence reason wrong");
    require(entries.at(4).at("reason") == "class_size_mismatch", "Size reason wrong");

    yolo.set_diagnostics(false);
    const auto without_diagnostics = yolo.postprocess(1.0, rows, image, 43);
    require(yolo.diagnostics().is_null(), "Disabled diagnostics retained stale frame");
    require(without_diagnostics.size() == armors.size(), "Diagnostics changed detection");
    require(without_diagnostics.front().points == armors.front().points,
      "Diagnostics changed detection corners");

    yolo.set_diagnostics(true);
    cv::Mat crowded(530, 22, CV_32F, cv::Scalar(-10));
    for (int i = 0; i < crowded.rows; ++i) candidate(crowded, i, 100, 0.95, 3);
    yolo.postprocess(1.0, crowded, image, 44);
    const auto bounded = yolo.diagnostics();
    require(bounded.at("counts").at("objectness_pass") == 530, "Counts truncated with detail limit");
    require(bounded.at("candidates").size() == 512, "Candidate detail is unbounded");
    require(bounded.at("candidates_truncated") == 18, "Omitted-detail count wrong");

    bool rejected = false;
    try {
      cv::Mat malformed(1, 21, CV_32F, cv::Scalar(0));
      yolo.postprocess(1.0, malformed, image, 45);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    require(rejected, "Malformed output accepted");

    std::filesystem::remove(config_path);
    std::filesystem::remove(directory);
    std::cout << "recognition_diagnostics_test PASS\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "recognition_diagnostics_test FAIL: " << e.what()
              << "; fixture retained at " << directory << '\n';
    return 1;
  }
}

