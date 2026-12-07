// Auto_debug: camera exposure/gain sweep + real YOLO parameter sweep.
// No CAN / no gimbal / no firing code is linked or called by this program.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include "io/hikrobot/hikrobot.hpp"
#include "tasks/auto_aim/yolo.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace
{
std::string now_iso()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm);
  return buf;
}

std::string stamp()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
  return buf;
}

class Logger
{
public:
  explicit Logger(const fs::path & path) : out_(path, std::ios::app) {}
  void line(const std::string & level, const std::string & message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string text = now_iso() + " [" + level + "] " + message + "\n";
    std::cout << text;
    if (out_) { out_ << text; out_.flush(); }
  }
  void info(const std::string & m) { line("INFO", m); }
  void warn(const std::string & m) { line("WARN", m); }
  void error(const std::string & m) { line("ERROR", m); }

private:
  std::ofstream out_;
  std::mutex mutex_;
};

void write_json(const fs::path & path, const json & value)
{
  fs::create_directories(path.parent_path());
  std::ofstream out(path);
  out << value.dump(2) << "\n";
}

json read_json(const fs::path & path, const json & fallback = json::object())
{
  std::ifstream in(path);
  if (!in) return fallback;
  try {
    json value;
    in >> value;
    return value;
  } catch (...) {
    return fallback;
  }
}

std::string csv_cell(const json & row, const std::string & key)
{
  if (!row.contains(key) || row[key].is_null()) return "";
  const auto & value = row[key];
  if (value.is_string()) return value.get<std::string>();
  if (value.is_boolean()) return value.get<bool>() ? "true" : "false";
  if (value.is_number_integer()) return std::to_string(value.get<long long>());
  if (value.is_number_unsigned()) return std::to_string(value.get<unsigned long long>());
  if (value.is_number_float()) {
    std::ostringstream out;
    out << std::setprecision(10) << value.get<double>();
    return out.str();
  }
  return value.dump();
}

std::string escape_csv(const std::string & text)
{
  if (text.find_first_of(",\"\n\r") == std::string::npos) return text;
  std::string out = "\"";
  for (char c : text) {
    if (c == '"') out += "\"\"";
    else out += c;
  }
  out += '"';
  return out;
}

void write_csv(const fs::path & path, const std::vector<std::string> & header,
               const std::vector<json> & rows)
{
  fs::create_directories(path.parent_path());
  std::ofstream out(path);
  for (std::size_t i = 0; i < header.size(); ++i) {
    if (i) out << ',';
    out << escape_csv(header[i]);
  }
  out << '\n';
  for (const auto & row : rows) {
    for (std::size_t i = 0; i < header.size(); ++i) {
      if (i) out << ',';
      out << escape_csv(csv_cell(row, header[i]));
    }
    out << '\n';
  }
}

double median(std::vector<double> values)
{
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const auto n = values.size();
  return n % 2 ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
}

double percentile(std::vector<double> values, double p)
{
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const double pos = p * (values.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(pos));
  const auto hi = static_cast<std::size_t>(std::ceil(pos));
  if (lo == hi) return values[lo];
  return values[lo] + (values[hi] - values[lo]) * (pos - lo);
}

double laplacian_variance(const cv::Mat & gray)
{
  cv::Mat lap;
  cv::Laplacian(gray, lap, CV_64F);
  cv::Scalar mean, stddev;
  cv::meanStdDev(lap, mean, stddev);
  return stddev[0] * stddev[0];
}

double tenengrad(const cv::Mat & gray)
{
  cv::Mat gx, gy;
  cv::Sobel(gray, gx, CV_64F, 1, 0, 3);
  cv::Sobel(gray, gy, CV_64F, 0, 1, 3);
  cv::Mat magnitude = gx.mul(gx) + gy.mul(gy);
  return cv::mean(magnitude)[0];
}

double json_number(const json & value, const std::string & key, double fallback = 0.0)
{
  if (!value.contains(key) || !value[key].is_number()) return fallback;
  return value[key].get<double>();
}

std::string json_string(const json & value, const std::string & key)
{
  if (!value.contains(key) || !value[key].is_string()) return "";
  return value[key].get<std::string>();
}

std::vector<double> yaml_numbers(const YAML::Node & node)
{
  std::vector<double> values;
  if (!node) return values;
  if (node.IsSequence()) {
    for (const auto & item : node) values.push_back(item.as<double>());
    return values;
  }
  if (node.IsScalar()) {
    values.push_back(node.as<double>());
    return values;
  }
  if (node["values"]) return yaml_numbers(node["values"]);
  if (node["start"] && node["stop"]) {
    const double start = node["start"].as<double>();
    const double stop = node["stop"].as<double>();
    const double step = node["step"] ? node["step"].as<double>() : 1.0;
    if (step <= 0) return values;
    for (double v = start; v <= stop + step * 1e-9; v += step) values.push_back(v);
  }
  return values;
}

std::vector<bool> yaml_bools(const YAML::Node & node)
{
  std::vector<bool> values;
  if (!node) return values;
  if (node.IsSequence()) {
    for (const auto & item : node) values.push_back(item.as<bool>());
  } else if (node.IsScalar()) {
    values.push_back(node.as<bool>());
  }
  std::vector<bool> unique;
  for (bool value : values) {
    if (std::find(unique.begin(), unique.end(), value) == unique.end()) unique.push_back(value);
  }
  return unique;
}

std::vector<double> take_budget(const std::vector<double> & values, std::size_t budget,
                                std::vector<double> & skipped)
{  if (budget == 0 || values.size() <= budget) return values;
  std::vector<double> selected;
  for (std::size_t i = 0; i < budget; ++i) {
    const std::size_t index =
      budget == 1 ? 0 : static_cast<std::size_t>(std::llround(
                          static_cast<double>(i) * (values.size() - 1) / (budget - 1)));
    selected.push_back(values[index]);
  }
  std::sort(selected.begin(), selected.end());
  selected.erase(std::unique(selected.begin(), selected.end()), selected.end());
  std::set<double> keep(selected.begin(), selected.end());
  for (double v : values) {
    if (!keep.count(v)) skipped.push_back(v);
  }
  return selected;
}

/**
 * Two-level (coarse-to-fine) grid: keep the configured coarse values and add midpoints
 * between adjacent values.  levels=0 keeps coarse only; levels=1 adds one midpoint;
 * levels=2 adds quarters.  This is a deterministic refinement grid, not an adaptive
 * continuous optimizer, and every generated point is actually executed or listed as skipped.
 */
std::vector<double> add_midpoints(std::vector<double> values, int levels)
{
  std::sort(values.begin(), values.end());
  values.erase(std::unique(values.begin(), values.end()), values.end());
  for (int level = 0; level < levels; ++level) {
    if (values.size() < 2) break;
    std::vector<double> refined;
    refined.push_back(values.front());
    for (std::size_t i = 1; i < values.size(); ++i) {
      refined.push_back(0.5 * (values[i - 1] + values[i]));
      refined.push_back(values[i]);
    }
    std::sort(refined.begin(), refined.end());
    refined.erase(std::unique(refined.begin(), refined.end()), refined.end());
    values = std::move(refined);
  }
  return values;
}

// ---------------------------------------------------------------------------
// Region-of-interest quality metrics.
//
// Crop definitions are fixed so numbers are comparable when the armor grows:
//   armor ROI   -> 128x128 (bbox + 5% margin)
//   lightbar    -> 64x128 (left/right 25% strips of the armor bbox)
//   corner ROI  -> 32x32 (radius 8% of the shorter armor bbox side)
//   background  -> 640x480 (full frame, mask out the armor bbox)
// ---------------------------------------------------------------------------
cv::Rect clamp_roi(const cv::Rect & rect, const cv::Size & size)
{
  const int x = std::max(0, std::min(rect.x, size.width - 1));
  const int y = std::max(0, std::min(rect.y, size.height - 1));
  const int w = std::max(1, std::min(rect.width, size.width - x));
  const int h = std::max(1, std::min(rect.height, size.height - y));
  return {x, y, w, h};
}

cv::Mat roi_gray(const cv::Mat & gray, const cv::Rect & rect, const cv::Size & target)
{
  cv::Mat out;
  cv::resize(gray(clamp_roi(rect, gray.size())), out, target, 0, 0, cv::INTER_AREA);
  return out;
}

double roi_contrast(const cv::Mat & gray)
{
  cv::Scalar mean, stddev;
  cv::meanStdDev(gray, mean, stddev);
  return stddev[0];
}

double roi_edge_mean(const cv::Mat & gray)
{
  cv::Mat gx, gy;
  cv::Sobel(gray, gx, CV_32F, 1, 0, 3);
  cv::Sobel(gray, gy, CV_32F, 0, 1, 3);
  cv::Mat magnitude;
  cv::magnitude(gx, gy, magnitude);
  return cv::mean(magnitude)[0];
}

double saturation_ratio(const cv::Mat & bgr)
{
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask;
  cv::inRange(hsv, cv::Scalar(0, 70, 40), cv::Scalar(180, 255, 255), mask);
  return cv::countNonZero(mask) / static_cast<double>(mask.total());
}

struct RoiAccumulator
{
  double armor_brightness = 0;
  double armor_contrast = 0;
  double armor_sharpness = 0;
  double left_saturation = 0;
  double left_edge = 0;
  double right_saturation = 0;
  double right_edge = 0;
  double corner_sharpness = 0;
  double corner_edge = 0;
  double background_noise = 0;
  double background_detections = 0;
  int armor_count = 0;
  int lightbar_count = 0;
  int corner_count = 0;
  int background_frames = 0;
};

json roi_metric_row(
  const std::string & experiment_id, const std::string & capture_id, int frame_id,
  int detection_id, const auto_aim::Armor & armor, const cv::Mat & frame,
  const cv::Mat & gray, const cv::Rect & primary_box, int other_detections,
  RoiAccumulator & acc)
{
  const cv::Rect box = clamp_roi(armor.box, frame.size());
  const int margin = std::max(2, static_cast<int>(0.05 * std::min(box.width, box.height)));
  const cv::Rect padded = clamp_roi(
    {box.x - margin, box.y - margin, box.width + 2 * margin, box.height + 2 * margin},
    frame.size());

  const cv::Mat armor_gray = roi_gray(gray, padded, {128, 128});
  const double armor_brightness = cv::mean(armor_gray)[0];
  const double armor_contrast_value = roi_contrast(armor_gray);
  const double armor_sharpness = laplacian_variance(armor_gray);

  const int strip = std::max(2, box.width / 4);
  const cv::Rect left_rect = clamp_roi({box.x, box.y, strip, box.height}, frame.size());
  const cv::Rect right_rect =
    clamp_roi({box.x + box.width - strip, box.y, strip, box.height}, frame.size());
  const cv::Mat left_bgr = frame(left_rect);
  const cv::Mat right_bgr = frame(right_rect);
  const cv::Mat left_gray = roi_gray(gray, left_rect, {64, 128});
  const cv::Mat right_gray = roi_gray(gray, right_rect, {64, 128});
  const double left_sat = saturation_ratio(left_bgr);
  const double right_sat = saturation_ratio(right_bgr);
  const double left_edge = roi_edge_mean(left_gray);
  const double right_edge = roi_edge_mean(right_gray);

  const int radius = std::max(5, static_cast<int>(0.08 * std::min(box.width, box.height)));
  double corner_sharp = 0;
  double corner_edge = 0;
  int corners = 0;
  for (const auto & point : armor.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
    const cv::Rect corner_rect = clamp_roi(
      {static_cast<int>(point.x) - radius, static_cast<int>(point.y) - radius,
       2 * radius, 2 * radius},
      frame.size());
    const cv::Mat corner_gray = roi_gray(gray, corner_rect, {32, 32});
    corner_sharp += laplacian_variance(corner_gray);
    corner_edge += roi_edge_mean(corner_gray);
    ++corners;
  }
  if (corners > 0) {
    corner_sharp /= corners;
    corner_edge /= corners;
  }

  // Background noise: fixed 640x480 scale, mask out this detection's bbox.
  cv::Mat small;
  cv::resize(frame, small, {640, 480}, 0, 0, cv::INTER_AREA);
  cv::Mat small_gray;
  cv::cvtColor(small, small_gray, cv::COLOR_BGR2GRAY);
  cv::Mat lap;
  cv::Laplacian(small_gray, lap, CV_64F);
  cv::Mat mask(small_gray.size(), CV_8U, cv::Scalar(255));
  const double sx = 640.0 / frame.cols;
  const double sy = 480.0 / frame.rows;
  const cv::Rect scaled = clamp_roi(
    {static_cast<int>(box.x * sx), static_cast<int>(box.y * sy),
     std::max(1, static_cast<int>(box.width * sx)),
     std::max(1, static_cast<int>(box.height * sy))},
    small_gray.size());
  cv::rectangle(mask, scaled, cv::Scalar(0), cv::FILLED);
  cv::Scalar mean, stddev;
  cv::meanStdDev(lap, mean, stddev, mask);
  const double background_noise = stddev[0];

  acc.armor_brightness += armor_brightness;
  acc.armor_contrast += armor_contrast_value;
  acc.armor_sharpness += armor_sharpness;
  acc.left_saturation += left_sat;
  acc.left_edge += left_edge;
  acc.right_saturation += right_sat;
  acc.right_edge += right_edge;
  acc.corner_sharpness += corner_sharp;
  acc.corner_edge += corner_edge;
  ++acc.armor_count;
  ++acc.lightbar_count;
  if (corners > 0) ++acc.corner_count;
  acc.background_noise += background_noise;
  acc.background_detections += other_detections;
  ++acc.background_frames;

  (void)primary_box;
  return {
    {"experiment_id", experiment_id},
    {"capture_id", capture_id},
    {"frame_id", frame_id},
    {"detection_id", detection_id},
    {"armor_mean_brightness", armor_brightness},
    {"armor_contrast", armor_contrast_value},
    {"armor_sharpness", armor_sharpness},
    {"left_lightbar_saturation", left_sat},
    {"left_lightbar_edge", left_edge},
    {"right_lightbar_saturation", right_sat},
    {"right_lightbar_edge", right_edge},
    {"corner_sharpness", corner_sharp},
    {"corner_edge", corner_edge},
    {"background_noise", background_noise},
    {"background_detections", other_detections},
  };
}

std::string file_hash(const fs::path & path)
{  const std::string command = "sha256sum \"" + path.string() + "\" 2>/dev/null";
  FILE * pipe = popen(command.c_str(), "r");
  if (!pipe) return "";
  char buffer[256]{};
  std::string result;
  if (fgets(buffer, sizeof(buffer), pipe)) result = buffer;
  pclose(pipe);
  const auto pos = result.find(' ');
  return pos == std::string::npos ? "" : result.substr(0, pos);
}

// Image-space PnP for one armor: 4 detected corners + calibrated intrinsics +
// the physical armor rectangle -> pose -> projected corners. Auto_debug has no
// IMU/CBoard, so this deliberately stops at the camera frame; it does not need
// R_camera2gimbal/t_camera2gimbal and never touches the world frame.
class ArmorPnp
{
public:
  struct Result
  {
    bool ok = false;     // solvePnP + projectPoints succeeded
    bool valid = false;  // ok and reprojection error within max_error_px
    std::array<cv::Point2f, 4> points{};
    double error_px = 0.0;
    double tx = 0.0, ty = 0.0, tz = 0.0;
  };

  bool load(const std::string & path, double max_error_px, bool enabled, std::string & reason)
  {
    if (!enabled) {
      reason = "disabled by config";
      return false;
    }
    try {
      auto yaml = YAML::LoadFile(path);
      auto matrix = yaml["camera_matrix"].as<std::vector<double>>();
      auto distort = yaml["distort_coeffs"].as<std::vector<double>>();
      const auto finite = [](const std::vector<double> & values) {
        return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
      };
      if (matrix.size() != 9 || !finite(matrix) || distort.size() != 5 || !finite(distort)) {
        reason = "camera_matrix/distort_coeffs must be 9/5 finite values";
        return false;
      }
      camera_matrix_ = cv::Mat(3, 3, CV_64F, matrix.data()).clone();
      distort_coeffs_ = cv::Mat(1, 5, CV_64F, distort.data()).clone();
      max_error_px_ = max_error_px;
      path_ = path;
      enabled_ = true;
      return true;
    } catch (const std::exception & error) {
      reason = error.what();
      return false;
    }
  }

  bool enabled() const { return enabled_; }
  double max_error_px() const { return max_error_px_; }
  const std::string & calibration_path() const { return path_; }
  const cv::Mat & camera_matrix() const { return camera_matrix_; }
  const cv::Mat & distort_coeffs() const { return distort_coeffs_; }
  std::vector<double> camera_matrix_values() const
  {
    std::vector<double> values;
    for (int r = 0; r < camera_matrix_.rows; ++r)
      for (int c = 0; c < camera_matrix_.cols; ++c) values.push_back(camera_matrix_.at<double>(r, c));
    return values;
  }
  std::vector<double> distort_coeff_values() const
  {
    std::vector<double> values;
    for (int c = 0; c < distort_coeffs_.cols; ++c) values.push_back(distort_coeffs_.at<double>(0, c));
    return values;
  }

  Result solve(const std::vector<cv::Point2f> & image_points, auto_aim::ArmorType type) const
  {
    Result result;
    if (!enabled_ || image_points.size() != 4) return result;
    // Same model as tasks/auto_aim/solver.cpp: 56 mm lightbar, 135/230 mm armor width.
    static const std::vector<cv::Point3f> big_points{
      {0, 230e-3 / 2, 56e-3 / 2},
      {0, -230e-3 / 2, 56e-3 / 2},
      {0, -230e-3 / 2, -56e-3 / 2},
      {0, 230e-3 / 2, -56e-3 / 2}};
    static const std::vector<cv::Point3f> small_points{
      {0, 135e-3 / 2, 56e-3 / 2},
      {0, -135e-3 / 2, 56e-3 / 2},
      {0, -135e-3 / 2, -56e-3 / 2},
      {0, 135e-3 / 2, -56e-3 / 2}};
    const auto & object_points = (type == auto_aim::ArmorType::big) ? big_points : small_points;

    cv::Vec3d rvec, tvec;
    if (!cv::solvePnP(object_points, image_points, camera_matrix_, distort_coeffs_, rvec, tvec,
                      false, cv::SOLVEPNP_IPPE))
      return result;
    if (!std::isfinite(tvec[0]) || !std::isfinite(tvec[1]) || !std::isfinite(tvec[2]) ||
        tvec[2] <= 0.0)
      return result;

    std::vector<cv::Point2f> projected;
    cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, projected);
    if (projected.size() != 4) return result;
    double error = 0.0;
    for (int i = 0; i < 4; ++i) {
      result.points[i] = projected[i];
      error += cv::norm(projected[i] - image_points[i]);
    }
    result.error_px = error / 4.0;
    result.tx = tvec[0];
    result.ty = tvec[1];
    result.tz = tvec[2];
    result.ok = true;
    result.valid = result.error_px <= max_error_px_;
    return result;
  }

private:
  bool enabled_ = false;
  double max_error_px_ = 5.0;
  std::string path_;
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;
};

struct CaptureJob
{
  std::string id;
  double exposure_us = 0;
  double gain_db = 0;
  double fps = 30;
};

struct CaptureRecord
{
  json data;
  bool ok = false;
};

struct RecognitionJob
{
  std::string id;
  double score = 0.7;
  double nms = 0.3;
  double min_confidence = 0.8;
  bool use_traditional = true;
  bool use_roi = false;
};
}  // namespace

int main(int argc, char ** argv)
{
  std::string config_path = "configs/auto_tuning.yaml";
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if ((arg == "--config" || arg == "-c") && i + 1 < argc) config_path = argv[++i];
    else if (arg == "--help" || arg == "-h") {
      std::cout << "usage: auto_debug --config configs/auto_tuning.yaml\n";
      return 0;
    }
  }

  YAML::Node yaml;
  try {
    yaml = YAML::LoadFile(config_path);
  } catch (const std::exception & error) {
    std::cerr << "cannot read config: " << error.what() << "\n";
    return 2;
  }

  const std::string camera_config =
    yaml["camera_config"] ? yaml["camera_config"].as<std::string>() : "configs/camera_test.yaml";
  const std::string yolo_config =
    yaml["yolo_config"] ? yaml["yolo_config"].as<std::string>() : "configs/camera_test.yaml";
  const std::string output_root =
    yaml["output_dir"] ? yaml["output_dir"].as<std::string>() : "auto_runs";

  YAML::Node camera_yaml;
  YAML::Node yolo_yaml;
  try {
    camera_yaml = YAML::LoadFile(camera_config);
    yolo_yaml = YAML::LoadFile(yolo_config);
  } catch (const std::exception & error) {
    std::cerr << "cannot read camera/yolo config: " << error.what() << "\n";
    return 2;
  }

  const double initial_exposure_ms =
    camera_yaml["exposure_ms"] ? camera_yaml["exposure_ms"].as<double>() : 5.0;
  const double initial_gain = camera_yaml["gain"] ? camera_yaml["gain"].as<double>() : 0.0;
  const std::string vid_pid =
    camera_yaml["vid_pid"] ? camera_yaml["vid_pid"].as<std::string>() : "2bdf:0001";

  fs::create_directories(output_root);
  std::string package_id = "AutoTuning_" + stamp();
  fs::path package = fs::path(output_root) / package_id;
  bool resumed = false;
  if (!yaml["resume"] || yaml["resume"].as<bool>(true)) {
    // Resume the newest incomplete package (has state.json but no final manifest.json).
    fs::path best;
    for (const auto & entry : fs::directory_iterator(output_root)) {
      if (!entry.is_directory()) continue;
      const auto name = entry.path().filename().string();
      if (name.rfind("AutoTuning_", 0) != 0) continue;
      if (fs::exists(entry.path() / "manifest.json")) continue;
      if (!fs::exists(entry.path() / "state.json")) continue;
      if (best.empty() || name > best.filename().string()) best = entry.path();
    }
    if (!best.empty()) {
      package = best;
      package_id = best.filename().string();
      resumed = true;
    }
  }
  if (!resumed) {
    int suffix = 1;
    while (fs::exists(package)) {
      package_id = "AutoTuning_" + stamp() + "_" + std::to_string(++suffix);
      package = fs::path(output_root) / package_id;
    }
  }
  fs::create_directories(package / "videos");
  fs::create_directories(package / "raw");
  fs::create_directories(package / "tables" / "detections");
  fs::create_directories(package / "tables" / "frame_metrics");
  fs::create_directories(package / "tables" / "roi_metrics");
  fs::create_directories(package / "tables" / "image_stats");
  fs::create_directories(package / "results");
  fs::create_directories(package / "annotations");
  fs::create_directories(package / "logs");

  Logger log(package / "logs" / "auto_debug.log");
  json failures = json::array();
  auto fail = [&](const std::string & message) {
    log.error(message);
    failures.push_back({{"time", now_iso()}, {"message", message}});
  };

  log.info("Auto_debug start: " + package_id);
  log.info("camera config: " + camera_config + ", yolo config: " + yolo_config);

  const bool pnp_enabled = !yaml["pnp_enabled"] || yaml["pnp_enabled"].as<bool>(true);
  const std::string pnp_calibration =
    yaml["pnp_calibration"] ? yaml["pnp_calibration"].as<std::string>() : "configs/calibration.yaml";
  const double pnp_max_error =
    yaml["pnp_max_error_px"] ? yaml["pnp_max_error_px"].as<double>() : 5.0;
  ArmorPnp pnp;
  std::string pnp_reason;
  if (pnp.load(pnp_calibration, pnp_max_error, pnp_enabled, pnp_reason)) {
    log.info("PnP reprojection enabled: " + pnp_calibration +
             " max_error_px=" + std::to_string(pnp.max_error_px()));
    write_json(package / "pnp_info.json",
               {{"enabled", true},
                {"calibration", pnp_calibration},
                {"max_error_px", pnp.max_error_px()},
                {"method", "cv::solvePnP(SOLVEPNP_IPPE) + cv::projectPoints"},
                {"frame", "camera (image space only; no gimbal/world transform)"},
                {"camera_matrix", pnp.camera_matrix_values()},
                {"distort_coeffs", pnp.distort_coeff_values()},
                {"armor_model",
                 {{"lightbar_length_m", 0.056},
                  {"small_armor_width_m", 0.135},
                  {"big_armor_width_m", 0.230}}}});
  } else {
    log.warn("PnP reprojection disabled: " + pnp_reason);
    write_json(package / "pnp_info.json",
               {{"enabled", false}, {"calibration", pnp_calibration}, {"reason", pnp_reason}});
  }

  io::HikRobot camera(initial_exposure_ms, initial_gain, vid_pid);
  // HikRobot opens the device on its daemon thread; wait for it before deciding.
  for (int i = 0; i < 120 && !camera.is_open(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!camera.is_open()) {
    fail("camera not opened (Hikrobot SDK did not find a device)");
    write_json(package / "logs" / "failures.json", failures);
    write_json(package / "manifest.json",
               {{"schema", "auto_debug_package"},
                {"version", 1},
                {"package_id", package_id},
                {"created_at", now_iso()},
                {"camera_connected", false},
                {"experiment_status", "FAILED"},
                {"failure_reason", "camera not opened"}});
    return 2;
  }

  const auto initial_settings = camera.settings();
  const bool wb_locked = camera.lock_white_balance();
  // fps 可以作为扫描维度（列表）或单值；每个采集作业单独设置帧率。
  std::vector<double> fps_values = yaml_numbers(yaml["fps"]);
  if (fps_values.empty()) {
    fps_values.push_back(yaml["fps"] ? yaml["fps"].as<double>() : 30.0);
  }
  const double fps = fps_values.front();
  const bool fps_ok = camera.set_frame_rate(fps);
  log.info(std::string("frame rate request ") + std::to_string(fps) + " applied=" +
           (fps_ok ? "true" : "false") + " fps_values=" + std::to_string(fps_values.size()));
  const auto exposure_range = camera.float_range("ExposureTime");
  const auto gain_range = camera.float_range("Gain");
  log.info("camera initial: " + initial_settings.dump());
  log.info("exposure range: " + exposure_range.dump());
  log.info("gain range: " + gain_range.dump());

  std::vector<double> exposures = yaml_numbers(yaml["exposure_us"]);
  std::vector<double> gains = yaml_numbers(yaml["gain_db"]);
  if (exposures.empty()) exposures = {initial_exposure_ms * 1000.0};
  if (gains.empty()) gains = {initial_gain};
  const int fine_levels = yaml["fine_levels"] ? yaml["fine_levels"].as<int>() : 1;
  if (fine_levels > 0) {
    exposures = add_midpoints(exposures, fine_levels);
    gains = add_midpoints(gains, fine_levels);
    log.info("coarse-to-fine grid: fine_levels=" + std::to_string(fine_levels) +
             " exposures=" + std::to_string(exposures.size()) +
             " gains=" + std::to_string(gains.size()));
  }
  const auto frames_per_capture = yaml["capture_frames"] ? yaml["capture_frames"].as<int>() : 60;
  const auto settle_frames = yaml["settle_frames"] ? yaml["settle_frames"].as<int>() : 10;
  const auto frame_step = yaml["frame_step"] ? yaml["frame_step"].as<int>() : 1;
  const auto max_captures = yaml["max_captures"] ? yaml["max_captures"].as<std::size_t>() : 8;
  const auto max_experiments =
    yaml["max_experiments"] ? yaml["max_experiments"].as<std::size_t>() : 32;

  std::vector<double> skipped_exposures;
  std::vector<double> skipped_gains;
  if (max_captures > 0) {
    exposures = take_budget(exposures, max_captures, skipped_exposures);
    const std::size_t per_side =
      std::max<std::size_t>(1, max_captures / std::max<std::size_t>(1, exposures.size()));
    gains = take_budget(gains, per_side, skipped_gains);
  }

  std::vector<CaptureJob> captures;
  int capture_index = 0;
  for (double job_fps : fps_values) {
    for (double exposure : exposures) {
      for (double gain : gains) {
        captures.push_back(
          {"capture_" + std::to_string(++capture_index), exposure, gain, job_fps});
      }
    }
  }

  std::vector<double> scores = yaml_numbers(yaml["score_threshold"]);
  std::vector<double> nms_values = yaml_numbers(yaml["nms_threshold"]);
  std::vector<double> min_confidences = yaml_numbers(yaml["min_confidence"]);
  for (double value : yaml_numbers(yaml["min_confidence_fine"])) {
    if (std::find(min_confidences.begin(), min_confidences.end(), value) == min_confidences.end())
      min_confidences.push_back(value);
  }
  // Do not sort: appending fine values keeps existing coarse rec_N ids stable for resume.
  if (scores.empty()) scores = {0.7};
  if (nms_values.empty()) nms_values = {0.3};
  if (min_confidences.empty()) min_confidences = {0.8};
  std::vector<bool> traditional_modes = yaml_bools(yaml["use_traditional"]);
  if (traditional_modes.empty()) {
    traditional_modes.push_back(
      yolo_yaml["use_traditional"] ? yolo_yaml["use_traditional"].as<bool>() : true);
  }
  std::vector<bool> roi_modes = yaml_bools(yaml["use_roi"]);
  if (roi_modes.empty()) {
    roi_modes.push_back(yolo_yaml["use_roi"] ? yolo_yaml["use_roi"].as<bool>() : false);
  }

  auto number_tag = [](double value) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3) << value;
    std::string text = out.str();
    std::replace(text.begin(), text.end(), '.', 'p');
    return text;
  };

  std::vector<RecognitionJob> combos;
  for (double score : scores) {
    for (double nms : nms_values) {
      for (double min_confidence : min_confidences) {
        for (bool use_traditional : traditional_modes) {
          for (bool use_roi : roi_modes) {
            const std::string id =
              "rec_s" + number_tag(score) + "_n" + number_tag(nms) + "_m" +
              number_tag(min_confidence) + "_t" + (use_traditional ? "1" : "0") +
              "_r" + (use_roi ? "1" : "0");
            combos.push_back(
              {id, score, nms, min_confidence, use_traditional, use_roi});
          }
        }
      }
    }
  }
  std::vector<double> skipped_scores;
  if (max_experiments > 0 && combos.size() > max_experiments) {
    // Keep an even spread over the flattened combination list, and report the rest.
    std::vector<double> indices;
    for (std::size_t i = 0; i < combos.size(); ++i) indices.push_back(static_cast<double>(i));
    std::vector<double> kept = take_budget(indices, max_experiments, skipped_scores);
    std::vector<RecognitionJob> selected;
    for (double index : kept) selected.push_back(combos[static_cast<std::size_t>(index)]);
    combos = selected;
  }

  json capture_records = read_json(package / "captures.json", json::object());
  json experiment_records = read_json(package / "experiments.json", json::object());

  auto save_state = [&]() {
    json state_out = {
      {"package_id", package_id},
      {"updated_at", now_iso()},
      {"captures_done", capture_records.size()},
      {"experiments_done", experiment_records.size()}};
    write_json(package / "state.json", state_out);
    write_json(package / "captures.json", capture_records);
    write_json(package / "experiments.json", experiment_records);
  };

  json camera_info = {
    {"schema", "auto_debug_camera_info"},
    {"serial", json_string(initial_settings, "device_serial")},
    {"model", json_string(initial_settings, "device_model")},
    {"sdk", "MVS / Hikrobot"},
    {"vid_pid", vid_pid},
    {"initial_settings", initial_settings},
    {"ranges", {{"exposure_us", exposure_range}, {"gain_db", gain_range}}},
    {"white_balance_locked", wb_locked},
    {"requested_fps", fps_values},
    {"frame_rate_applied", fps_ok},
    {"width", initial_settings.contains("width") ? initial_settings["width"] : json(nullptr)},
    {"height", initial_settings.contains("height") ? initial_settings["height"] : json(nullptr)}};
  write_json(package / "camera_info.json", camera_info);

  const std::string yolo_name = yolo_yaml["yolo_name"] ? yolo_yaml["yolo_name"].as<std::string>() : "yolov5";
  const std::string model_key =
    yolo_name == "yolov8" ? "yolov8_model_path" :
    yolo_name == "yolo11" ? "yolo11_model_path" : "yolov5_model_path";
  const std::string model_path =
    yolo_yaml[model_key] ? yolo_yaml[model_key].as<std::string>() : "";

  std::vector<json> capture_rows;
  std::map<std::string, std::vector<json>> capture_frame_stats;
  for (const auto & job : captures) {
    const bool cached = capture_records.contains(job.id) &&
                        capture_records[job.id].value("done", false) &&
                        fs::exists(package / capture_records[job.id].value("video_path", "")) &&
                        std::abs(json_number(capture_records[job.id], "exposure_us") -
                                 job.exposure_us) <= std::max(1.0, job.exposure_us * 0.02) &&
                        std::abs(json_number(capture_records[job.id], "gain_db") -
                                 job.gain_db) <= std::max(0.1, std::abs(job.gain_db) * 0.02) &&
                        std::abs(json_number(capture_records[job.id], "requested_fps") -
                                 job.fps) <= 0.01;
    if (cached) {
      log.info("capture cached: " + job.id);
      capture_rows.push_back(capture_records[job.id]);
      continue;
    }

    log.info("capture " + job.id + " exposure_us=" + std::to_string(job.exposure_us) +
             " gain_db=" + std::to_string(job.gain_db) +
             " fps=" + std::to_string(job.fps));
    // 先曝光后帧率：相机初始曝光可能很长（例如 30ms 上限只有 33fps），
    // 先设帧率会被拒；把曝光/增益设好后再设帧率才能达到高帧率。
    if (!camera.set_exposure_us(job.exposure_us)) {
      fail(job.id + ": exposure set/readback failed");
      continue;
    }
    if (!camera.set_gain_db(job.gain_db)) {
      fail(job.id + ": gain set/readback failed");
      continue;
    }
    if (!camera.set_frame_rate(job.fps)) {
      fail(job.id + ": fps set/readback failed");
      continue;
    }
    auto actual = camera.settings();
    if (std::abs(json_number(actual, "exposure_us") - job.exposure_us) >
          std::max(1.0, job.exposure_us * 0.02) ||
        std::abs(json_number(actual, "gain") - job.gain_db) >
          std::max(0.1, std::abs(job.gain_db) * 0.02)) {
      fail(job.id + ": camera readback does not match requested values");
      continue;
    }

    auto read_retry = [&](cv::Mat & image, std::chrono::steady_clock::time_point & ts,
                          json & info, int timeout_ms) {
      for (int attempt = 0; attempt < 3; ++attempt) {
        if (camera.read_for(image, ts, info, std::chrono::milliseconds(timeout_ms)) &&
            !image.empty()) {
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      return false;
    };

    for (int i = 0; i < settle_frames; ++i) {
      cv::Mat warm;
      std::chrono::steady_clock::time_point warm_t;
      json warm_meta;
      read_retry(warm, warm_t, warm_meta, 1000);
    }

    cv::Mat first;
    std::chrono::steady_clock::time_point first_t;
    json first_meta;
    if (!read_retry(first, first_t, first_meta, 2000)) {
      fail(job.id + ": no frame after settle (3 attempts)");
      continue;
    }

    const fs::path video_rel = fs::path("videos") / (job.id + ".avi");
    const fs::path frame_dir_rel = fs::path("videos") / job.id;
    fs::create_directories(package / frame_dir_rel);
    const bool save_lossless = yaml["save_lossless"] && yaml["save_lossless"].as<bool>();

    const std::string capture_started_at = now_iso();
    std::vector<json> frame_stats;
    cv::Mat frame = first;
    std::chrono::steady_clock::time_point t = first_t;
    json meta = first_meta;

    int captured = 0;
    bool capture_ok = true;
    for (int i = 0; i < frames_per_capture; ++i) {
      if (i > 0) {
        if (!read_retry(frame, t, meta, 1000)) {
          capture_ok = false;
          fail(job.id + ": frame read failed at " + std::to_string(i) + " (3 attempts)");
          break;
        }
      }
      {
        char frame_name[32];
        std::snprintf(frame_name, sizeof(frame_name), "frame_%04d.jpg", i);
        std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 85};
        cv::imwrite((package / frame_dir_rel / frame_name).string(), frame, params);
        if (save_lossless) {
          char png_name[32];
          std::snprintf(png_name, sizeof(png_name), "frame_%04d.png", i);
          cv::imwrite((package / frame_dir_rel / png_name).string(), frame);
        }
      }
      ++captured;
      cv::Mat gray;
      cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
      cv::Scalar mean, stddev;
      cv::meanStdDev(gray, mean, stddev);
      double min_val = 0, max_val = 0;
      cv::minMaxLoc(gray, &min_val, &max_val);
      const double over = cv::countNonZero(gray >= 250) /
                          static_cast<double>(gray.total());
      // Sharpness on a downscaled copy: full-resolution CV_64F Sobel/Laplacian costs
      // hundreds of ms per frame in the VM and throttled acquisition to ~1.5 fps.
      cv::Mat sharp;
      cv::resize(gray, sharp, cv::Size(), 0.33, 0.33, cv::INTER_AREA);
      frame_stats.push_back(
        {{"capture_id", job.id},
         {"frame_id", i},
         {"time_s", std::chrono::duration<double>(t - first_t).count()},
         {"wall_time", now_iso()},
         {"host_receive_steady_ns", meta.value("host_receive_steady_ns", 0LL)},
         {"camera_frame_number", meta.value("camera_frame_number", 0LL)},
         {"device_timestamp_raw", meta.value("device_timestamp_raw", 0LL)},
         {"mean_brightness", mean[0]},
         {"gray_min", min_val},
         {"gray_max", max_val},
         {"gray_std", stddev[0]},
         {"overexposure_ratio", over},
         {"sharpness_laplacian", laplacian_variance(sharp)},
         {"sharpness_tenengrad", tenengrad(sharp)}});
    }
    if (!capture_ok || captured == 0) {
      fs::remove(package / video_rel);
      continue;
    }

    const double duration =
      frame_stats.size() > 1
        ? frame_stats.back()["time_s"].get<double>() - frame_stats.front()["time_s"].get<double>()
        : 0.0;
    const double actual_fps = duration > 0 ? (frame_stats.size() - 1) / duration : job.fps;
    // Encode the AVI after acquisition from the JPEG sequence: per-frame MJPG encoding
    // on the capture thread was the bottleneck (queue capacity is 1, so it throttled the
    // camera to ~1.2 fps).  JPEG-only acquisition keeps the camera at its native rate.
    cv::VideoWriter writer((package / video_rel).string(),
                           cv::VideoWriter::fourcc('M', 'J', 'P', 'G'),
                           actual_fps > 1.0 ? actual_fps : job.fps, first.size());
    if (!writer.isOpened()) {
      fail(job.id + ": cannot encode video after acquisition");
      continue;
    }
    const auto encode_start = std::chrono::steady_clock::now();
    for (int i = 0; i < captured; ++i) {
      char frame_name[32];
      std::snprintf(frame_name, sizeof(frame_name), "frame_%04d.jpg", i);
      cv::Mat recorded = cv::imread((package / frame_dir_rel / frame_name).string());
      if (!recorded.empty()) writer.write(recorded);
    }
    writer.release();
    const double encode_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - encode_start).count();
    const double video_encode_fps =
      encode_seconds > 0 ? captured / encode_seconds : 0.0;
    const double video_encode_ms =
      captured > 0 ? 1000.0 * encode_seconds / captured : 0.0;
    const double mean_brightness =
      std::accumulate(frame_stats.begin(), frame_stats.end(), 0.0,
                      [](double sum, const json & row) {
                        return sum + row["mean_brightness"].get<double>();
                      }) / frame_stats.size();
    const double mean_over =
      std::accumulate(frame_stats.begin(), frame_stats.end(), 0.0,
                      [](double sum, const json & row) {
                        return sum + row["overexposure_ratio"].get<double>();
                      }) / frame_stats.size();
    const double mean_lap =
      std::accumulate(frame_stats.begin(), frame_stats.end(), 0.0,
                      [](double sum, const json & row) {
                        return sum + row["sharpness_laplacian"].get<double>();
                      }) / frame_stats.size();
    const double mean_ten =
      std::accumulate(frame_stats.begin(), frame_stats.end(), 0.0,
                      [](double sum, const json & row) {
                        return sum + row["sharpness_tenengrad"].get<double>();
                      }) / frame_stats.size();

    const int first_frame_number = frame_stats.front().value("camera_frame_number", 0);
    const int last_frame_number = frame_stats.back().value("camera_frame_number", 0);
    double capture_fps = actual_fps;
    long long dropped_frames = 0;
    if (first_frame_number > 0 && last_frame_number > first_frame_number && duration > 0) {
      capture_fps = (last_frame_number - first_frame_number) / duration;
      dropped_frames = std::max<long long>(
        0, (last_frame_number - first_frame_number + 1) - captured);
    }
    const std::string capture_ended_at = now_iso();
    capture_frame_stats[job.id] = frame_stats;

    write_csv(package / "tables" / "image_stats" / (job.id + ".csv"),
              {"capture_id", "frame_id", "time_s", "wall_time", "host_receive_steady_ns",
               "camera_frame_number", "device_timestamp_raw", "mean_brightness", "gray_min",
               "gray_max", "gray_std", "overexposure_ratio", "sharpness_laplacian",
               "sharpness_tenengrad"},
              frame_stats);

    json record = {
      {"capture_id", job.id},
      {"video_path", video_rel.generic_string()},
      {"frame_dir", frame_dir_rel.generic_string()},
      {"camera_serial", camera_info.value("serial", "")},
      {"capture_started_at", capture_started_at},
      {"capture_ended_at", capture_ended_at},
      {"exposure_us", json_number(actual, "exposure_us")},
      {"gain_db", json_number(actual, "gain")},
      {"gamma", actual.contains("gamma") ? actual["gamma"] : json(nullptr)},
      {"white_balance_mode", actual.contains("white_balance_auto_mode")
                               ? actual["white_balance_auto_mode"] : json(nullptr)},
      {"width", actual.contains("width") ? actual["width"] : json(nullptr)},
      {"height", actual.contains("height") ? actual["height"] : json(nullptr)},
      {"actual_fps", actual_fps},
      {"capture_fps", capture_fps},
      {"delivered_fps", actual_fps},
      {"video_fps", actual_fps},
      {"video_encode_fps", video_encode_fps},
      {"video_encode_ms", video_encode_ms},
      {"dropped_frames", dropped_frames},
      {"requested_fps", job.fps},
      {"frames", captured},
      {"mean_brightness", mean_brightness},
      {"overexposure_ratio", mean_over},
      {"sharpness_laplacian", mean_lap},
      {"sharpness_tenengrad", mean_ten},
      {"capture_settings", actual},
      {"done", true}};
    capture_records[job.id] = record;
    capture_rows.push_back(record);
    save_state();
    log.info("capture done: " + job.id + " frames=" + std::to_string(captured) +
             " fps=" + std::to_string(actual_fps));
  }

  if (capture_rows.empty()) {
    fail("no successful capture; cannot run YOLO sweep");
  }

  std::string effective_yolo_config = yolo_config;
  const std::string enemy_color =
    yaml["enemy_color"] ? yaml["enemy_color"].as<std::string>() : "";
  if (!enemy_color.empty()) {
    std::ifstream source(yolo_config);
    if (source) {
      std::ostringstream text;
      std::string line;
      bool replaced = false;
      while (std::getline(source, line)) {
        if (line.rfind("enemy_color:", 0) == 0) {
          text << "enemy_color: \"" << enemy_color << "\"\n";
          replaced = true;
        } else {
          text << line << "\n";
        }
      }
      if (!replaced) text << "enemy_color: \"" << enemy_color << "\"\n";
      const fs::path effective = package / "effective_yolo.yaml";
      std::ofstream out(effective);
      out << text.str();
      out.close();
      effective_yolo_config = effective.string();
      log.info("effective enemy_color=" + enemy_color + " config=" +
               effective_yolo_config);
    }
  }

  std::map<std::string, std::pair<bool, bool>> modes;
  for (const auto & combo : combos) {
    const std::string key = std::string("t") + (combo.use_traditional ? "1" : "0") +
                            "_r" + (combo.use_roi ? "1" : "0");
    modes[key] = {combo.use_traditional, combo.use_roi};
  }
  std::map<std::string, std::unique_ptr<auto_aim::YOLO>> yolo_by_mode;
  for (const auto & [key, mode] : modes) {
    const bool use_traditional = mode.first;
    const bool use_roi = mode.second;
    std::ifstream source(effective_yolo_config);
    std::ostringstream text;
    std::string line;
    bool replaced_traditional = false;
    bool replaced_roi = false;
    while (std::getline(source, line)) {
      if (line.rfind("use_traditional:", 0) == 0) {
        text << "use_traditional: " << (use_traditional ? "true" : "false") << "\n";
        replaced_traditional = true;
      } else if (line.rfind("use_roi:", 0) == 0) {
        text << "use_roi: " << (use_roi ? "true" : "false") << "\n";
        replaced_roi = true;
      } else {
        text << line << "\n";
      }
    }
    if (!replaced_traditional) text << "use_traditional: " << (use_traditional ? "true" : "false") << "\n";
    if (!replaced_roi) text << "use_roi: " << (use_roi ? "true" : "false") << "\n";
    const fs::path mode_config = package / ("effective_yolo_" + key + ".yaml");
    {
      std::ofstream out(mode_config);
      out << text.str();
    }
    try {
      yolo_by_mode[key] = std::make_unique<auto_aim::YOLO>(mode_config.string(), false);
      log.info("YOLO mode " + key + " ready");
    } catch (const std::exception & error) {
      fail("YOLO mode " + key + " init failed: " + error.what());
    }
  }

  std::vector<json> experiment_rows;
  for (const auto & capture : capture_rows) {
    const std::string capture_id = capture.value("capture_id", "");
    const fs::path video_path = package / capture.value("video_path", "");
    if (!fs::exists(video_path)) {
      fail(capture_id + ": video missing before YOLO sweep");
      continue;
    }
    for (const auto & combo : combos) {
      const std::string experiment_id = capture_id + "_" + combo.id;
      if (experiment_records.contains(experiment_id) &&
          experiment_records[experiment_id].value("done", false) &&
          experiment_records[experiment_id].value("capture_id", "") == capture_id &&
          std::abs(json_number(experiment_records[experiment_id], "score_threshold") -
                   combo.score) < 1e-9 &&
          std::abs(json_number(experiment_records[experiment_id], "nms_threshold") -
                   combo.nms) < 1e-9 &&
          std::abs(json_number(experiment_records[experiment_id], "min_confidence") -
                   combo.min_confidence) < 1e-9 &&
          experiment_records[experiment_id].value("use_traditional", true) ==
            combo.use_traditional &&
          experiment_records[experiment_id].value("use_roi", false) == combo.use_roi) {
        experiment_rows.push_back(experiment_records[experiment_id]);
        continue;
      }
      json row = {
        {"experiment_id", experiment_id},
        {"capture_id", capture_id},
        {"video_path", capture.value("video_path", "")},
        {"camera_serial", capture.value("camera_serial", "")},
        {"exposure_us", capture["exposure_us"]},
        {"gain_db", capture["gain_db"]},
        {"gamma", capture["gamma"]},
        {"white_balance_mode", capture["white_balance_mode"]},
        {"width", capture["width"]},
        {"height", capture["height"]},
        {"actual_fps", capture["actual_fps"]},
        {"capture_started_at", capture.value("capture_started_at", "")},
        {"capture_ended_at", capture.value("capture_ended_at", "")},
        {"capture_fps", capture.value("capture_fps", capture["actual_fps"])},
        {"delivered_fps", capture.value("delivered_fps", capture["actual_fps"])},
        {"video_fps", capture.value("video_fps", capture["actual_fps"])},
        {"video_encode_fps", capture.value("video_encode_fps", 0.0)},
        {"video_encode_ms", capture.value("video_encode_ms", 0.0)},
        {"requested_fps", capture.value("requested_fps", 0.0)},
        {"dropped_frames", capture.value("dropped_frames", 0LL)},
        {"yolo_model", model_path},
        {"score_threshold", combo.score},
        {"nms_threshold", combo.nms},
        {"min_confidence", combo.min_confidence},
        {"use_traditional", combo.use_traditional},
        {"use_roi", combo.use_roi},
        {"roi", combo.use_roi && yolo_yaml["roi"]
                  ? std::to_string(yolo_yaml["roi"]["x"].as<int>()) + "," +
                      std::to_string(yolo_yaml["roi"]["y"].as<int>()) + "," +
                      std::to_string(yolo_yaml["roi"]["width"].as<int>()) + "," +
                      std::to_string(yolo_yaml["roi"]["height"].as<int>())
                  : "full"},
        {"mean_brightness", capture["mean_brightness"]},
        {"overexposure_ratio", capture["overexposure_ratio"]},
        {"sharpness_laplacian", capture["sharpness_laplacian"]},
        {"sharpness_tenengrad", capture["sharpness_tenengrad"]},
        {"precision", nullptr},
        {"recall", nullptr},
        {"f1", nullptr},
        {"corner_error", nullptr},
        {"gt_available", false},
        {"experiment_status", "RUNNING"},
        {"failure_reason", ""}};

      const std::string mode_key = std::string("t") + (combo.use_traditional ? "1" : "0") +
                                   "_r" + (combo.use_roi ? "1" : "0");
      auto mode_it = yolo_by_mode.find(mode_key);
      auto_aim::YOLO * yolo =
        mode_it == yolo_by_mode.end() ? nullptr : mode_it->second.get();
      if (!yolo) {
        row["experiment_status"] = "FAILED";
        row["failure_reason"] = "YOLO mode not initialized: " + mode_key;
        experiment_records[experiment_id] = row;
        experiment_rows.push_back(row);
        save_state();
        continue;
      }

      cv::VideoCapture video(video_path.string());
      if (!video.isOpened()) {
        row["experiment_status"] = "FAILED";
        row["failure_reason"] = "video open failed";
        experiment_records[experiment_id] = row;
        experiment_rows.push_back(row);
        save_state();
        continue;
      }

      yolo->set_thresholds(static_cast<float>(combo.score), static_cast<float>(combo.nms),
                           combo.min_confidence);
      std::vector<json> detections;
      std::vector<json> frame_metrics;
      std::vector<json> roi_rows;
      RoiAccumulator roi_acc;
      std::vector<double> confidences;
      std::vector<int> plate_counts;  // 每帧检出的装甲板数，用于多板指标
      std::vector<double> inference_ms;
      std::vector<double> pnp_errors;
      int pnp_attempts = 0;
      int pnp_valid = 0;
      const auto frame_meta_it = capture_frame_stats.find(capture_id);
      const std::vector<json> * capture_meta =
        frame_meta_it == capture_frame_stats.end() ? nullptr : &frame_meta_it->second;
      int frame_index = 0;
      int frames_processed = 0;
      int empty_frames = 0;
      cv::Mat frame;
      while (video.read(frame)) {
        if (frame.empty()) break;
        if (frame_step > 1 && frame_index % frame_step != 0) {
          ++frame_index;
          continue;
        }
        const auto start = std::chrono::steady_clock::now();
        std::list<auto_aim::Armor> armors;
        try {
          armors = yolo->detect(frame, frame_index);
        } catch (const std::exception & error) {
          row["experiment_status"] = "FAILED";
          row["failure_reason"] = std::string("YOLO inference failed: ") + error.what();
          break;
        }
        const double elapsed =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
            .count();
        inference_ms.push_back(elapsed);
        ++frames_processed;
        if (armors.empty()) ++empty_frames;
        plate_counts.push_back(static_cast<int>(armors.size()));
        double frame_conf_sum = 0;
        int detection_index = 0;
        for (const auto & armor : armors) {
          confidences.push_back(armor.confidence);
          frame_conf_sum += armor.confidence;
          const auto pnp_result = pnp.solve(armor.points, armor.type);
          ++pnp_attempts;
          if (pnp_result.ok) pnp_errors.push_back(pnp_result.error_px);
          if (pnp_result.valid) ++pnp_valid;
          json detection = {
            {"experiment_id", experiment_id},
            {"capture_id", capture_id},
            {"frame_id", frame_index},
            {"detection_id", detection_index++},
            {"confidence", armor.confidence},
            {"name", auto_aim::ARMOR_NAMES.at(static_cast<std::size_t>(armor.name))},
            {"color", auto_aim::COLORS.at(static_cast<std::size_t>(armor.color))},
            {"type", auto_aim::ARMOR_TYPES.at(static_cast<std::size_t>(armor.type))},
            {"bbox_x", armor.box.x},
            {"bbox_y", armor.box.y},
            {"bbox_w", armor.box.width},
            {"bbox_h", armor.box.height}};
          for (std::size_t k = 0; k < armor.points.size() && k < 4; ++k) {
            detection["x" + std::to_string(k + 1)] = armor.points[k].x;
            detection["y" + std::to_string(k + 1)] = armor.points[k].y;
          }
          detection["pnp_valid"] = pnp_result.ok && pnp_result.valid;
          if (pnp_result.ok) {
            for (int k = 0; k < 4; ++k) {
              detection["pnp_x" + std::to_string(k + 1)] = pnp_result.points[k].x;
              detection["pnp_y" + std::to_string(k + 1)] = pnp_result.points[k].y;
            }
            detection["pnp_error_px"] = pnp_result.error_px;
            detection["pnp_tx"] = pnp_result.tx;
            detection["pnp_ty"] = pnp_result.ty;
            detection["pnp_tz"] = pnp_result.tz;
          }
          detections.push_back(detection);
        }
        if (!armors.empty()) {
          cv::Mat gray_frame;
          cv::cvtColor(frame, gray_frame, cv::COLOR_BGR2GRAY);
          cv::Rect primary = armors.front().box;
          for (const auto & armor : armors) {
            if (armor.box.area() > primary.area()) primary = armor.box;
          }
          int roi_detection_id = 0;
          for (const auto & armor : armors) {
            const int current_id = roi_detection_id++;
            const int other_detections =
              current_id == 0 ? static_cast<int>(armors.size() - 1) : 0;
            roi_rows.push_back(roi_metric_row(
              experiment_id, capture_id, frame_index, current_id, armor, frame, gray_frame,
              primary, other_detections, roi_acc));
          }
        }

        json frame_metric = {
          {"experiment_id", experiment_id},
          {"capture_id", capture_id},
          {"frame_id", frame_index},
          {"detections", static_cast<int>(armors.size())},
          {"mean_confidence", armors.empty() ? json(nullptr) : json(frame_conf_sum / armors.size())},
          {"inference_ms", elapsed}};
        if (capture_meta && frame_index < static_cast<int>(capture_meta->size())) {
          const auto & meta = capture_meta->at(frame_index);
          for (const char * key : {"time_s", "wall_time", "host_receive_steady_ns",
                                   "camera_frame_number", "device_timestamp_raw"}) {
            if (meta.contains(key)) frame_metric[key] = meta[key];
          }
        }
        frame_metrics.push_back(frame_metric);
        ++frame_index;
      }
      video.release();

      if (row["experiment_status"] == "FAILED") {
        experiment_records[experiment_id] = row;
        experiment_rows.push_back(row);
        save_state();
        continue;
      }

      const double mean_conf =
        confidences.empty()
          ? 0.0
          : std::accumulate(confidences.begin(), confidences.end(), 0.0) / confidences.size();
      const double empty_ratio =
        frames_processed > 0 ? static_cast<double>(empty_frames) / frames_processed : 1.0;
      row["mean_confidence"] = confidences.empty() ? json(nullptr) : json(mean_conf);
      row["median_confidence"] = confidences.empty() ? json(nullptr) : json(median(confidences));
      row["empty_detection_ratio"] = empty_ratio;
      row["inference_mean_ms"] =
        inference_ms.empty() ? json(nullptr) : json(std::accumulate(
          inference_ms.begin(), inference_ms.end(), 0.0) / inference_ms.size());
      row["inference_p95_ms"] =
        inference_ms.empty() ? json(nullptr) : json(percentile(inference_ms, 0.95));
      row["frame_count"] = frames_processed;
      row["detection_count"] = static_cast<int>(confidences.size());
      row["pnp_attempts"] = pnp_attempts;
      row["pnp_valid_count"] = pnp_valid;
      row["pnp_valid_ratio"] =
        pnp_attempts > 0 ? json(static_cast<double>(pnp_valid) / pnp_attempts) : json(nullptr);
      row["pnp_mean_error_px"] =
        pnp_errors.empty()
          ? json(nullptr)
          : json(std::accumulate(pnp_errors.begin(), pnp_errors.end(), 0.0) / pnp_errors.size());
      row["inference_fps"] = inference_ms.empty()
                               ? json(nullptr)
                               : json(1000.0 / (std::accumulate(
                                                   inference_ms.begin(), inference_ms.end(), 0.0) /
                                               inference_ms.size()));
      auto roi_average = [](double sum, int count) -> json {
        return count > 0 ? json(sum / count) : json(nullptr);
      };
      row["armor_mean_brightness"] =
        roi_average(roi_acc.armor_brightness, roi_acc.armor_count);
      row["armor_contrast"] = roi_average(roi_acc.armor_contrast, roi_acc.armor_count);
      row["armor_sharpness"] = roi_average(roi_acc.armor_sharpness, roi_acc.armor_count);
      row["left_lightbar_saturation"] =
        roi_average(roi_acc.left_saturation, roi_acc.lightbar_count);
      row["left_lightbar_edge"] = roi_average(roi_acc.left_edge, roi_acc.lightbar_count);
      row["right_lightbar_saturation"] =
        roi_average(roi_acc.right_saturation, roi_acc.lightbar_count);
      row["right_lightbar_edge"] = roi_average(roi_acc.right_edge, roi_acc.lightbar_count);
      row["corner_sharpness"] = roi_average(roi_acc.corner_sharpness, roi_acc.corner_count);
      row["corner_edge"] = roi_average(roi_acc.corner_edge, roi_acc.corner_count);
      row["background_noise"] =
        roi_average(roi_acc.background_noise, roi_acc.background_frames);
      row["background_detections"] =
        roi_average(roi_acc.background_detections, roi_acc.background_frames);
      // 多板指标：不再用"有无 1 个检出"，改为"每帧 >=2 块板的占比"+"多板连续性"。
      int multi_frames = 0;
      int run_max = 0;
      int streak5_frames = 0;
      {
        int run = 0;
        std::vector<int> run_lengths;
        for (std::size_t i = 0; i < plate_counts.size(); ++i) {
          if (plate_counts[i] >= 2) {
            ++run;
            ++multi_frames;
          } else if (run > 0) {
            run_lengths.push_back(run);
            if (run > run_max) run_max = run;
            run = 0;
          }
        }
        if (run > 0) {
          run_lengths.push_back(run);
          if (run > run_max) run_max = run;
        }
        for (int length : run_lengths)
          if (length >= 5) streak5_frames += length;
      }
      const double multi_plate_rate =
        frames_processed > 0 ? static_cast<double>(multi_frames) / frames_processed : 0.0;
      const double multi_plate_streak5_rate =
        frames_processed > 0 ? static_cast<double>(streak5_frames) / frames_processed : 0.0;
      row["multi_plate_frames"] = multi_frames;
      row["multi_plate_rate"] = multi_plate_rate;
      row["multi_plate_run_max"] = run_max;
      row["multi_plate_streak5_frames"] = streak5_frames;
      row["multi_plate_streak5_rate"] = multi_plate_streak5_rate;
      const double detection_rate = 1.0 - empty_ratio;
      row["detection_positive"] = !confidences.empty();
      // 2027-12 指标：多板覆盖(0.6) + 多板连续性(0.4)。无 GT，不做精度评价。
      row["objective_score"] = 0.6 * multi_plate_rate + 0.4 * multi_plate_streak5_rate;
      row["experiment_status"] = "SUCCESS";

      write_csv(package / "tables" / "detections" / (experiment_id + ".csv"),
                {"experiment_id", "capture_id", "frame_id", "detection_id", "confidence", "name",
                 "color", "type", "bbox_x", "bbox_y", "bbox_w", "bbox_h", "x1", "y1", "x2", "y2",
                 "x3", "y3", "x4", "y4",
                 "pnp_valid", "pnp_x1", "pnp_y1", "pnp_x2", "pnp_y2", "pnp_x3", "pnp_y3",
                 "pnp_x4", "pnp_y4", "pnp_error_px", "pnp_tx", "pnp_ty", "pnp_tz"},
                detections);
      write_csv(package / "tables" / "frame_metrics" / (experiment_id + ".csv"),
                {"experiment_id", "capture_id", "frame_id", "detections", "mean_confidence",
                 "inference_ms", "time_s", "wall_time", "host_receive_steady_ns",
                 "camera_frame_number", "device_timestamp_raw"},
                frame_metrics);
      write_csv(package / "tables" / "roi_metrics" / (experiment_id + ".csv"),
                {"experiment_id", "capture_id", "frame_id", "detection_id",
                 "armor_mean_brightness", "armor_contrast", "armor_sharpness",
                 "left_lightbar_saturation", "left_lightbar_edge", "right_lightbar_saturation",
                 "right_lightbar_edge", "corner_sharpness", "corner_edge", "background_noise",
                 "background_detections"},
                roi_rows);

      row["done"] = true;
      experiment_records[experiment_id] = row;
      experiment_rows.push_back(row);
      save_state();
      log.info("experiment done: " + experiment_id + " frames=" +
               std::to_string(frames_processed) + " detections=" +
               std::to_string(confidences.size()) + " objective=" +
               std::to_string(row["objective_score"].get<double>()));
    }
  }

  // Rankings are computed only over successful experiments.
  std::vector<json> ranked;
  for (auto & row : experiment_rows) {
    if (row.value("experiment_status", "") == "SUCCESS") ranked.push_back(row);
  }
  std::sort(ranked.begin(), ranked.end(), [](const json & a, const json & b) {
    return json_number(a, "objective_score") > json_number(b, "objective_score");
  });
  for (std::size_t i = 0; i < ranked.size(); ++i) ranked[i]["rank"] = static_cast<int>(i + 1);

  // Write all experiment rows (ranked first, then failures) with ranks copied back.
  std::vector<json> output_rows;
  for (const auto & row : ranked) output_rows.push_back(row);
  for (auto & row : experiment_rows) {
    if (row.value("experiment_status", "") != "SUCCESS") {
      row["rank"] = nullptr;
      output_rows.push_back(row);
    }
  }

  std::vector<json> capture_output;
  for (const auto & capture : capture_rows) capture_output.push_back(capture);

  // Concatenate per-capture/per-experiment CSV fragments.
  auto concat_csv = [](const fs::path & dir, const fs::path & out, const std::string & header) {
    std::ofstream target(out);
    target << header << '\n';
    std::vector<fs::path> files;
    for (const auto & entry : fs::directory_iterator(dir)) {
      if (entry.is_regular_file() && entry.path().extension() == ".csv") files.push_back(entry.path());
    }
    std::sort(files.begin(), files.end());
    for (const auto & file : files) {
      std::ifstream source(file);
      std::string line;
      bool first = true;
      while (std::getline(source, line)) {
        if (first) {
          first = false;
          continue;
        }
        if (!line.empty()) target << line << '\n';
      }
    }
  };
  concat_csv(package / "tables" / "image_stats", package / "tables" / "image_stats.csv",
             "capture_id,frame_id,time_s,wall_time,host_receive_steady_ns,camera_frame_number,"
             "device_timestamp_raw,mean_brightness,gray_min,gray_max,gray_std,"
             "overexposure_ratio,sharpness_laplacian,sharpness_tenengrad");
  concat_csv(package / "tables" / "frame_metrics", package / "tables" / "frame_metrics.csv",
             "experiment_id,capture_id,frame_id,detections,mean_confidence,inference_ms,"
             "time_s,wall_time,host_receive_steady_ns,camera_frame_number,device_timestamp_raw");
  concat_csv(package / "tables" / "roi_metrics", package / "tables" / "roi_metrics.csv",
             "experiment_id,capture_id,frame_id,detection_id,armor_mean_brightness,armor_contrast,"
             "armor_sharpness,left_lightbar_saturation,left_lightbar_edge,"
             "right_lightbar_saturation,right_lightbar_edge,corner_sharpness,corner_edge,"
             "background_noise,background_detections");
  concat_csv(package / "tables" / "detections", package / "tables" / "detections.csv",
             "experiment_id,capture_id,frame_id,detection_id,confidence,name,color,type,"
             "bbox_x,bbox_y,bbox_w,bbox_h,x1,y1,x2,y2,x3,y3,x4,y4,"
             "pnp_valid,pnp_x1,pnp_y1,pnp_x2,pnp_y2,pnp_x3,pnp_y3,pnp_x4,pnp_y4,"
             "pnp_error_px,pnp_tx,pnp_ty,pnp_tz");

  write_csv(package / "tables" / "capture_parameters.csv",
            {"capture_id", "video_path", "camera_serial", "capture_started_at",
             "capture_ended_at", "exposure_us", "gain_db", "gamma", "white_balance_mode", "width",
             "height", "actual_fps", "capture_fps", "delivered_fps", "video_fps",
             "video_encode_fps", "video_encode_ms", "requested_fps", "dropped_frames", "frames",
             "mean_brightness", "overexposure_ratio", "sharpness_laplacian",
             "sharpness_tenengrad"},
            capture_output);
  write_csv(package / "tables" / "recognition_parameters.csv",
            {"recognition_id", "score_threshold", "nms_threshold", "min_confidence",
             "use_traditional", "use_roi"},
            [&]() {
              std::vector<json> rows;
              for (const auto & combo : combos) {
                rows.push_back({{"recognition_id", combo.id},
                                {"score_threshold", combo.score},
                                {"nms_threshold", combo.nms},
                                {"min_confidence", combo.min_confidence},
                                {"use_traditional", combo.use_traditional},
                                {"use_roi", combo.use_roi}});
              }
              return rows;
            }());

  const std::vector<std::string> all_header = {
    "experiment_id", "capture_id", "capture_started_at", "video_path", "camera_serial",
    "exposure_us", "gain_db", "gamma", "white_balance_mode", "width", "height", "actual_fps",
    "capture_fps", "delivered_fps", "video_fps", "video_encode_fps", "video_encode_ms",
    "requested_fps", "dropped_frames", "yolo_model",
    "score_threshold", "nms_threshold", "min_confidence", "use_traditional", "use_roi",
    "roi", "mean_brightness",
    "overexposure_ratio", "sharpness_laplacian", "sharpness_tenengrad",
    "armor_mean_brightness", "armor_contrast", "armor_sharpness", "left_lightbar_saturation",
    "left_lightbar_edge", "right_lightbar_saturation", "right_lightbar_edge", "corner_sharpness",
    "corner_edge", "background_noise", "background_detections", "mean_confidence",
    "median_confidence", "empty_detection_ratio", "detection_positive", "multi_plate_frames",
    "multi_plate_rate", "multi_plate_run_max", "multi_plate_streak5_frames",
    "multi_plate_streak5_rate", "precision", "recall",
    "f1", "corner_error", "inference_mean_ms", "inference_p95_ms", "inference_fps",
    "pnp_attempts", "pnp_valid_count", "pnp_valid_ratio", "pnp_mean_error_px",
    "objective_score", "rank", "gt_available", "experiment_status", "failure_reason"};
  write_csv(package / "tables" / "all_experiments.csv", all_header, output_rows);

  const bool gt_available = fs::exists(package / "annotations" / "ground_truth.json");
  write_json(package / "annotations" / "ground_truth.json",
             {{"gt_available", false},
              {"reason", "no ground-truth annotation was provided to Auto_debug"},
              {"boxes", json::array()}});

  json ranking = json::array();
  for (const auto & row : ranked) {
    ranking.push_back({{"rank", row["rank"]},
                       {"experiment_id", row["experiment_id"]},
                       {"capture_id", row["capture_id"]},
                       {"objective_score", row["objective_score"]},
                       {"multi_plate_rate", row["multi_plate_rate"]},
                       {"multi_plate_streak5_rate", row["multi_plate_streak5_rate"]},
                       {"multi_plate_run_max", row["multi_plate_run_max"]},
                       {"mean_confidence", row["mean_confidence"]},
                       {"empty_detection_ratio", row["empty_detection_ratio"]}});
  }
  write_json(package / "results" / "ranking.json", ranking);
  const int positive_experiments = static_cast<int>(std::count_if(
    experiment_rows.begin(), experiment_rows.end(), [](const json & row) {
      return row.value("experiment_status", "") == "SUCCESS" &&
             row.value("detection_positive", false);
    }));
  write_json(package / "results" / "metrics.json",
             {{"experiments_total", experiment_rows.size()},
              {"experiments_success", ranked.size()},
              {"experiments_failed", experiment_rows.size() - ranked.size()},
              {"captures_requested", captures.size()},
              {"captures_done", capture_rows.size()},
              {"gt_available", false},
              {"detection_positive_experiments", positive_experiments},
              {"coverage_note",
               "full configured grid unless a non-zero max_captures/max_experiments budget was "
               "set; skipped values are listed in parameter_space.json"},
              {"objective_definition",
               "0.6*multi_plate_rate + 0.4*multi_plate_streak5_rate; multi_plate_rate = "
               "fraction of frames with >=2 armor detections, streak5_rate = fraction of "
               "frames inside >=5-frame consecutive multi-plate runs; no GT, so "
               "precision/recall/F1 are null"},
              {"note",
               "no ground truth: precision/recall/F1/corner_error are not computed; "
               "objective favours multi-plate coverage and continuity (tracking-relevant), "
               "not raw detection count or confidence"}});
  const bool has_positive =
    !ranked.empty() && ranked.front().value("objective_score", 0.0) > 0.0;
  if (has_positive) {
    write_json(package / "results" / "best_parameters.json",
               {{"experiment_id", ranked.front()["experiment_id"]},
                {"capture_id", ranked.front()["capture_id"]},
                {"objective_score", ranked.front()["objective_score"]},
                {"camera", {{"exposure_us", ranked.front()["exposure_us"]},
                            {"gain_db", ranked.front()["gain_db"]}}},
                {"yolo", {{"score_threshold", ranked.front()["score_threshold"]},
                          {"nms_threshold", ranked.front()["nms_threshold"]},
                          {"min_confidence", ranked.front()["min_confidence"]},
                          {"use_traditional", ranked.front()["use_traditional"]},
                          {"use_roi", ranked.front()["use_roi"]}}},
                {"gt_available", false},
                {"ranking_basis",
                 "multi-plate coverage + continuity objective (0.6*multi_plate_rate + "
                 "0.4*multi_plate_streak5_rate); no GT accuracy"}});
  } else {
    write_json(package / "results" / "best_parameters.json",
               {{"experiment_id", nullptr},
                {"reason",
                 "no detection-positive experiment: every capture had zero armor detections; "
                 "check scene/lighting/aim, not just parameter ranking"}});
  }

  {
    std::ofstream best_yaml(package / "results" / "best_parameters.yaml");
    best_yaml << std::setprecision(10);
    best_yaml << "# Auto_debug best candidate (complete source values)\n";
    if (has_positive) {
      const auto & best = ranked.front();
      const double exposure_us = json_number(best, "exposure_us");
      best_yaml << "experiment_id: " << best["experiment_id"].get<std::string>() << "\n";
      best_yaml << "capture_id: " << best["capture_id"].get<std::string>() << "\n";
      best_yaml << "\ncamera:\n";
      best_yaml << "  exposure_us: " << exposure_us << "\n";
      best_yaml << "  exposure_ms: " << exposure_us / 1000.0 << "\n";
      best_yaml << "  gain_db: " << json_number(best, "gain_db") << "\n";
      best_yaml << "\nyolo:\n";
      best_yaml << "  score_threshold: " << json_number(best, "score_threshold") << "\n";
      best_yaml << "  nms_threshold: " << json_number(best, "nms_threshold") << "\n";
      best_yaml << "  min_confidence: " << json_number(best, "min_confidence") << "\n";
      best_yaml << "  use_traditional: "
                << (best.value("use_traditional", false) ? "true" : "false") << "\n";
      best_yaml << "  use_roi: " << (best.value("use_roi", false) ? "true" : "false") << "\n";
      best_yaml << "  enemy_color: \"" << enemy_color << "\"\n";
      best_yaml << "  roi: \"" << best.value("roi", "full") << "\"\n";
    } else {
      best_yaml << "best_available: false\n";
      best_yaml << "reason: no detection-positive experiment\n";
    }
    best_yaml.close();

    std::ofstream patch(package / "results" / "best_standard3_patch.yaml");
    patch << std::setprecision(10);
    patch << "# Only keys currently read by standard3.yaml/YOLOV5.\n";
    patch << "# exposure unit in standard3.yaml is milliseconds.\n";
    if (has_positive) {
      const auto & best = ranked.front();
      patch << "exposure_ms: " << json_number(best, "exposure_us") / 1000.0 << "\n";
      patch << "gain: " << json_number(best, "gain_db") << "\n";
      patch << "min_confidence: " << json_number(best, "min_confidence") << "\n";
      patch << "use_traditional: "
            << (best.value("use_traditional", false) ? "true" : "false") << "\n";
      patch << "use_roi: " << (best.value("use_roi", false) ? "true" : "false") << "\n";
      patch << "enemy_color: \"" << enemy_color << "\"\n";
      patch << "# score_threshold/nms_threshold are NOT read by standard3 YOLOV5;\n";
      patch << "# add constructor support or call set_thresholds() to apply them.\n";
      patch << "# best score_threshold: " << json_number(best, "score_threshold") << "\n";
      patch << "# best nms_threshold: " << json_number(best, "nms_threshold") << "\n";
    } else {
      patch << "best_available: false\n";
    }
    patch.close();
  }

  // Restore the exact camera settings captured before the sweep.
  const bool restore_exposure =
    camera.set_exposure_us(json_number(initial_settings, "exposure_us",
                                       initial_exposure_ms * 1000.0));
  const bool restore_gain =
    camera.set_gain_db(json_number(initial_settings, "gain", initial_gain));
  const auto final_settings = camera.settings();
  const bool restore_ok = restore_exposure && restore_gain;
  if (!restore_ok) {
    fail("CAMERA RESTORE FAILED: could not restore initial exposure/gain; check camera manually");
  } else {
    log.info("camera settings restored: " + final_settings.dump());
  }

  json parameter_space = {
    {"requested_exposure_us", yaml_numbers(yaml["exposure_us"])},
    {"requested_gain_db", yaml_numbers(yaml["gain_db"])},
    {"executed_exposure_us", exposures},
    {"executed_gain_db", gains},
    {"skipped_exposure_us", skipped_exposures},
    {"skipped_gain_db", skipped_gains},
    {"fine_levels", fine_levels},
    {"requested_combinations", scores.size() * nms_values.size() * min_confidences.size() *
                                  traditional_modes.size() * roi_modes.size()},
    {"executed_combinations", combos.size()},
    {"budget", {{"max_captures", max_captures}, {"max_experiments", max_experiments}}},
    {"skipped_recognition_combination_indices", skipped_scores},
    {"search_mode", "full configured grid when max_* is 0; uniform budget sampling otherwise; skipped values are listed"}};
  write_json(package / "parameter_space.json", parameter_space);

  write_json(package / "manifest.json",
             {{"schema", "auto_debug_package"},
              {"version", 1},
              {"package_id", package_id},
              {"created_at", now_iso()},
              {"camera_connected", true},
              {"camera", {{"serial", camera_info["serial"]},
                          {"model", camera_info["model"]},
                          {"width", camera_info["width"]},
                          {"height", camera_info["height"]}}},
              {"model", {{"name", yolo_name}, {"path", model_path},
                         {"sha256", file_hash(model_path)}}},
              {"counts", {{"captures_requested", captures.size()},
                          {"captures_done", capture_rows.size()},
                          {"experiments_total", experiment_rows.size()},
                          {"experiments_success", ranked.size()}}},
              {"gt_available", false},
              {"paths", {{"videos", "videos/"}, {"raw", "raw/"}, {"tables", "tables/"},
                         {"results", "results/"}, {"logs", "logs/"}}},
              {"camera_restore", {{"ok", restore_ok}, {"settings", final_settings}}},
              {"simulation", nullptr},
              {"experiment_status", "SUCCESS"}});

  // XLSX (stdlib Python exporter) and ZIP.
  const fs::path exporter = fs::current_path() / "tools" / "export_xlsx.py";
  if (fs::exists(exporter)) {
    const std::string command = "python3 \"" + exporter.string() + "\" \"" +
                                package.string() + "\" >> \"" +
                                (package / "logs" / "auto_debug.log").string() + "\" 2>&1";
    const int rc = std::system(command.c_str());
    if (rc != 0) fail("XLSX export failed with exit code " + std::to_string(rc));
  } else {
    fail("XLSX exporter not found: " + exporter.string());
  }

  write_json(package / "logs" / "failures.json", failures);
  const std::string zip_command = "cd \"" + fs::absolute(output_root).string() + "\" && zip -qr \"" +
                                  package_id + ".zip\" \"" + package_id + "\"";
  if (std::system(zip_command.c_str()) != 0) {
    log.error("ZIP creation failed; package directory remains usable");
  }

  log.info("Auto_debug finished: " + (fs::absolute(package).string()));
  std::cout << "\nPACKAGE: " << fs::absolute(package).string() << "\n";
  std::cout << "ZIP: " << (fs::absolute(output_root) / (package_id + ".zip")).string() << "\n";
  return 0;
}
