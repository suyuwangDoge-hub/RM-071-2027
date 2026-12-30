#include "yolov5.hpp"

#include <fmt/chrono.h>
#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/inference_device.hpp"

#include <filesystem>
#include <chrono>
#include <stdexcept>

#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
namespace
{
using Clock = std::chrono::steady_clock;
double milliseconds(Clock::time_point begin, Clock::time_point end)
{
  return std::chrono::duration<double, std::milli>(end - begin).count();
}
nlohmann::json points_json(const std::vector<cv::Point2f> & points, cv::Point2f offset = {})
{
  auto result = nlohmann::json::array();
  for (const auto & p : points) result.push_back({p.x + offset.x, p.y + offset.y});
  return result;
}
constexpr std::size_t candidate_limit = 512;
}  // namespace

void YOLOV5::set_diagnostics(bool enabled)
{
  diagnostics_enabled_ = enabled;
  diagnostics_ = nullptr;
}

YOLOV5::YOLOV5(const std::string & config_path, bool debug, InferenceRole role)
: debug_(debug), detector_(config_path, false)
{
  auto yaml = YAML::LoadFile(config_path);

  model_path_ = yaml["yolov5_model_path"].as<std::string>();
  device_ = yaml["device"].as<std::string>();
  binary_threshold_ = yaml["threshold"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  if (yaml["score_threshold"]) score_threshold_ = yaml["score_threshold"].as<float>();
  if (yaml["nms_threshold"]) nms_threshold_ = yaml["nms_threshold"].as<float>();
  int x = 0, y = 0, width = 0, height = 0;
  x = yaml["roi"]["x"].as<int>();
  y = yaml["roi"]["y"].as<int>();
  width = yaml["roi"]["width"].as<int>();
  height = yaml["roi"]["height"].as<int>();
  use_roi_ = yaml["use_roi"].as<bool>();
  use_traditional_ = yaml["use_traditional"].as<bool>();
  roi_ = cv::Rect(x, y, width, height);
  offset_ = cv::Point2f(x, y);

  save_path_ = "imgs";
  std::filesystem::create_directory(save_path_);
  // MultiThreadDetector owns the compiled model and all async requests.
  if (role == InferenceRole::postprocess_only) return;
  auto model = core_.read_model(model_path_);
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();

  input.tensor()
    .set_element_type(ov::element::u8)
    .set_shape({1, 640, 640, 3})
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);

  input.model().set_layout("NCHW");

  input.preprocess()
    .convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB)
    .scale(255.0);

  model = ppp.build();
  device_ = initialize_inference(
    device_, yaml["npu_cpu_fallback"].as<bool>(false), [&](const std::string & device) {
      compiled_model_ = core_.compile_model(
        model, device, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
    });
}

std::list<Armor> YOLOV5::detect(const cv::Mat & raw_img, int frame_count)
{
  if (!compiled_model_) throw std::logic_error("YOLOV5 initialized for postprocessing only");
  const auto detection_start = Clock::now();
  if (raw_img.empty()) {
    if (diagnostics_enabled_) diagnostics_ = {{"available", false}, {"reason", "empty_image"}};
    tools::logger()->warn("Empty img!, camera drop!");
    return std::list<Armor>();
  }

  cv::Mat bgr_img;
  if (use_roi_) {
    if (roi_.width == -1) {  // -1 表示该维度不裁切
      roi_.width = raw_img.cols;
    }
    if (roi_.height == -1) {  // -1 表示该维度不裁切
      roi_.height = raw_img.rows;
    }
    bgr_img = raw_img(roi_);
  } else {
    bgr_img = raw_img;
  }

  auto x_scale = static_cast<double>(640) / bgr_img.rows;
  auto y_scale = static_cast<double>(640) / bgr_img.cols;
  auto scale = std::min(x_scale, y_scale);
  auto h = static_cast<int>(bgr_img.rows * scale);
  auto w = static_cast<int>(bgr_img.cols * scale);

  // preproces
  auto input = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  auto roi = cv::Rect(0, 0, w, h);
  cv::resize(bgr_img, input(roi), {w, h});
  ov::Tensor input_tensor(ov::element::u8, {1, 640, 640, 3}, input.data);

  // infer
  const auto inference_start = Clock::now();
  auto infer_request = compiled_model_.create_infer_request();
  infer_request.set_input_tensor(input_tensor);
  infer_request.infer();
  const auto postprocess_start = Clock::now();

  // postprocess
  auto output_tensor = infer_request.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  if (output_shape.size() != 3 || output_shape[0] != 1 || output_shape[2] < 22) {
    throw std::runtime_error("YOLOV5 expected output [1, rows, >=22]");
  }
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());

  auto armors = parse(scale, output, raw_img, frame_count);
  if (diagnostics_enabled_) {
    const auto end = Clock::now();
    diagnostics_["network_output_shape"] = output_shape;
    // 2026-12-06：把 ROI / letterbox 的实际输入信息记下来（调 ROI 与坐标还原时要用）
    diagnostics_["input"] = {
      {"use_roi", use_roi_},
      {"roi",
       {{"x", roi_.x}, {"y", roi_.y}, {"width", roi_.width}, {"height", roi_.height}}},
      {"offset", {{"x", offset_.x}, {"y", offset_.y}}},
      {"scale", scale},
      {"letterbox", {{"width", w}, {"height", h}}},
      {"source", {{"width", raw_img.cols}, {"height", raw_img.rows}}}};
    diagnostics_["timing_ms"]["preprocess"] = milliseconds(detection_start, inference_start);
    diagnostics_["timing_ms"]["inference"] = milliseconds(inference_start, postprocess_start);
    diagnostics_["timing_ms"]["postprocess"] = milliseconds(postprocess_start, end);
    diagnostics_["detection_start_steady_ns"] = std::chrono::duration_cast<std::chrono::nanoseconds>(detection_start.time_since_epoch()).count();
    diagnostics_["detection_end_steady_ns"] = std::chrono::duration_cast<std::chrono::nanoseconds>(end.time_since_epoch()).count();
  }
  return armors;
}

std::list<Armor> YOLOV5::parse(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  const auto begin = Clock::now();
  if (!std::isfinite(scale) || scale <= 0 || output.type() != CV_32FC1 || output.cols < 22) {
    throw std::invalid_argument("YOLOV5 postprocess requires positive scale and float rows with 22 columns");
  }
  if (diagnostics_enabled_) {
    diagnostics_ = {
      {"available", true}, {"model", "yolov5"}, {"frame_id", frame_count},
      {"score_semantics", "sigmoid_objectness_column_8"},
      {"class_color_semantics", "argmax of separate raw outputs; not multiplied into objectness"},
      {"keypoint_confidence", nullptr},
    {"candidate_stage", "objectness >= " + std::to_string(score_threshold_) +
                          " before NMS; not all network rows"},
      {"corners_order", "existing parser order: output columns (0,1),(6,7),(4,5),(2,3)"},
      {"output_shape", {output.rows, output.cols}}, {"network_output_shape", nullptr},
      {"thresholds", {{"objectness", score_threshold_}, {"nms_iou", nms_threshold_}, {"min_confidence_exclusive", min_confidence_}}},
      {"counts", {{"network_rows", output.rows}, {"objectness_pass", 0}, {"nms_keep", 0}, {"after_name_confidence", 0}, {"valid_armors", 0}, {"rejected_name", 0}, {"rejected_confidence", 0}, {"rejected_type", 0}}},
      {"candidates", nlohmann::json::array()}, {"candidate_limit", candidate_limit},
      {"candidates_truncated", 0},
      {"timing_ms", {{"preprocess", nullptr}, {"inference", nullptr}, {"postprocess", nullptr}}},
      {"detection_start_steady_ns", nullptr}, {"detection_end_steady_ns", nullptr}
    };
  }
  // Four corner pairs, objectness logit, four color scores, nine class scores.
  std::vector<int> color_ids, num_ids;
  std::vector<float> confidences;
  std::vector<cv::Rect> boxes;
  std::vector<std::vector<cv::Point2f>> armors_key_points;
  for (int r = 0; r < output.rows; r++) {
    double score = output.at<float>(r, 8);
    score = sigmoid(score);

    if (score < score_threshold_) continue;

    std::vector<cv::Point2f> armor_key_points;

    //颜色和类别独热向量
    cv::Mat color_scores = output.row(r).colRange(9, 13);     //color
    cv::Mat classes_scores = output.row(r).colRange(13, 22);  //num
    cv::Point class_id, color_id;
    int _class_id, _color_id;
    double score_color, score_num;
    cv::minMaxLoc(classes_scores, NULL, &score_num, NULL, &class_id);
    cv::minMaxLoc(color_scores, NULL, &score_color, NULL, &color_id);
    _class_id = class_id.x;
    _color_id = color_id.x;

    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 0) / scale, output.at<float>(r, 1) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 6) / scale, output.at<float>(r, 7) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 4) / scale, output.at<float>(r, 5) / scale));
    armor_key_points.push_back(
      cv::Point2f(output.at<float>(r, 2) / scale, output.at<float>(r, 3) / scale));

    float min_x = armor_key_points[0].x;
    float max_x = armor_key_points[0].x;
    float min_y = armor_key_points[0].y;
    float max_y = armor_key_points[0].y;

    for (int i = 1; i < armor_key_points.size(); i++) {
      if (armor_key_points[i].x < min_x) min_x = armor_key_points[i].x;
      if (armor_key_points[i].x > max_x) max_x = armor_key_points[i].x;
      if (armor_key_points[i].y < min_y) min_y = armor_key_points[i].y;
      if (armor_key_points[i].y > max_y) max_y = armor_key_points[i].y;
    }

    cv::Rect rect(min_x, min_y, max_x - min_x, max_y - min_y);

    if (diagnostics_enabled_ && confidences.size() < candidate_limit) {
      const auto offset = use_roi_ ? offset_ : cv::Point2f();
      diagnostics_["candidates"].push_back({
        {"output_row", r}, {"candidate_index", confidences.size()},
        {"color_id", _color_id}, {"num_id", _class_id}, {"yolo_score", score},
        {"class_raw_max", score_num}, {"color_raw_max", score_color},
        {"bbox_xywh", {rect.x + offset.x, rect.y + offset.y, static_cast<float>(rect.width), static_cast<float>(rect.height)}},
        {"corners_raw", points_json(armor_key_points, offset)}, {"corners_refined", nullptr},
        {"corner_scores", nullptr}, {"status", "rejected"},
        {"reason", static_cast<float>(score) <= score_threshold_ ? "nms_score_threshold" : "nms_suppressed"}
      });
    }

    color_ids.emplace_back(_color_id);
    num_ids.emplace_back(_class_id);
    boxes.emplace_back(rect);
    confidences.emplace_back(score);
    armors_key_points.emplace_back(armor_key_points);
  }

  std::vector<int> indices;
  cv::dnn::NMSBoxes(boxes, confidences, score_threshold_, nms_threshold_, indices);

  if (diagnostics_enabled_) {
    diagnostics_["counts"]["objectness_pass"] = confidences.size();
    diagnostics_["counts"]["below_objectness_threshold"] = output.rows - confidences.size();
    diagnostics_["counts"]["nms_keep"] = indices.size();
    diagnostics_["counts"]["nms_rejected"] = confidences.size() - indices.size();
    diagnostics_["candidates_truncated"] = confidences.size() - diagnostics_["candidates"].size();
  }

  std::list<Armor> armors;
  for (const auto & i : indices) {
    if (use_roi_) {
      armors.emplace_back(
        color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i], offset_);
    } else {
      armors.emplace_back(color_ids[i], num_ids[i], confidences[i], boxes[i], armors_key_points[i]);
    }
  }

  tmp_img_ = bgr_img;
  std::size_t nms_index = 0;
  std::size_t after_name_confidence = 0, rejected_name = 0, rejected_confidence = 0, rejected_type = 0;
  for (auto it = armors.begin(); it != armors.end();) {
    const auto candidate_index = static_cast<std::size_t>(indices[nms_index++]);
    nlohmann::json * candidate = diagnostics_enabled_ && candidate_index < candidate_limit
      ? &diagnostics_["candidates"][candidate_index] : nullptr;
    if (!check_name(*it)) {
      const bool invalid_name = it->name == ArmorName::not_armor;
      if (invalid_name) ++rejected_name;
      else ++rejected_confidence;
      if (candidate) (*candidate)["reason"] = invalid_name ? "not_armor_class" : "below_min_confidence";
      it = armors.erase(it);
      continue;
    }

    ++after_name_confidence;

    if (!check_type(*it)) {
      ++rejected_type;
      if (candidate) (*candidate)["reason"] = "class_size_mismatch";
      it = armors.erase(it);
      continue;
    }
    // 使用传统方法二次矫正角点
    bool refinement_succeeded = false;
    if (use_traditional_) refinement_succeeded = detector_.detect(*it, bgr_img);

    if (candidate) {
      (*candidate)["status"] = "kept";
      (*candidate)["reason"] = nullptr;
      (*candidate)["name"] = ARMOR_NAMES[it->name];
      (*candidate)["color"] = COLORS[it->color];
      (*candidate)["type"] = ARMOR_TYPES[it->type];
      (*candidate)["corners_refined"] = points_json(it->points);
      (*candidate)["traditional_refinement_requested"] = use_traditional_;
      (*candidate)["traditional_refinement_succeeded"] = use_traditional_
        ? nlohmann::json(refinement_succeeded) : nlohmann::json(nullptr);
      (*candidate)["corners_changed"] = (*candidate)["corners_raw"] != (*candidate)["corners_refined"];
    }

    it->center_norm = get_center_norm(bgr_img, it->center);
    ++it;
  }

  if (debug_) draw_detections(bgr_img, armors, frame_count);

  if (diagnostics_enabled_) {
    diagnostics_["counts"]["after_name_confidence"] = after_name_confidence;
    diagnostics_["counts"]["valid_armors"] = armors.size();
    diagnostics_["counts"]["rejected_name"] = rejected_name;
    diagnostics_["counts"]["rejected_confidence"] = rejected_confidence;
    diagnostics_["counts"]["rejected_type"] = rejected_type;
    diagnostics_["timing_ms"]["postprocess"] = milliseconds(begin, Clock::now());
  }

  return armors;
}

bool YOLOV5::check_name(const Armor & armor) const
{
  auto name_ok = armor.name != ArmorName::not_armor;
  auto confidence_ok = armor.confidence > min_confidence_;

  // 保存不确定的图案，用于神经网络的迭代
  // if (name_ok && !confidence_ok) save(armor);

  return name_ok && confidence_ok;
}

bool YOLOV5::check_type(const Armor & armor) const
{
  auto name_ok = (armor.type == ArmorType::small)
                   ? (armor.name != ArmorName::one && armor.name != ArmorName::base)
                   : (armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
                      armor.name != ArmorName::outpost);

  // 保存异常的图案，用于神经网络的迭代
  // if (!name_ok) save(armor);

  return name_ok;
}

cv::Point2f YOLOV5::get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const
{
  auto h = bgr_img.rows;
  auto w = bgr_img.cols;
  return {center.x / w, center.y / h};
}

void YOLOV5::draw_detections(
  const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const
{
  auto detection = img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 255, 255});
  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {} {} {}", armor.confidence, COLORS[armor.color], ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
    tools::draw_points(detection, armor.points, {0, 255, 0});
    tools::draw_text(detection, info, armor.center, {0, 255, 0});
  }

  if (use_roi_) {
    cv::Scalar green(0, 255, 0);
    cv::rectangle(detection, roi_, green, 2);
  }
  cv::resize(detection, detection, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
  cv::imshow("detection", detection);
  
}

void YOLOV5::save(const Armor & armor) const
{
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  auto img_path = fmt::format("{}/{}_{}.jpg", save_path_, armor.name, file_name);
  cv::imwrite(img_path, tmp_img_);
}

double YOLOV5::sigmoid(double x)
{
  if (x > 0)
    return 1.0 / (1.0 + exp(-x));
  else
    return exp(x) / (1.0 + exp(x));
}

std::list<Armor> YOLOV5::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return parse(scale, output, bgr_img, frame_count);
}

}  // namespace auto_aim
