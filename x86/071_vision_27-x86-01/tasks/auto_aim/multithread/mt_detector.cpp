#include "mt_detector.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace auto_aim
{
namespace multithread
{

MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool debug)
: yolo_(config_path, debug)
{
  auto yaml = YAML::LoadFile(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();
  auto model_path = yaml[yolo_name + "_model_path"].as<std::string>();
  device_ = yaml["device"].as<std::string>();

  auto model = core_.read_model(model_path);
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();

  input.tensor()
    .set_element_type(ov::element::u8)
    .set_shape({1, 640, 640, 3})  // TODO
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);

  input.model().set_layout("NCHW");

  input.preprocess()
    .convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB)
    // .resize(ov::preprocess::ResizeAlgorithm::RESIZE_LINEAR)
    .scale(255.0);

  model = ppp.build();
  compiled_model_ = core_.compile_model(
    model, device_, ov::hint::performance_mode(ov::hint::PerformanceMode::THROUGHPUT));

  tools::logger()->info("[MultiThreadDetector] initialized !");
}

void MultiThreadDetector::set_diagnostics(bool enabled)
{
  diagnostics_enabled_ = enabled;
  yolo_.set_diagnostics(enabled);
}

nlohmann::json MultiThreadDetector::diagnostics() const
{
  return {{"push_attempts", push_attempts_.load()}, {"accepted", accepted_.load()},
          {"queue_dropped_frames", queue_dropped_.load()}, {"empty_input_rejected", empty_rejected_.load()},
          {"processed_frames", processed_.load()}, {"queue_capacity", 16}, {"queue_policy", "drop_newest"}};
}

MultiThreadDetector::~MultiThreadDetector()
{
  // Requests borrow input pixels, so join inference before freeing pending packets.
  auto wait = [](PendingFrame & packet) {
    try { packet.request.wait(); }
    catch (const std::exception & error) {
      tools::logger()->error("[MultiThreadDetector] finishing inference: {}", error.what());
    }
  };
  if (active_) wait(*active_);
  while (!queue_.empty()) {
    auto packet = queue_.pop();
    wait(packet);
  }
}

void MultiThreadDetector::push(cv::Mat img, std::chrono::steady_clock::time_point timestamp)
{
  push_frame(std::move(img), timestamp, legacy_frame_id_++, nullptr);
}

bool MultiThreadDetector::push_frame(
  cv::Mat img, std::chrono::steady_clock::time_point timestamp,
  std::uint64_t frame_id, nlohmann::json camera_metadata)
{
  ++push_attempts_;
  if (img.empty()) { ++empty_rejected_; return false; }
  if (img.type() != CV_8UC3) throw std::invalid_argument("Async detector requires an 8-bit BGR image");

  PendingFrame packet;
  packet.preprocess_start = std::chrono::steady_clock::now();
  packet.image = img.clone();
  packet.timestamp = timestamp;
  packet.frame_id = frame_id;
  packet.camera_metadata = std::move(camera_metadata);
  packet.scale = std::min(640.0 / img.rows, 640.0 / img.cols);
  auto height = static_cast<int>(img.rows * packet.scale);
  auto width = static_cast<int>(img.cols * packet.scale);

  packet.input = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::resize(packet.image, packet.input(cv::Rect(0, 0, width, height)), {width, height});
  packet.request = compiled_model_.create_infer_request();
  ov::Tensor input_tensor(ov::element::u8, {1, 640, 640, 3}, packet.input.data);
  packet.request.set_input_tensor(input_tensor);
  packet.submitted = std::chrono::steady_clock::now();
  packet.request.start_async();
  packet.async_start_return = std::chrono::steady_clock::now();
  if (!queue_.try_push(packet)) {
    packet.request.wait();
    return false;
  }
  ++accepted_;
  return true;
}

MultiThreadDetector::DebugFrame MultiThreadDetector::complete(
  PendingFrame & packet, std::chrono::steady_clock::time_point wait_complete)
{
  const auto postprocess_start = std::chrono::steady_clock::now();
  auto output_tensor = packet.request.get_output_tensor();
  const auto output_shape = output_tensor.get_shape();
  if (output_shape.size() != 3 || output_shape[0] != 1 ||
      output_tensor.get_element_type() != ov::element::f32)
    throw std::runtime_error("Async detector requires float output with shape [1, rows, columns]");
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());
  const int diagnostic_frame_id = packet.frame_id <= static_cast<std::uint64_t>(std::numeric_limits<int>::max())
    ? static_cast<int>(packet.frame_id) : -1;
  auto armors = yolo_.postprocess(packet.scale, output, packet.image, diagnostic_frame_id);
  const auto end = std::chrono::steady_clock::now();
  nlohmann::json diagnostic = nullptr;
  if (diagnostics_enabled_) {
    diagnostic = yolo_.diagnostics();
    if (!diagnostic.is_object()) diagnostic = {{"available", false}, {"reason", "model_postprocess_diagnostics_unavailable"}};
    auto milliseconds = [](auto begin, auto finish) {
      return std::chrono::duration<double, std::milli>(finish - begin).count();
    };
    auto ns = [](auto t) {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
    };
    diagnostic["frame_id"] = packet.frame_id;
    diagnostic["network_output_shape"] = output_shape;
    // 2026-12-06：ROI / letterbox / 输入尺寸（调 ROI 和坐标还原时用）
    {
      const auto roi = yolo_.roi();
      const auto offset = yolo_.offset();
      diagnostic["input"] = {
        {"use_roi", yolo_.use_roi()},
        {"roi", {{"x", roi.x}, {"y", roi.y}, {"width", roi.width}, {"height", roi.height}}},
        {"offset", {{"x", offset.x}, {"y", offset.y}}},
        {"scale", packet.scale},
        {"source", {{"width", packet.image.cols}, {"height", packet.image.rows}}}};
    }
    diagnostic["detection_start_steady_ns"] = ns(packet.preprocess_start);
    diagnostic["detection_end_steady_ns"] = ns(end);
    diagnostic["async_submit_steady_ns"] = ns(packet.submitted);
    diagnostic["async_start_return_steady_ns"] = ns(packet.async_start_return);
    diagnostic["queue_dequeue_steady_ns"] = ns(packet.dequeued);
    diagnostic["wait_complete_steady_ns"] = ns(wait_complete);
    diagnostic["inference_timing_definition"] = "submission-to-observed-wait-completion includes queue residence; pure kernel duration unavailable";
    diagnostic["timing_ms"]["preprocess"] = milliseconds(packet.preprocess_start, packet.submitted);
    diagnostic["timing_ms"]["inference"] = nullptr;
    diagnostic["timing_ms"]["async_start_call"] = milliseconds(packet.submitted, packet.async_start_return);
    diagnostic["timing_ms"]["queue_residence"] = milliseconds(packet.async_start_return, packet.dequeued);
    diagnostic["timing_ms"]["async_submission_to_wait_completion"] = milliseconds(packet.submitted, wait_complete);
    diagnostic["timing_ms"]["postprocess"] = milliseconds(postprocess_start, end);
  }
  ++processed_;
  return {std::move(packet.image), std::move(armors), packet.timestamp, packet.frame_id,
          std::move(packet.camera_metadata), std::move(diagnostic)};
}

bool MultiThreadDetector::read_frame(DebugFrame & frame, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  if (!active_) {
    PendingFrame packet;
    if (!queue_.pop_for(packet, timeout)) return false;
    packet.dequeued = std::chrono::steady_clock::now();
    active_ = std::move(packet);
  }
  auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
    deadline - std::chrono::steady_clock::now());
  remaining = std::max(remaining, std::chrono::milliseconds::zero());
  if (!active_->request.wait_for(remaining)) return false;
  frame = complete(*active_, std::chrono::steady_clock::now());
  active_.reset();
  return true;
}

MultiThreadDetector::DebugFrame MultiThreadDetector::blocking_read()
{
  if (!active_) {
    active_ = queue_.pop();
    active_->dequeued = std::chrono::steady_clock::now();
  }
  active_->request.wait();
  auto frame = complete(*active_, std::chrono::steady_clock::now());
  active_.reset();
  return frame;
}

std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> MultiThreadDetector::pop()
{
  auto frame = blocking_read();
  return {std::move(frame.armors), frame.timestamp};
}

std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point>
MultiThreadDetector::debug_pop()
{
  auto frame = blocking_read();
  return {std::move(frame.image), std::move(frame.armors), frame.timestamp};
}

}  // namespace multithread

}  // namespace auto_aim
