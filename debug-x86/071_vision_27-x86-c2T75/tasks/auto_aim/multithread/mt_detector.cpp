#include "mt_detector.hpp"
#ifdef T75_AX650
#include "ax_request.hpp"
#endif

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <functional>
#include <limits>
#include <stdexcept>
#include <thread>

namespace auto_aim
{
namespace multithread
{

namespace
{
class OpenVinoInferenceRequest final : public AsyncInferenceRequest
{
public:
  explicit OpenVinoInferenceRequest(ov::InferRequest request) : request_(std::move(request)) {}

  void set_input(const cv::Mat & input) override
  {
    request_.set_input_tensor(ov::Tensor(ov::element::u8, {1, 640, 640, 3}, input.data));
  }

  void start_async() override { request_.start_async(); }

  bool wait_for(std::chrono::milliseconds timeout) override { return request_.wait_for(timeout); }

  void wait() override { request_.wait(); }

  void cancel() override { request_.cancel(); }

  cv::Mat output() override
  {
    output_tensor_ = request_.get_output_tensor();
    const auto shape = output_tensor_.get_shape();
    if (shape.size() != 3 || shape[0] != 1 ||
        output_tensor_.get_element_type() != ov::element::f32)
      throw std::runtime_error("Async detector requires float output with shape [1, rows, columns]");
    return cv::Mat(shape[1], shape[2], CV_32F, output_tensor_.data());
  }

private:
  ov::InferRequest request_;
  ov::Tensor output_tensor_;
};
}  // namespace

MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool debug,
                                         unsigned request_count)
: yolo_(config_path, debug)
{
  if (request_count < 1 || request_count > 2)
    throw std::invalid_argument("infer_request_count must be 1 or 2");
  auto yaml = YAML::LoadFile(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();
  auto model_path = yaml[yolo_name + "_model_path"].as<std::string>();
  device_ = yaml["device"].as<std::string>();

  if (device_ == "AX650") {
#ifdef T75_AX650
    if (yolo_name != "yolov5") throw std::invalid_argument("AX650 requires T75 yolov5");
    const auto path = yaml["ax_model_path"].as<std::string>();
    for (unsigned i = 0; i < request_count; ++i) {
      auto slot = std::make_unique<RequestSlot>();
      slot->request = std::make_unique<AxRequest>(path);
      slots_.push_back(std::move(slot));
    }
    tools::logger()->info("[MultiThreadDetector] AX650 NPU: {} requests={}", path, request_count);
    return;
#else
    throw std::runtime_error("AX650 backend not built, configure T75_AX_INCLUDE");
#endif
  }
  core_ = std::make_unique<ov::Core>();
  auto model = core_->read_model(model_path);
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
  compiled_model_ = core_->compile_model(
    model, device_, ov::hint::performance_mode(ov::hint::PerformanceMode::THROUGHPUT));
  for (unsigned i = 0; i < request_count; ++i) {
    auto slot = std::make_unique<RequestSlot>();
    slot->request = std::make_unique<OpenVinoInferenceRequest>(compiled_model_.create_infer_request());
    slots_.push_back(std::move(slot));
  }

  tools::logger()->info("[MultiThreadDetector] initialized !");
}

MultiThreadDetector::MultiThreadDetector(
  std::unique_ptr<AsyncInferenceRequest> request, std::unique_ptr<YOLOBase> yolo)
: yolo_(std::move(yolo))
{
  if (!request) throw std::invalid_argument("AsyncInferenceRequest must not be null");
  auto slot = std::make_unique<RequestSlot>();
  slot->request = std::move(request);
  slots_.push_back(std::move(slot));
}

MultiThreadDetector::MultiThreadDetector(
  std::vector<std::unique_ptr<AsyncInferenceRequest>> requests,
  std::unique_ptr<YOLOBase> yolo)
: yolo_(std::move(yolo))
{
  if (requests.empty() || requests.size() > 2)
    throw std::invalid_argument("Fake inference requires one or two requests");
  for (auto & request : requests) {
    if (!request) throw std::invalid_argument("AsyncInferenceRequest must not be null");
    auto slot = std::make_unique<RequestSlot>();
    slot->request = std::move(request);
    slots_.push_back(std::move(slot));
  }
}

void MultiThreadDetector::set_diagnostics(bool enabled)
{
  diagnostics_enabled_ = enabled;
  yolo_.set_diagnostics(enabled);
}

nlohmann::json MultiThreadDetector::diagnostics() const
{
  std::scoped_lock lock(consumer_mutex_, pending_mutex_);
  const auto pending_count = pending_ ? 1 : 0;
  std::size_t active_count = 0, inflight_count = 0, counted_inflight = 0, completed_ready = 0;
  nlohmann::json request_states = nlohmann::json::array();
  for (const auto & slot : slots_) {
    if (!slot) {
      request_states.push_back({{"state", "quarantined"}, {"frame_id", nullptr}});
      continue;
    }
    if (slot->active) ++active_count;
    if (slot->state == RequestSlot::State::running ||
        slot->state == RequestSlot::State::error_draining) {
      ++inflight_count;
      if (slot->start_counted) ++counted_inflight;
    }
    if (slot->state == RequestSlot::State::completed) ++completed_ready;
    const char * state = slot->state == RequestSlot::State::idle ? "idle" :
      slot->state == RequestSlot::State::running ? "running" :
      slot->state == RequestSlot::State::completed ? "completed" : "error_draining";
    request_states.push_back({{"state", state},
      {"frame_id", slot->active ? nlohmann::json(slot->active->frame_id) : nlohmann::json(nullptr)}});
  }
  const auto started = inference_started_.load();
  const auto completed = inference_completed_.load();
  const auto failures = inference_failures_.load();
  const auto processed = processed_.load();
  const auto push_unaccounted = static_cast<std::int64_t>(push_attempts_.load()) -
    static_cast<std::int64_t>(accepted_.load()) - static_cast<std::int64_t>(empty_rejected_.load()) -
    static_cast<std::int64_t>(invalid_type_rejected_.load()) -
    static_cast<std::int64_t>(clone_failures_.load()) -
    static_cast<std::int64_t>(stopped_rejected_.load());
  const auto slot_unaccounted = static_cast<std::int64_t>(accepted_.load()) -
    static_cast<std::int64_t>(pending_replaced_.load()) - static_cast<std::int64_t>(started) -
    static_cast<std::int64_t>(request_setup_failures_.load()) -
    static_cast<std::int64_t>(inference_start_failures_.load()) -
    static_cast<std::int64_t>(preprocess_failures_.load()) -
    static_cast<std::int64_t>(stop_pending_unprocessed_.load()) - pending_count;
  const auto inference_unaccounted = static_cast<std::int64_t>(started) -
    static_cast<std::int64_t>(completed) - static_cast<std::int64_t>(failures) -
    static_cast<std::int64_t>(counted_inflight) -
    static_cast<std::int64_t>(stop_unresolved_started_.load()) -
    static_cast<std::int64_t>(stop_cancelled_started_.load());
  const auto completion_unaccounted = static_cast<std::int64_t>(completed) -
    static_cast<std::int64_t>(processed) - static_cast<std::int64_t>(postprocess_failures_.load()) -
    static_cast<std::int64_t>(stale_result_dropped_.load()) -
    static_cast<std::int64_t>(stop_completed_unprocessed_.load()) -
    static_cast<std::int64_t>(completed_ready);
  return {
    {"push_attempts", push_attempts_.load()}, {"accepted", accepted_.load()},
    {"slot_published_frames", accepted_.load()},
    {"pending_replaced_frames", pending_replaced_.load()},
    {"queue_dropped_frames", pending_replaced_.load()},
    {"empty_input_rejected", empty_rejected_.load()},
    {"invalid_type_rejected", invalid_type_rejected_.load()},
    {"input_clone_failures", clone_failures_.load()},
    {"stopped_input_rejected", stopped_rejected_.load()},
    {"preprocess_failures", preprocess_failures_.load()},
    {"request_input_setup_failures", request_setup_failures_.load()},
    {"inference_start_attempts", inference_start_attempts_.load()},
    {"inference_started_frames", started}, {"inference_start_failures", inference_start_failures_.load()},
    {"inference_completed_frames", completed}, {"inference_failed_frames", failures},
    {"postprocess_failed_frames", postprocess_failures_.load()},
    {"processed_frames", processed}, {"pending_depth", pending_count},
    {"active_frame", active_count != 0}, {"active_request_count", active_count},
    {"completed_ready_count", completed_ready}, {"inference_inflight", inflight_count != 0},
    {"inference_inflight_count", inflight_count}, {"request_states", request_states},
    {"late_result_dropped_frames", stale_result_dropped_.load()},
    {"observed_out_of_order_completions", observed_out_of_order_.load()},
    {"request_wait_exceptions", wait_exceptions_.load()},
    {"stop_unresolved_requests", stop_unresolved_requests_.load()},
    {"stop_unresolved_started_frames", stop_unresolved_started_.load()},
    {"stop_cancelled_started_frames", stop_cancelled_started_.load()},
    {"stop_pending_unprocessed_frames", stop_pending_unprocessed_.load()},
    {"stop_active_unprocessed_frames", stop_active_unprocessed_.load()},
    {"stop_completed_unprocessed_frames", stop_completed_unprocessed_.load()},
    {"stopping", stopping_}, {"shutdown_complete", shutdown_complete_}, {"queue_capacity", 1},
    {"queue_policy", "latest_pending_overwrite"}, {"infer_request_count", slots_.size()},
    {"push_unaccounted_frames", push_unaccounted},
    {"slot_unaccounted_frames", slot_unaccounted},
    {"inference_unaccounted_frames", inference_unaccounted},
    {"completion_unaccounted_frames", completion_unaccounted}};
}

MultiThreadDetector::~MultiThreadDetector() { shutdown(); }

void MultiThreadDetector::shutdown()
{
  const auto shutdown_start = std::chrono::steady_clock::now();
  const auto thread_id = std::hash<std::thread::id>{}(std::this_thread::get_id());
  tools::logger()->info("[detector.shutdown] event=enter step=stop_and_clear_pending thread_id_hash={}",
                        thread_id);
  std::lock_guard<std::mutex> shutdown_lock(shutdown_mutex_);
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    if (shutdown_complete_) {
      tools::logger()->info("[detector.shutdown] event=complete state=already_shutdown thread_id_hash={}",
                            thread_id);
      return;
    }
    stopping_ = true;
    if (pending_) {
      ++stop_pending_unprocessed_;
      pending_.reset();
    }
  }
  pending_ready_.notify_all();

  {
    // read_frame is the sole consumer. Shutdown waits before releasing each
    // zero-copy input buffer; an unprovably live request is quarantined.
    std::lock_guard<std::mutex> consumer_lock(consumer_mutex_);
    for (auto & owned : slots_) {
      if (!owned || !owned->active) continue;
      auto & slot = *owned;
      ++stop_active_unprocessed_;
      if (slot.state == RequestSlot::State::completed) {
        ++stop_completed_unprocessed_;
        clear_slot(slot);
        continue;
      }
      const auto wait_start = std::chrono::steady_clock::now();
      tools::logger()->info(
        "[detector.shutdown] event=enter step=infer_request_wait frame_id={} thread_id_hash={}",
        slot.active->frame_id, thread_id);
      bool quiescent = false, cancelled = false, failed_wait = false;
      try { quiescent = slot.request->wait_for(std::chrono::seconds(1)); }
      catch (const std::exception & error) {
        failed_wait = true;
        tools::logger()->error("[detector.shutdown] wait_for frame {}: {}",
                               slot.active->frame_id, error.what());
      }
      catch (...) {
        failed_wait = true;
        tools::logger()->error("[detector.shutdown] wait_for frame {}: unknown error",
                               slot.active->frame_id);
      }
      if (!quiescent) {
        try { slot.request->cancel(); cancelled = true; }
        catch (const std::exception & error) {
          tools::logger()->error("[detector.shutdown] cancel frame {}: {}",
                                 slot.active->frame_id, error.what());
        }
        try { slot.request->wait(); quiescent = true; }
        catch (const std::exception & error) {
          tools::logger()->error("[detector.shutdown] wait after cancel frame {}: {}",
                                 slot.active->frame_id, error.what());
        }
        catch (...) {
          tools::logger()->error("[detector.shutdown] wait after cancel frame {}: unknown error",
                                 slot.active->frame_id);
        }
      }
      if (!quiescent) {
        // Keep the request and its pointed-to cv::Mat input together until
        // process exit. Releasing either here could be a use-after-free.
        ++stop_unresolved_requests_;
        if (slot.start_counted) ++stop_unresolved_started_;
        tools::logger()->critical(
          "[detector.shutdown] frame_id={} unresolved request quarantined with input buffer",
          slot.active->frame_id);
        owned.release();
        continue;
      }
      slot.active->wait_complete = std::chrono::steady_clock::now();
      if (slot.state == RequestSlot::State::running && !cancelled && !failed_wait) {
        ++inference_completed_;
        ++stop_completed_unprocessed_;
      } else if (slot.start_counted &&
                 (slot.state == RequestSlot::State::error_draining || failed_wait)) {
        ++inference_failures_;
      } else if (slot.start_counted) {
        ++stop_cancelled_started_;
      }
      tools::logger()->info(
        "[detector.shutdown] event=complete step=infer_request_wait frame_id={} duration_ms={} thread_id_hash={}",
        slot.active->frame_id, std::chrono::duration<double, std::milli>(
          slot.active->wait_complete - wait_start).count(), thread_id);
      clear_slot(slot);
    }
  }

  std::lock_guard<std::mutex> lock(pending_mutex_);
  shutdown_complete_ = stop_unresolved_requests_.load() == 0;
  tools::logger()->info(
    "[detector.shutdown] event=complete duration_ms={} thread_id_hash={}",
    std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - shutdown_start).count(), thread_id);
}

void MultiThreadDetector::clear_slot(RequestSlot & slot)
{
  slot.active.reset();
  slot.state = RequestSlot::State::idle;
  slot.start_counted = false;
  slot.wait_error_seen = false;
}

void MultiThreadDetector::push(cv::Mat img, std::chrono::steady_clock::time_point timestamp)
{
  push_frame(std::move(img), timestamp, legacy_frame_id_++, nullptr);
}

bool MultiThreadDetector::push_frame(
  cv::Mat img, std::chrono::steady_clock::time_point timestamp,
  std::uint64_t frame_id, nlohmann::json camera_metadata)
{
  const auto push_received = std::chrono::steady_clock::now();
  ++push_attempts_;
  if (img.empty()) { ++empty_rejected_; return false; }
  if (img.type() != CV_8UC3) { ++invalid_type_rejected_; return false; }

  PendingFrame packet;
  packet.push_received = push_received;
  packet.clone_start = std::chrono::steady_clock::now();
  try {
    packet.image = img.clone();
  } catch (...) {
    ++clone_failures_;
    return false;
  }
  if (packet.image.empty()) { ++clone_failures_; return false; }
  packet.clone_end = std::chrono::steady_clock::now();
  packet.timestamp = timestamp;
  packet.frame_id = frame_id;
  packet.camera_metadata = std::move(camera_metadata);

  std::optional<PendingFrame> replaced;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    if (stopping_) {
      ++stopped_rejected_;
      return false;
    }
    if (pending_) {
      replaced = std::move(pending_);
      ++pending_replaced_;
    }
    pending_ = std::move(packet);
    pending_->published = std::chrono::steady_clock::now();
    ++accepted_;
  }
  pending_ready_.notify_one();
  return true;
}

MultiThreadDetector::DebugFrame MultiThreadDetector::complete(
  PendingFrame & packet, AsyncInferenceRequest & request, std::size_t slot_index)
{
  packet.postprocess_start = std::chrono::steady_clock::now();
  auto output = request.output();
  if (output.empty() || output.dims != 2 || output.type() != CV_32F)
    throw std::runtime_error("Async detector requires a nonempty float output matrix");
  const nlohmann::json output_shape = {1, output.rows, output.cols};
  const int diagnostic_frame_id = packet.frame_id <= static_cast<std::uint64_t>(std::numeric_limits<int>::max())
    ? static_cast<int>(packet.frame_id) : -1;
  auto armors = yolo_.postprocess(packet.scale, output, packet.image, diagnostic_frame_id);
  packet.postprocess_end = std::chrono::steady_clock::now();
  auto milliseconds = [](auto begin, auto finish) {
    return std::chrono::duration<double, std::milli>(finish - begin).count();
  };
  auto ns = [](auto t) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
  };
  nlohmann::json diagnostic = nullptr;
  if (diagnostics_enabled_) {
    diagnostic = yolo_.diagnostics();
    if (!diagnostic.is_object()) diagnostic = {{"available", false}, {"reason", "model_postprocess_diagnostics_unavailable"}};
    diagnostic["frame_id"] = packet.frame_id;
    diagnostic["infer_request_slot"] = slot_index;
    diagnostic["camera_frame_number"] = packet.camera_metadata.is_object() &&
      packet.camera_metadata.contains("camera_frame_number") ?
      packet.camera_metadata.at("camera_frame_number") : nlohmann::json(nullptr);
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
    diagnostic["host_receive_steady_ns"] = ns(packet.timestamp);
    diagnostic["push_received_steady_ns"] = ns(packet.push_received);
    diagnostic["image_clone_start_steady_ns"] = ns(packet.clone_start);
    diagnostic["image_clone_end_steady_ns"] = ns(packet.clone_end);
    diagnostic["pending_enqueue_steady_ns"] = ns(packet.published);
    diagnostic["pending_dequeue_steady_ns"] = ns(packet.dequeued);
    diagnostic["preprocess_start_steady_ns"] = ns(packet.preprocess_start);
    diagnostic["preprocess_end_steady_ns"] = ns(packet.preprocess_end);
    diagnostic["inference_start_steady_ns"] = ns(packet.submitted);
    diagnostic["async_submit_steady_ns"] = ns(packet.submitted);
    diagnostic["request_input_setup_start_steady_ns"] = ns(packet.input_setup_start);
    diagnostic["request_input_setup_complete_steady_ns"] = ns(packet.input_setup_complete);
    diagnostic["start_async_call_start_steady_ns"] = ns(packet.async_start_call_start);
    diagnostic["async_start_return_steady_ns"] = ns(packet.async_start_return);
    diagnostic["inference_complete_steady_ns"] = ns(packet.wait_complete);
    diagnostic["postprocess_start_steady_ns"] = ns(packet.postprocess_start);
    diagnostic["postprocess_end_steady_ns"] = ns(packet.postprocess_end);
    diagnostic["pending_wait_ms"] = milliseconds(packet.published, packet.dequeued);
    diagnostic["frame_age_at_inference_start_ms"] = milliseconds(packet.timestamp, packet.submitted);
    diagnostic["frame_age_at_inference_complete_ms"] = milliseconds(packet.timestamp, packet.wait_complete);
    diagnostic["inference_timing_definition"] = "host submission-to-wait completion; includes runtime scheduling and is not kernel-only";
    diagnostic["timing_ms"]["pending_wait"] = milliseconds(packet.published, packet.dequeued);
    diagnostic["timing_ms"]["preprocess"] = milliseconds(packet.preprocess_start, packet.preprocess_end);
    diagnostic["timing_ms"]["image_clone"] = milliseconds(packet.clone_start, packet.clone_end);
    diagnostic["timing_ms"]["input_tensor_setup"] = milliseconds(packet.input_setup_start, packet.input_setup_complete);
    diagnostic["timing_ms"]["start_async_call"] = milliseconds(packet.async_start_call_start, packet.async_start_return);
    diagnostic["timing_ms"]["runtime_wait_after_start_return"] = milliseconds(packet.async_start_return, packet.wait_complete);
    diagnostic["timing_ms"]["completion_to_postprocess"] = milliseconds(packet.wait_complete, packet.postprocess_start);
    diagnostic["timing_ms"]["inference"] = nullptr;
    diagnostic["timing_ms"]["async_start_call"] = milliseconds(packet.submitted, packet.async_start_return);
    diagnostic["timing_ms"]["async_submission_to_wait_completion"] = milliseconds(packet.submitted, packet.wait_complete);
    diagnostic["timing_ms"]["postprocess"] = milliseconds(packet.postprocess_start, packet.postprocess_end);
    diagnostic["timing_schema_version"] = 3;
  }
  packet.result_ready = std::chrono::steady_clock::now();
  if (diagnostic.is_object()) {
    diagnostic["detector_result_ready_steady_ns"] = ns(packet.result_ready);
    diagnostic["timing_ms"]["push_to_pending_publish"] = milliseconds(packet.push_received, packet.published);
  }
  ++processed_;
  return {std::move(packet.image), std::move(armors), packet.timestamp, packet.frame_id,
          std::move(packet.camera_metadata), std::move(diagnostic)};
}

bool MultiThreadDetector::start_pending(RequestSlot & slot)
{
  if (slot.state != RequestSlot::State::idle) return false;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    if (stopping_ || !pending_) return false;
    slot.active = std::move(pending_);
    pending_.reset();
    slot.active->dequeued = std::chrono::steady_clock::now();
  }

  auto & packet = *slot.active;
  try {
    packet.preprocess_start = std::chrono::steady_clock::now();
    packet.scale = std::min(640.0 / packet.image.rows, 640.0 / packet.image.cols);
    const auto height = static_cast<int>(packet.image.rows * packet.scale);
    const auto width = static_cast<int>(packet.image.cols * packet.scale);
    packet.input = cv::Mat(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::resize(packet.image, packet.input(cv::Rect(0, 0, width, height)), {width, height});
    packet.preprocess_end = std::chrono::steady_clock::now();
  } catch (const std::exception & error) {
    ++preprocess_failures_;
    tools::logger()->error("[MultiThreadDetector] preprocessing frame {}: {}",
                           packet.frame_id, error.what());
    clear_slot(slot);
    return true;
  } catch (...) {
    ++preprocess_failures_;
    tools::logger()->error("[MultiThreadDetector] preprocessing frame {}: unknown error",
                           packet.frame_id);
    clear_slot(slot);
    return true;
  }

  try {
    packet.input_setup_start = std::chrono::steady_clock::now();
    slot.request->set_input(packet.input);
    packet.input_setup_complete = std::chrono::steady_clock::now();
  } catch (const std::exception & error) {
    ++request_setup_failures_;
    tools::logger()->error("[MultiThreadDetector] setting request input frame {}: {}",
                           packet.frame_id, error.what());
    clear_slot(slot);
    return true;
  } catch (...) {
    ++request_setup_failures_;
    tools::logger()->error("[MultiThreadDetector] setting request input frame {}: unknown error",
                           packet.frame_id);
    clear_slot(slot);
    return true;
  }

  try {
    packet.async_start_call_start = std::chrono::steady_clock::now();
    packet.submitted = packet.async_start_call_start;
    ++inference_start_attempts_;
    slot.request->start_async();
    packet.async_start_return = std::chrono::steady_clock::now();
    slot.start_counted = true;
    slot.state = RequestSlot::State::running;
    ++inference_started_;
  } catch (const std::exception & error) {
    ++inference_start_failures_;
    slot.state = RequestSlot::State::error_draining;
    tools::logger()->error("[MultiThreadDetector] starting inference frame {}: {}",
                           packet.frame_id, error.what());
  } catch (...) {
    ++inference_start_failures_;
    slot.state = RequestSlot::State::error_draining;
    tools::logger()->error("[MultiThreadDetector] starting inference frame {}: unknown error",
                           packet.frame_id);
  }
  return true;
}

void MultiThreadDetector::poll_requests()
{
  for (std::size_t index = 0; index < slots_.size(); ++index) {
    auto & slot = *slots_[index];
    if (slot.state != RequestSlot::State::running &&
        slot.state != RequestSlot::State::error_draining) continue;
    try {
      if (!slot.request->wait_for(std::chrono::milliseconds::zero())) continue;
      slot.active->wait_complete = std::chrono::steady_clock::now();
      if (slot.state == RequestSlot::State::error_draining) {
        if (slot.start_counted) ++inference_failures_;
        clear_slot(slot);
        continue;
      }
      ++inference_completed_;
      slot.state = RequestSlot::State::completed;
      for (const auto & other : slots_) {
        if (other.get() == &slot || !other->active ||
            other->state != RequestSlot::State::running) continue;
        if (other->active->timestamp < slot.active->timestamp) {
          ++observed_out_of_order_;
          break;
        }
      }
    } catch (const std::exception & error) {
      if (!slot.wait_error_seen) {
        ++wait_exceptions_;
        tools::logger()->error("[MultiThreadDetector] wait_for frame {}: {}",
                               slot.active->frame_id, error.what());
        slot.wait_error_seen = true;
      }
      // A throwing wait_for does not prove the request stopped. Keep both
      // request and input alive until a successful wait_for or shutdown wait.
      slot.state = RequestSlot::State::error_draining;
    } catch (...) {
      if (!slot.wait_error_seen) {
        ++wait_exceptions_;
        tools::logger()->error("[MultiThreadDetector] wait_for frame {}: unknown error",
                               slot.active->frame_id);
        slot.wait_error_seen = true;
      }
      slot.state = RequestSlot::State::error_draining;
    }
  }
}

void MultiThreadDetector::discard_stale_completed()
{
  if (!last_delivered_timestamp_) return;
  for (auto & owned : slots_) {
    auto & slot = *owned;
    if (slot.state != RequestSlot::State::completed ||
        slot.active->timestamp > *last_delivered_timestamp_) continue;
    const auto camera_number = slot.active->camera_metadata.is_object() &&
      slot.active->camera_metadata.contains("camera_frame_number") ?
      slot.active->camera_metadata.at("camera_frame_number") : nlohmann::json(nullptr);
    const auto elapsed_ms = std::chrono::duration<double, std::milli>(
      slot.active->wait_complete - slot.active->submitted).count();
    tools::logger()->warn(
      "[detector.result_drop] reason=non_monotonic_observation frame_id={} camera_frame_number={} request_elapsed_ms={:.3f}",
      slot.active->frame_id, camera_number.dump(), elapsed_ms);
    ++stale_result_dropped_;
    clear_slot(slot);
  }
}

bool MultiThreadDetector::read_frame(DebugFrame & frame, std::chrono::milliseconds timeout)
{
  std::lock_guard<std::mutex> consumer_lock(consumer_mutex_);
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (true) {
    {
      std::lock_guard<std::mutex> lock(pending_mutex_);
      if (stopping_) return false;
    }

    // Poll every request before selecting a result. A faster newer request
    // may be delivered while an older request is still running.
    poll_requests();
    discard_stale_completed();
    RequestSlot * selected = nullptr;
    std::size_t selected_index = 0;
    for (std::size_t index = 0; index < slots_.size(); ++index) {
      auto & slot = *slots_[index];
      if (slot.state != RequestSlot::State::completed) continue;
      if (!selected || slot.active->timestamp > selected->active->timestamp ||
          (slot.active->timestamp == selected->active->timestamp &&
           slot.active->frame_id > selected->active->frame_id)) {
        selected = &slot;
        selected_index = index;
      }
    }
    if (selected) {
      const auto timestamp = selected->active->timestamp;
      const auto frame_id = selected->active->frame_id;
      try {
        frame = complete(*selected->active, *selected->request, selected_index);
        last_delivered_timestamp_ = timestamp;
        last_delivered_frame_id_ = frame_id;
        clear_slot(*selected);
        discard_stale_completed();
        // Start the next latest frame before downstream PnP/Tracker runs.
        for (auto & slot : slots_)
          if (slot->state == RequestSlot::State::idle) start_pending(*slot);
        return true;
      } catch (const std::exception & error) {
        ++postprocess_failures_;
        tools::logger()->error("[MultiThreadDetector] postprocessing frame {}: {}",
                               frame_id, error.what());
        clear_slot(*selected);
        continue;
      } catch (...) {
        ++postprocess_failures_;
        tools::logger()->error("[MultiThreadDetector] postprocessing frame {}: unknown error",
                               frame_id);
        clear_slot(*selected);
        continue;
      }
    }

    bool launched = false;
    for (auto & slot : slots_)
      if (slot->state == RequestSlot::State::idle) launched = start_pending(*slot) || launched;
    if (launched) continue;
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return false;
    bool has_active = false;
    for (const auto & slot : slots_) has_active = has_active || slot->active.has_value();
    if (!has_active) {
      std::unique_lock<std::mutex> lock(pending_mutex_);
      pending_ready_.wait_until(lock, deadline,
        [this] { return pending_.has_value() || stopping_; });
      continue;
    }

    // The pending slot wakes an idle detector; active requests are polled at
    // a bounded interval because OpenVINO has no completion CV here.
    const auto pause = std::min(std::chrono::milliseconds(2),
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
    if (pause > std::chrono::milliseconds::zero())
      std::this_thread::sleep_for(pause);
  }
}
MultiThreadDetector::DebugFrame MultiThreadDetector::blocking_read()
{
  DebugFrame frame;
  while (true) {
    if (read_frame(frame, std::chrono::hours(24))) return frame;
    std::lock_guard<std::mutex> lock(pending_mutex_);
    if (stopping_ && !pending_)
      throw std::runtime_error("MultiThreadDetector stopped before producing a frame");
  }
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
