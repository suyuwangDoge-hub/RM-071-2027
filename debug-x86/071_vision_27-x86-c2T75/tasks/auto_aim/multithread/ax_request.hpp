#pragma once
#include "mt_detector.hpp"
#include "ax_session.hpp"
#include <future>

namespace auto_aim::multithread {
class AxRequest final : public AsyncInferenceRequest {
  t75_ax::Session session_;
  // Declared last so destruction joins any outstanding call before freeing AX buffers.
  std::future<void> task_;
public:
  explicit AxRequest(const std::string& path) : session_(path) {}
  void set_input(const cv::Mat& bgr) override {
    if (bgr.size() != cv::Size(640,640) || bgr.type() != CV_8UC3)
      throw std::invalid_argument("AX input must be 640x640 BGR8");
    cv::Mat rgb(640,640,CV_8UC3,session_.input().pVirAddr);
    cv::cvtColor(bgr,rgb,cv::COLOR_BGR2RGB);
  }
  void start_async() override {
    task_ = std::async(std::launch::async, [this] { session_.run(); });
  }
  bool wait_for(std::chrono::milliseconds timeout) override {
    if (!task_.valid()) return true;
    if (task_.wait_for(timeout) != std::future_status::ready) return false;
    task_.get();
    return true;
  }
  void wait() override { if (task_.valid()) task_.get(); }
  void cancel() override { /* AX_ENGINE_RunSync must finish before release. */ }
  cv::Mat output() override { return cv::Mat(25200,22,CV_32F,session_.output()); }
};
} // namespace auto_aim::multithread
