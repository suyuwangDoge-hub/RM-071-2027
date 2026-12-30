#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <opencv2/opencv.hpp>
#include <nlohmann/json.hpp>
#include <memory>

#include "armor.hpp"

namespace auto_aim
{
class YOLOBase
{
public:
  virtual ~YOLOBase() = default;

  virtual void set_diagnostics(bool enabled) {}
  virtual nlohmann::json diagnostics() const { return nullptr; }

  virtual std::list<Armor> detect(const cv::Mat & img, int frame_count) = 0;

  virtual std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) = 0;

  // 2026-12-06：ROI / 偏移查询（多线程检测器写每帧诊断用）
  virtual bool use_roi() const { return false; }
  virtual cv::Rect roi() const { return {}; }
  virtual cv::Point2f offset() const { return {}; }
};

enum class InferenceRole { detect, postprocess_only };

class YOLO
{
public:
  YOLO(const std::string & config_path, bool debug = true,
       InferenceRole role = InferenceRole::detect);
  explicit YOLO(std::unique_ptr<YOLOBase> yolo);

  void set_diagnostics(bool enabled);
  nlohmann::json diagnostics() const;

  std::list<Armor> detect(const cv::Mat & img, int frame_count = -1);

  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count);

  bool use_roi() const { return yolo_ ? yolo_->use_roi() : false; }
  cv::Rect roi() const { return yolo_ ? yolo_->roi() : cv::Rect(); }
  cv::Point2f offset() const { return yolo_ ? yolo_->offset() : cv::Point2f(); }

private:
  std::unique_ptr<YOLOBase> yolo_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP
