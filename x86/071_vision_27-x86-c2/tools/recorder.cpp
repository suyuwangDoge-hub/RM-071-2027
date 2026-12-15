#include "recorder.hpp"

#include <fmt/chrono.h>

#include <filesystem>
#include <string>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <array>
#include <cmath>

#include "math_tools.hpp"
#include "tools/logger.hpp"

namespace tools
{
namespace
{
using json = nlohmann::json;
json image_quality(const cv::Mat & image)
{
  if (image.empty()) return nullptr;
  cv::Mat gray;
  if (image.channels() == 3) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  else gray = image;
  std::array<uint64_t, 256> histogram{};
  for (int y = 0; y < gray.rows; ++y) {
    const auto * row = gray.ptr<unsigned char>(y);
    for (int x = 0; x < gray.cols; ++x) ++histogram[row[x]];
  }
  const double count = gray.total();
  auto quantile = [&](double p) {
    uint64_t cumulative = 0;
    for (int i = 0; i < 256; ++i) {
      cumulative += histogram[i];
      if (cumulative >= std::max(1.0, std::ceil(count * p))) return i;
    }
    return 255;
  };
  cv::Scalar mean, deviation;
  cv::meanStdDev(gray, mean, deviation);
  cv::Mat laplacian;
  cv::Laplacian(gray, laplacian, CV_64F);
  cv::Scalar lap_mean, lap_std;
  cv::meanStdDev(laplacian, lap_mean, lap_std);
  double bright = 0, dark = 0;
  for (int i = 0; i <= 5; ++i) dark += histogram[i];
  for (int i = 250; i < 256; ++i) bright += histogram[i];
  return {{"pixels", gray.total()}, {"mean", mean[0]}, {"stddev", deviation[0]},
          {"p05", quantile(.05)}, {"p50", quantile(.5)}, {"p95", quantile(.95)},
          {"bright_fraction", bright / count}, {"dark_fraction", dark / count},
          {"laplacian_variance", lap_std[0] * lap_std[0]},
          {"bright_threshold", 250}, {"dark_threshold", 5}};
}
}

struct Recorder::Session
{
  struct Item { cv::Mat image; json data; std::chrono::steady_clock::time_point queued; };
  std::string directory, mode, last_error;
  double fps;
  size_t capacity, segment_frames, segment_number = 0, segment_position = 0;
  uintmax_t min_free_bytes;
  std::mutex mutex;
  std::condition_variable ready;
  std::deque<Item> pending;
  bool closing = false, finished = false;
  std::atomic<bool> failed{false};
  std::atomic<uint64_t> submitted{0}, written{0}, dropped{0}, video_written{0},
                        video_dropped{0}, errors{0};
  std::ofstream frames, index;
  cv::VideoWriter video;
  cv::Size video_size;
  std::thread worker;
  json final_status;

  Session(std::string path, double rate, size_t bound, size_t segment,
          std::string recording_mode, uintmax_t free_bytes)
  : directory(std::move(path)), mode(std::move(recording_mode)), fps(rate), capacity(bound),
    segment_frames(segment), min_free_bytes(free_bytes)
  {
    if (!std::isfinite(fps) || fps <= 0 || capacity < 1 || segment_frames < 1 ||
        (mode != "off" && mode != "log" && mode != "video"))
      throw std::invalid_argument("Invalid recognition recording settings");
    std::filesystem::create_directories(directory);
    frames.open(directory + "/frames.jsonl", std::ios::out | std::ios::trunc);
    index.open(directory + "/video_index.jsonl", std::ios::out | std::ios::trunc);
    if (!frames || !index) throw std::runtime_error("Cannot open recording files");
    save_status("running");
    worker = std::thread([this] { save(); });
  }

  json counts(const std::string & state) const
  {
    return {{"finish_state", state}, {"record_mode", mode}, {"submitted", submitted.load()},
            {"written", written.load()}, {"dropped", dropped.load()},
            {"video_written", video_written.load()}, {"video_dropped", video_dropped.load()},
            {"errors", errors.load()}, {"last_error", last_error.empty() ? json(nullptr) : json(last_error)},
            {"complete", (state == "normal" || state == "interrupted") && dropped == 0 && errors == 0},
            {"video_write_confirmation", "encoder submission; use offline decode alignment check"},
            {"queue_capacity", capacity}, {"segment_frames", segment_frames}};
  }

  void save_status(const std::string & state)
  {
    auto path = std::filesystem::path(directory) / "status.json";
    std::ofstream stream(path.string() + ".tmp");
    stream << counts(state).dump(2) << '\n';
    stream.close();
    if (!stream) throw std::runtime_error("Cannot write recording status");
    std::filesystem::rename(path.string() + ".tmp", path);
  }

  void fail(const std::string & message)
  {
    last_error = message; failed = true; ++errors;
    tools::logger()->error("[Recorder] {}", message);
  }

  bool push(const cv::Mat & image, json data)
  {
    auto begin = std::chrono::steady_clock::now();
    ++submitted;
    if (mode == "off") return true;
    std::unique_lock<std::mutex> lock(mutex);
    if (closing || failed || pending.size() >= capacity) {
      ++dropped; if (mode == "video") ++video_dropped;
      return false;
    }
    // Own the pixels: the display/camera may reuse its buffer immediately after this call.
    auto owned = image.clone();
    data["timings_ms"]["record_enqueue"] =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    pending.push_back({std::move(owned), std::move(data), std::chrono::steady_clock::now()});
    ready.notify_one();
    return true;
  }

  void save()
  {
    auto last_flush = std::chrono::steady_clock::now() - std::chrono::seconds(2);
    while (true) {
      Item item;
      {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock, [&] { return closing || !pending.empty(); });
        if (pending.empty()) break;
        item = std::move(pending.front()); pending.pop_front();
      }
      if (failed) {
        ++dropped; if (mode == "video") ++video_dropped; continue;
      }
      try {
        const auto begin = std::chrono::steady_clock::now();
        if (begin - last_flush >= std::chrono::seconds(1)) {
          if (std::filesystem::space(directory).available < min_free_bytes)
            throw std::runtime_error("Recording stopped: disk free space below configured minimum");
          frames.flush(); index.flush();
          if (!frames || !index) throw std::runtime_error("Recording flush failed");
          save_status("running"); last_flush = begin;
        }
        item.data["timings_ms"]["record_queue_age"] =
          std::chrono::duration<double, std::milli>(begin - item.queued).count();
        item.data["image_quality"]["full"] = image_quality(item.image);
        item.data["image_quality"]["roi"] = json::array();
        size_t detection_id = 0;
        for (const auto & detection : item.data.at("detections")) {
          const auto & box = detection.at("bbox_xywh");
          cv::Rect roi(box[0].get<int>(), box[1].get<int>(), box[2].get<int>(), box[3].get<int>());
          roi &= cv::Rect(0, 0, item.image.cols, item.image.rows);
          if (!roi.empty())
            item.data["image_quality"]["roi"].push_back({{"detection_id", detection_id},
              {"region", "armor"}, {"metrics", image_quality(item.image(roi))}});
          const auto & points = detection.at("corners_xy");
          if (points.size() == 4) {
            for (auto edge : {std::pair<int,int>{0,3}, {1,2}}) {
              std::vector<cv::Point2f> endpoints;
              for (int k : {edge.first, edge.second})
                endpoints.emplace_back(points[k][0].get<float>(), points[k][1].get<float>());
              auto lamp = cv::boundingRect(endpoints);
              lamp.x -= 2; lamp.y -= 2; lamp.width += 4; lamp.height += 4;
              lamp &= cv::Rect(0, 0, item.image.cols, item.image.rows);
              if (!lamp.empty())
                item.data["image_quality"]["roi"].push_back({{"detection_id", detection_id},
                  {"region", edge.first == 0 ? "left_light" : "right_light"},
                  {"metrics", image_quality(item.image(lamp))}});
            }
          }
          ++detection_id;
        }
        if (mode == "video") {
          if (!video.isOpened() || segment_position >= segment_frames || video_size != item.image.size()) {
            video.release();
            video_size = item.image.size();
            segment_position = 0;
            const auto filename = fmt::format("raw_{:04}.avi", segment_number++);
            if (!video.open(directory + "/" + filename,
                cv::VideoWriter::fourcc('M','J','P','G'), fps, video_size))
              throw std::runtime_error("Cannot open MJPG video encoder");
          }
          const auto encoding_start = std::chrono::steady_clock::now();
          video.write(item.image);
          item.data["timings_ms"]["video_encode"] =
            std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now() - encoding_start).count();
          json mapping = {{"frame_id", item.data.at("frame_id")}, {"run_id", item.data.at("run_id")},
            {"segment", fmt::format("raw_{:04}.avi", segment_number - 1)},
            {"video_frame", segment_position++}, {"time_s", item.data.at("time_s")}};
          item.data["video"] = mapping;
          index << mapping.dump() << '\n';
          if (!index) throw std::runtime_error("Video index write failed");
          ++video_written;
        } else item.data["video"] = nullptr;
        item.data["timings_ms"]["record_worker"] =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        frames << item.data.dump() << '\n';
        if (!frames) throw std::runtime_error("Frame log write failed");
        ++written;
      } catch (const std::exception & e) {
        ++dropped; if (mode == "video") ++video_dropped;
        fail(e.what());
      }
    }
    video.release();
    frames.flush(); index.flush();
    if (!frames || !index) fail("Recording final flush failed");
    frames.close(); index.close();
  }

  json finish(const std::string & state, const json & extra)
  {
    if (finished) return final_status;
    {
      std::lock_guard<std::mutex> lock(mutex); closing = true;
    }
    ready.notify_all();
    if (worker.joinable()) worker.join();
    final_status = counts(state);
    if (!extra.is_null()) final_status.update(extra);
    if (mode == "off") final_status["complete"] = false;
    try {
      std::ofstream stream(directory + "/status.json.tmp");
      stream << final_status.dump(2) << '\n'; stream.close();
      if (!stream) throw std::runtime_error("Final status write failed");
      std::filesystem::rename(directory + "/status.json.tmp", directory + "/status.json");
    } catch (const std::exception & e) {
      final_status["complete"] = false; final_status["status_write_error"] = e.what();
      tools::logger()->error("[Recorder] {}", e.what());
    }
    finished = true;
    return final_status;
  }
};

Recorder::Recorder(const std::string & directory, double fps, size_t capacity,
  size_t segment_frames, const std::string & mode, uintmax_t min_free_bytes)
: Recorder(fps)
{
  session_ = std::make_unique<Session>(directory, fps, capacity, segment_frames, mode, min_free_bytes);
}

bool Recorder::record_frame(const cv::Mat & image, nlohmann::json data)
{
  if (!session_) throw std::logic_error("record_frame requires a run-directory Recorder");
  return session_->push(image, std::move(data));
}

nlohmann::json Recorder::finish(const std::string & state, nlohmann::json extra)
{
  if (!session_) return nullptr;
  return session_->finish(state, extra);
}


Recorder::Recorder(double fps) : init_(false), fps_(fps), queue_(1), stop_thread_(false)
{
  start_time_ = std::chrono::steady_clock::now();
  last_time_ = start_time_;

  auto folder_path = "records";
  auto file_name = fmt::format("{:%Y-%m-%d_%H-%M-%S}", std::chrono::system_clock::now());
  text_path_ = fmt::format("{}/{}.txt", folder_path, file_name);
  video_path_ = fmt::format("{}/{}.avi", folder_path, file_name);

  std::filesystem::create_directory(folder_path);
}

Recorder::~Recorder()
{
  if (session_) { finish("abnormal_unwind"); return; }
  stop_thread_ = true;
  // 退出时给队列中额外推入一个空帧，避免pop一直等待
  queue_.push({cv::Mat::zeros(0, 0, 0), {0, 0, 0, 0}, std::chrono::steady_clock::now()});
  if (saving_thread_.joinable()) saving_thread_.join();  // 等待视频保存线程结束

  if (!init_) return;
  text_writer_.close();
  video_writer_.release();
}

void Recorder::save_to_file()
{
  while (!stop_thread_) {
    FrameData frame;
    queue_.pop(frame);  // 从队列中取出帧数据
    if (frame.img.empty()) {
      tools::logger()->debug("Recorder received empty img. Skip this frame.");
      continue;
    }
    // 写入视频文件
    video_writer_.write(frame.img);

    // 写入文本文件（输出顺序为wxyz）
    Eigen::Vector4d xyzw = frame.q.coeffs();
    auto since_begin = tools::delta_time(frame.timestamp, start_time_);
    text_writer_ << fmt::format(
      "{} {} {} {} {}\n", since_begin, xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  }
}

void Recorder::record(
  const cv::Mat & img, const Eigen::Quaterniond & q,
  const std::chrono::steady_clock::time_point & timestamp)
{
  if (img.empty()) return;
  if (!init_) init(img);

  auto since_last = tools::delta_time(timestamp, last_time_);
  if (since_last < 1.0 / fps_) return;

  last_time_ = timestamp;
  queue_.push({img, q, timestamp});
}

void Recorder::init(const cv::Mat & img)
{
  text_writer_.open(text_path_);
  auto fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
  video_writer_ = cv::VideoWriter(video_path_, fourcc, fps_, img.size());
  saving_thread_ = std::thread(&Recorder::save_to_file, this);  // 启动保存线程
  init_ = true;
}

}  // namespace tools
