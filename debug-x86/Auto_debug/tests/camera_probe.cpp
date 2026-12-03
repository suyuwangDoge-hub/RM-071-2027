#include <chrono>
#include <cstdio>
#include <thread>

#include "io/hikrobot/hikrobot.hpp"

int main()
{
  io::HikRobot camera(30.0, 10.0, "2bdf:0001");
  for (int i = 0; i < 120 && !camera.is_open(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!camera.is_open()) {
    std::printf("camera not open\n");
    return 2;
  }
  std::printf("settings: %s\n", camera.settings().dump().c_str());
  std::printf("exposure: %s\n", camera.float_range("ExposureTime").dump().c_str());
  std::printf("gain: %s\n", camera.float_range("Gain").dump().c_str());
  std::printf("fps range: %s\n", camera.float_range("ResultingFrameRate").dump().c_str());
  cv::Mat frame;
  std::chrono::steady_clock::time_point t;
  nlohmann::json meta;
  std::chrono::steady_clock::time_point first;
  for (int i = 0; i < 20; ++i) {
    if (!camera.read_for(frame, t, meta, std::chrono::milliseconds(2000))) {
      std::printf("read %d failed\n", i);
      continue;
    }
    if (i == 0) first = t;
    const double dt = std::chrono::duration<double>(t - first).count();
    std::printf("frame %d t=%.3f size=%dx%d\n", i, dt, frame.cols, frame.rows);
  }
  return 0;
}
