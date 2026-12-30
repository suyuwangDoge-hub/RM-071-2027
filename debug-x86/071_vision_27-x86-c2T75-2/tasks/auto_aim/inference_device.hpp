#pragma once

#include <string>
#include <openvino/openvino.hpp>
#include "tools/logger.hpp"

namespace auto_aim
{
// Only retry device initialization. Model loading and frame processing errors propagate.
template <class Initialize>
std::string initialize_inference(
  const std::string & requested, bool cpu_fallback, Initialize initialize)
{
  std::string selected = requested;
  try {
    initialize(selected);
  } catch (const ov::Exception & e) {
    if (requested != "NPU" || !cpu_fallback) throw;
    tools::logger()->warn("[YOLO] NPU initialization failed, retrying on CPU: {}", e.what());
    selected = "CPU";
    initialize(selected);
  }
  tools::logger()->info("[YOLO] requested={} selected={}", requested, selected);
  return selected;
}
}  // namespace auto_aim
