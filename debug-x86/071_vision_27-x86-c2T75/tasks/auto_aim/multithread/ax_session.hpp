#pragma once
#include <ax_engine_api.h>
#include <ax_sys_api.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace t75_ax {
inline void check(int rc, const char* op) {
  if (rc) throw std::runtime_error(std::string(op) + " failed: " + std::to_string(rc));
}

struct Runtime {
  Runtime() {
    check(AX_SYS_Init(), "AX_SYS_Init");
    AX_ENGINE_NPU_ATTR_T attr{};
    attr.eHardMode = AX_ENGINE_VIRTUAL_NPU_DISABLE;
    int rc = AX_ENGINE_Init(&attr);
    if (rc) AX_SYS_Deinit();
    check(rc, "AX_ENGINE_Init");
  }
  ~Runtime() { AX_ENGINE_Deinit(); AX_SYS_Deinit(); }
};

class Session {
  AX_ENGINE_HANDLE handle_{};
  AX_ENGINE_IO_T io_{};
  std::vector<AX_ENGINE_IO_BUFFER_T> inputs_, outputs_;

  void allocate(std::vector<AX_ENGINE_IO_BUFFER_T>& buffers, AX_ENGINE_IOMETA_T* meta, unsigned count) {
    buffers.resize(count);
    for (unsigned i=0; i<count; ++i) {
      auto& buf = buffers[i];
      buf.nSize = meta[i].nSize;
      check(AX_SYS_MemAlloc(&buf.phyAddr, &buf.pVirAddr, buf.nSize, 128,
                            reinterpret_cast<const AX_S8*>("t75")), "AX_SYS_MemAlloc");
    }
  }
  static bool shape(const AX_ENGINE_IOMETA_T& m, std::initializer_list<int> dims) {
    return m.nShapeSize == dims.size() && std::equal(dims.begin(), dims.end(), m.pShape);
  }
  void release() {
    for (auto* v : {&inputs_, &outputs_})
      for (auto& b : *v) if (b.pVirAddr) AX_SYS_MemFree(b.phyAddr, b.pVirAddr);
    if (handle_) AX_ENGINE_DestroyHandle(handle_);
  }
public:
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;
  explicit Session(const std::string& path, bool probe = false) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file || file.tellg() <= 0) throw std::runtime_error("Missing or empty AX650 model: " + path);
    std::vector<char> model(file.tellg());
    file.seekg(0);
    if (!file.read(model.data(), model.size())) throw std::runtime_error("Cannot read " + path);
    static Runtime runtime;
    try {
      check(AX_ENGINE_CreateHandle(&handle_, model.data(), model.size()), "AX_ENGINE_CreateHandle");
      check(AX_ENGINE_CreateContext(handle_), "AX_ENGINE_CreateContext");
      AX_ENGINE_IO_INFO_T* info = nullptr;
      check(AX_ENGINE_GetIOInfo(handle_, &info), "AX_ENGINE_GetIOInfo");
      if (!info || info->nInputSize != 1 || !info->nOutputSize)
        throw std::runtime_error("Expected one input and at least one output");
      auto& in = info->pInputs[0];
      auto& out = info->pOutputs[0];
      if (probe) {
        for (unsigned i=0; i<=info->nOutputSize; ++i) {
          auto& m = i ? info->pOutputs[i-1] : in;
          std::cout << (i ? "output" : "input") << " type=" << m.eDataType << " shape=";
          for (int j=0; j<m.nShapeSize; ++j) std::cout << m.pShape[j] << " ";
          std::cout << "bytes=" << m.nSize << std::endl;
        }
      } else {
        if (!shape(in,{1,640,640,3}) || in.eDataType != AX_ENGINE_DT_UINT8 ||
            in.nSize != 640*640*3 || (in.pExtraMeta && in.pExtraMeta->eColorSpace != AX_ENGINE_CS_RGB))
          throw std::runtime_error("Expected packed RGB UINT8 [1,640,640,3]");
        if (info->nOutputSize != 1 || !shape(out,{1,25200,22}) ||
            out.eDataType != AX_ENGINE_DT_FLOAT32 || out.nSize != 25200*22*sizeof(float))
          throw std::runtime_error("Expected one FP32 [1,25200,22] output");
      }
      allocate(inputs_, info->pInputs, info->nInputSize);
      allocate(outputs_, info->pOutputs, info->nOutputSize);
      io_.pInputs = inputs_.data();
      io_.nInputSize = inputs_.size();
      io_.pOutputs = outputs_.data();
      io_.nOutputSize = outputs_.size();
    } catch (...) { release(); throw; }
  }
  ~Session() { release(); }
  AX_ENGINE_IO_BUFFER_T& input() { return inputs_[0]; }
  void* output() { return outputs_[0].pVirAddr; }
  void run() { check(AX_ENGINE_RunSync(handle_, &io_), "AX_ENGINE_RunSync"); }
};
} // namespace t75_ax
