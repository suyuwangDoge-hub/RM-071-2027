#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include <iostream>
#include <yaml-cpp/yaml.h>
using Clock=std::chrono::steady_clock;
using Detector=auto_aim::multithread::MultiThreadDetector;
int main(int argc,char** argv) try {
  if(argc!=4) { std::cerr<<"usage: t75_replay config video frames\n"; return 2; }
  auto y=YAML::LoadFile(argv[1]);
  cv::VideoCapture video(argv[2]);
  if(!video.isOpened()) throw std::runtime_error("video open failed");
  Detector d(argv[1],false,y["infer_request_count"].as<int>(1));
  int n=std::stoi(argv[3]), count=0;
  double ms=0;
  for(int i=0;i<n;++i) {
    cv::Mat img;
    if(!video.read(img)) throw std::runtime_error("short video");
    auto t=Clock::now();
    Detector::DebugFrame result;
    if(!d.push_frame(img,t,i+1,nullptr) || !d.read_frame(result,std::chrono::seconds(10)) ||
       result.frame_id!=static_cast<unsigned>(i+1)) throw std::runtime_error("missing or stale frame");
    double cost=std::chrono::duration<double,std::milli>(Clock::now()-t).count();
    if(i) ms+=cost;
    for(const auto& a:result.armors) {
      std::cout<<"det "<<i<<" "<<int(a.color)<<" "<<int(a.name)<<" "<<a.center.x<<" "<<a.center.y<<" "<<a.confidence<<"\n";
      ++count;
    }
  }
  d.shutdown();
  std::cout<<"device="<<y["device"].as<std::string>()<<" frames="<<n<<" detections="<<count
    <<" mean_ms_excluding_first="<<ms/std::max(1,n-1)<<std::endl;
} catch(const std::exception& e) { std::cerr<<e.what()<<std::endl; return 1; }
