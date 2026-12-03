#include "tools/recorder.hpp"
#include "io/camera.hpp"
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <iostream>
using nlohmann::json;
void check(bool ok) { if (!ok) throw std::runtime_error("recorder self-check failed"); }
struct UnsupportedCamera : io::CameraBase {
  bool entered = false;
  void read(cv::Mat &,std::chrono::steady_clock::time_point &) override { entered = true; }
};
int main()
{
  UnsupportedCamera dummy;
  cv::Mat image; std::chrono::steady_clock::time_point time; json camera;
  bool rejected = false;
  try { dummy.read_for(image,time,camera,std::chrono::milliseconds(1)); }
  catch (const std::runtime_error &) { rejected = true; }
  check(rejected && !dummy.entered && dummy.diagnostics()["available"] == false);
  namespace fs = std::filesystem;
  auto directory = fs::temp_directory_path() /
    ("recognition_recorder_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  auto frame = [](int id) { return json{{"run_id","fixture"},{"frame_id",id},{"time_s",id/30.},
    {"timings_ms",json::object()},{"detections",json::array()}}; };
  tools::Recorder recorder(directory.string(),30,8,2,"video",0);
  cv::Mat pixels(32,48,CV_8UC3,cv::Scalar(40,40,40));
  for (int i=0; i<4; ++i) check(recorder.record_frame(pixels,frame(i)));
  pixels.setTo(cv::Scalar(200,200,200));
  auto status=recorder.finish("normal");
  check(status["written"]==4 && status["dropped"]==0 && status["complete"]==true);
  check(recorder.finish("exception")==status);
  std::ifstream input(directory/"frames.jsonl"); std::string line; int count=0;
  while (std::getline(input,line)) {
    auto data=json::parse(line); check(data["frame_id"]==count++);
    check(std::abs(data["image_quality"]["full"]["mean"].get<double>()-40)<.01);
    check(data["video"]["video_frame"]==(count-1)%2);
  }
  check(count==4);
  for (int i=0;i<2;++i) {
    auto name=i==0?"raw_0000.avi":"raw_0001.avi"; cv::VideoCapture video((directory/name).string());
    check(video.isOpened()); int decoded=0;
    while(video.read(image)) { ++decoded; check(std::abs(cv::mean(image)[0]-40)<3); }
    check(decoded==2);
  }
  tools::Recorder overflow((directory/"overflow").string(),30,1,2,"log",0);
  for(int i=0;i<1000;++i) overflow.record_frame(pixels,frame(i));
  auto gaps=overflow.finish("normal");
  check(gaps["dropped"].get<int>()>0 && gaps["complete"]==false);
  check(gaps["written"].get<int>()+gaps["dropped"].get<int>()==1000);
  tools::Recorder lowdisk((directory/"disk").string(),30,2,2,"video",UINTMAX_MAX);
  lowdisk.record_frame(pixels,frame(0));
  auto failure=lowdisk.finish("normal");
  check(failure["errors"].get<int>()>0 && failure["complete"]==false && failure["written"]==0);
  // Only remove the unique temporary fixture directory created by this test.
  check(directory.parent_path()==fs::temp_directory_path() &&
        directory.filename().string().find("recognition_recorder_test_")==0);
  fs::remove_all(directory);
  std::cout<<"PASS recorder ownership/drain/segmentation/gaps/disk failure/camera timeout\n";
}

