#define main calibrate_camera_main
#include "../calibration/calibrate_camera.cpp"
#undef main

#include <chrono>

int main()
{
  namespace fs = std::filesystem;
  const auto folder = fs::temp_directory_path() /
    ("intrinsics_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directories(folder);
  auto check = [](bool ok) { if (!ok) throw std::runtime_error("Intrinsics regression failed"); };
  const cv::Mat k = (cv::Mat_<double>(3, 3) << 1000, 0, 640, 0, 1000, 480, 0, 0, 1);
  const auto object = centers_3d({11, 8}, 10);
  check(object.size() == 88 && object.back() == cv::Point3f(100, 70, 0));
  for (int n = 0; n < 12; ++n) {
    cv::Mat img(960, 1280, CV_8UC3, cv::Scalar::all(180));
    const cv::Vec3d r(0.12 * (n % 4 - 2), 0.14 * (n % 3 - 1), 0.04 * (n - 6));
    const cv::Vec3d t(-65 + 12 * (n % 4), -50 + 12 * (n % 3), 330 + 12 * n);
    for (int y = 0; y < 9; ++y) {
      for (int x = 0; x < 12; ++x) {
        const float left = (x - 1) * 10, top = (y - 1) * 10;
        const std::vector<cv::Point3f> square = {
          {left, top, 0}, {left + 10, top, 0}, {left + 10, top + 10, 0}, {left, top + 10, 0}};
        std::vector<cv::Point2f> projected;
        cv::projectPoints(square, r, t, k, cv::Mat(), projected);
        std::vector<cv::Point> polygon;
        for (auto p : projected) polygon.emplace_back(cvRound(p.x * 16), cvRound(p.y * 16));
        cv::fillConvexPoly(img, polygon, cv::Scalar::all((x + y) % 2 ? 255 : 0), cv::LINE_AA, 4);
      }
    }
    check(cv::imwrite((folder / ("view_" + std::to_string(n * 2) + ".png")).string(), img));
  }
  cv::Size size;
  std::vector<std::vector<cv::Point3f>> objects;
  std::vector<std::vector<cv::Point2f>> corners;
  load(folder.string(), "configs/intrinsics.yaml", size, objects, corners, true);
  check(corners.size() == 12 && size == cv::Size(1280, 960));
  for (size_t i = 0; i < corners.size(); ++i)
    check(corners[i].size() == 88 && objects[i] == object);

  auto run = [](const fs::path & path) {
    std::string name = "calibrate_camera", input = path.string(), option = "--headless=true";
    char * argv[] = {name.data(), input.data(), option.data()};
    return calibrate_camera_main(3, argv);
  };
  check(run(folder) == 0);
  const auto empty = folder / "empty";
  fs::create_directory(empty);
  check(run(empty) == 1);
  check(run(folder / "missing") == 1);
  check(cv::imwrite((empty / "blank.png").string(), cv::Mat(960, 1280, CV_8UC3, cv::Scalar::all(255))));
  check(run(empty) == 1);
  check(cv::imwrite((folder / "wrong_size.png").string(), cv::Mat(200, 200, CV_8UC3, cv::Scalar::all(255))));
  check(run(folder) == 1);
  fs::remove_all(folder);
  fmt::print("PASS: 11x8 chessboard, 10 mm scale, 12 views, gaps in filenames, empty/missing/no-board/mixed-size input.\n");
}
