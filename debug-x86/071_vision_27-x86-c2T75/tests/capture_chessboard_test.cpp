#define main capture_main
#include "../calibration/capture.cpp"
#undef main

#include <cstdlib>

int main()
{
  auto check = [](bool ok) { if (!ok) throw std::runtime_error("Capture regression failed"); };
  cv::Mat board(550, 700, CV_8UC3, cv::Scalar::all(180));
  for (int y = 0; y < 9; ++y)
    for (int x = 0; x < 12; ++x)
      cv::rectangle(board, {50 + x * 50, 50 + y * 50, 50, 50}, cv::Scalar::all((x + y) % 2 ? 255 : 0), -1);
  std::vector<cv::Point2f> corners;
  check(find_board(board, {11, 8}, corners) && corners.size() == 88);
  check(!find_board(cv::Mat(550, 700, CV_8UC3, cv::Scalar::all(255)), {11, 8}, corners));
  char name[] = "/tmp/capture_test_XXXXXX";
  check(mkdtemp(name) != nullptr);
  const std::filesystem::path folder(name);
  int count = 0;
  const auto first = save_frame(board, folder, count);
  count = 0;  // Simulate restarting capture in the same folder.
  const auto second = save_frame(board, folder, count);
  check(first != second && count == 2);
  check(cv::norm(board, cv::imread(first), cv::NORM_INF) == 0);
  check(cv::norm(board, cv::imread(second), cv::NORM_INF) == 0);
  bool failed = false;
  try { save_frame(board, folder / "missing", count); }
  catch (const std::runtime_error &) { failed = true; }
  check(failed);
  std::filesystem::remove_all(folder);
  fmt::print("PASS: 88 corners, blank image, lossless raw save, no overwrite on restart, write failure.\n");
}
