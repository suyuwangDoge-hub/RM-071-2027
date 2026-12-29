#ifndef CALIBRATION__CHESSBOARD_HPP
#define CALIBRATION__CHESSBOARD_HPP

#include <opencv2/opencv.hpp>

// pattern_size 为棋盘格内角点数（列, 行），例如 11 x 8 内角点。
inline bool detect_chessboard(
  const cv::Mat & img, const cv::Size & pattern_size, std::vector<cv::Point2f> & corners)
{
  cv::Mat gray;
  if (img.channels() == 3)
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  else if (img.channels() == 4)
    cv::cvtColor(img, gray, cv::COLOR_BGRA2GRAY);
  else
    gray = img;

  bool found = cv::findChessboardCorners(
    gray, pattern_size, corners,
    cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
  if (found) {
    cv::cornerSubPix(
      gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
      cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.001));
  }
  return found;
}

#endif  // CALIBRATION__CHESSBOARD_HPP
