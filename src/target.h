/*
  target.h
  Shared checkerboard detection, used by calibrate.cpp and ar.cpp.
*/
#ifndef TARGET_H
#define TARGET_H

#include <vector>
#include <opencv2/opencv.hpp>
#include <opencv2/geometry.hpp>   // OpenCV 5: solvePnP, projectPoints

// Internal corners (columns, rows): 10 x 7 squares -> 9 x 6 corners
const cv::Size BOARD_SIZE(9, 6);

bool findTarget(const cv::Mat &frame, std::vector<cv::Point2f> &corner_set);
void drawTarget(cv::Mat &frame, const std::vector<cv::Point2f> &corner_set);

// 3D world positions of the corners, in units of squares: (0,0,0), (1,0,0) ... (8,-5,0)
std::vector<cv::Vec3f> makePointSet();

#endif
