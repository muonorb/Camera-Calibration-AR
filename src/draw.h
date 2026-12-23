/*
  draw.h
  Drawing on the board: 3D axes (Task 5) and the virtual rocket (Task 6).
  Board coordinates are in units of squares, origin at the first internal corner, Z towards the camera.
*/
#ifndef DRAW_H
#define DRAW_H

#include <vector>
#include <opencv2/opencv.hpp>
#include <opencv2/geometry.hpp>

// A line segment of the virtual object, in board coordinates
struct Line3D {
    cv::Point3f start;
    cv::Point3f end;
    cv::Scalar color;
};

void drawAxes(cv::Mat &frame, const cv::Mat &rvec, const cv::Mat &tvec,
              const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients);

std::vector<Line3D> makeRocket();

void drawObject(cv::Mat &frame, const std::vector<Line3D> &lines, const cv::Mat &rvec, const cv::Mat &tvec,
                const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients);

#endif
