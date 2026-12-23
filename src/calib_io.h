/*
  calib_io.h
  Save and load the camera calibration (camera matrix + distortion coefficients).
*/
#ifndef CALIB_IO_H
#define CALIB_IO_H

#include <string>
#include <opencv2/opencv.hpp>

bool saveCalibration(const std::string &filename, const cv::Mat &camera_matrix,
                     const cv::Mat &distortion_coefficients, double error);

bool loadCalibration(const std::string &filename, cv::Mat &camera_matrix,
                     cv::Mat &distortion_coefficients);

#endif
