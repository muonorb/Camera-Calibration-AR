/*
  calib_io.cpp
  Task 3: write the intrinsic parameters to a YAML file using cv::FileStorage.
  Task 4: read them back.
*/
#include "calib_io.h"

bool saveCalibration(const std::string &filename, const cv::Mat &camera_matrix,
                     const cv::Mat &distortion_coefficients, double error) {
    cv::FileStorage fs(filename, cv::FileStorage::WRITE);
    if (!fs.isOpened()) {
        return false;
    }
    fs << "camera_matrix" << camera_matrix;
    fs << "distortion_coefficients" << distortion_coefficients;
    fs << "reprojection_error" << error;
    fs.release();
    return true;
}

bool loadCalibration(const std::string &filename, cv::Mat &camera_matrix,
                     cv::Mat &distortion_coefficients) {
    cv::FileStorage fs(filename, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        return false;
    }
    fs["camera_matrix"] >> camera_matrix;
    fs["distortion_coefficients"] >> distortion_coefficients;
    fs.release();
    return !camera_matrix.empty();
}
