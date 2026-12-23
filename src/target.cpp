/*
  target.cpp
  Task 1: find, refine and draw checkerboard corners.
*/
#include "target.h"

bool findTarget(const cv::Mat &frame, std::vector<cv::Point2f> &corner_set) {
    // Rough corner locations (FAST_CHECK skips frames with no board quickly)
    int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK;
    bool found = cv::findChessboardCorners(frame, BOARD_SIZE, corner_set, flags);
    if (!found) {
        return false;
    }

    // Refine corners to sub-pixel accuracy
    cv::Mat gray;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    cv::TermCriteria criteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001);
    cv::cornerSubPix(gray, corner_set, cv::Size(11, 11), cv::Size(-1, -1), criteria);

    return true;
}

void drawTarget(cv::Mat &frame, const std::vector<cv::Point2f> &corner_set) {
    cv::drawChessboardCorners(frame, BOARD_SIZE, corner_set, true);
}

// Task 2: same order as the detected corners (row by row, left to right).
// Y is negative going down because the Z axis points toward the camera.
std::vector<cv::Vec3f> makePointSet() {
    std::vector<cv::Vec3f> point_set;
    for (int row = 0; row < BOARD_SIZE.height; row++) {
        for (int col = 0; col < BOARD_SIZE.width; col++) {
            point_set.push_back(cv::Vec3f(col, -row, 0));
        }
    }
    return point_set;
}
