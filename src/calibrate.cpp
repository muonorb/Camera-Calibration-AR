/*
  calibrate.cpp
  Tasks 1-3: detect the target, select calibration images, calibrate the camera.

  Usage: ./build/calibrate [camera_id]      (run from the project folder)
  Keys:  s = save current corners as a calibration image
         r = reset (clear all saved calibration images)
         c = calibrate (needs at least 5 saved images)
         w = write calibration to data/calibration.yml
         q = quit
*/
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include "target.h"
#include "calib_io.h"

int main(int argc, char *argv[]) {
    int camera_id = (argc > 1) ? std::atoi(argv[1]) : 0;

    cv::VideoCapture cap(camera_id);
    if (!cap.isOpened()) {
        printf("Error: could not open camera %d\n", camera_id);
        return -1;
    }

    cv::Mat frame;
    std::vector<cv::Point2f> corner_set;
    int frame_count = 0;

    // Task 2: most recent successful detection (used when 's' is pressed)
    std::vector<cv::Point2f> last_corners;
    cv::Mat last_frame;          // clean frame, no drawing
    cv::Mat last_frame_drawn;    // same frame with corners drawn

    // Task 2: calibration data, one entry per saved image
    std::vector<std::vector<cv::Point2f>> corner_list;   // 2D image corners
    std::vector<std::vector<cv::Vec3f>> point_list;      // matching 3D world points

    // Task 3: calibration results
    cv::Mat camera_matrix;
    cv::Mat distortion_coefficients;
    double reprojection_error = -1;     // -1 = not calibrated yet

    while (true) {
        cap >> frame;
        if (frame.empty()) {
            printf("Error: empty frame\n");
            break;
        }

        // Task 1: detect and draw the target
        bool found = findTarget(frame, corner_set);

        if (found) {
            last_corners = corner_set;
            last_frame = frame.clone();

            drawTarget(frame, corner_set);
            last_frame_drawn = frame.clone();

            // Print every 30 frames so the terminal stays readable
            if (frame_count % 30 == 0) {
                printf("Corners found: %zu | First corner: (%.2f, %.2f)\n",
                       corner_set.size(), corner_set[0].x, corner_set[0].y);
            }
            cv::putText(frame, "Target found: " + std::to_string(corner_set.size()) + " corners",
                        cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
        } else {
            cv::putText(frame, "Target not found",
                        cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 2);
        }

        cv::putText(frame, "Calibration images: " + std::to_string(corner_list.size()),
                    cv::Point(20, 80), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 0), 2);

        cv::imshow("Calibration", frame);
        frame_count++;

        char key = (char)cv::waitKey(1);
        if (key == 'q') {
            break;
        }

        // Task 2: save the last successful detection for calibration
        if (key == 's') {
            if (last_corners.empty()) {
                printf("No target found yet, nothing saved\n");
            } else {
                corner_list.push_back(last_corners);
                point_list.push_back(makePointSet());

                // Clean image (can be re-used for calibration) and a copy with corners drawn
                std::string name = "output/calib_" + std::to_string(corner_list.size());
                cv::imwrite(name + ".png", last_frame);
                cv::imwrite(name + "_corners.png", last_frame_drawn);

                printf("Saved calibration image %zu -> %s.png\n", corner_list.size(), name.c_str());
            }
        }

        // Reset: clear all saved calibration images
        if (key == 'r') {
            corner_list.clear();
            point_list.clear();
            printf("Cleared all calibration images\n");
        }

        // Task 3: calibrate the camera
        if (key == 'c') {
            if (corner_list.size() < 5) {
                printf("Need at least 5 calibration images (have %zu)\n", corner_list.size());
            } else {
                // Initial guess: focal length 1, image centre in the middle of the frame
                // [1, 0, cols/2]
                // [0, 1, rows/2]
                // [0, 0, 1     ]
                camera_matrix = cv::Mat::eye(3, 3, CV_64FC1);
                camera_matrix.at<double>(0, 2) = frame.cols / 2.0;
                camera_matrix.at<double>(1, 2) = frame.rows / 2.0;
                // 5 distortion coefficients: k1, k2, p1, p2, k3
                distortion_coefficients = cv::Mat::zeros(5, 1, CV_64F);

                std::cout << "\nCamera matrix (before):\n" << camera_matrix << std::endl;
                std::cout << "Distortion coefficients (before):\n" << distortion_coefficients.t() << std::endl;

                // Rotation and translation of the board in each calibration image
                std::vector<cv::Mat> rotations, translations;

                // Square pixels: keep fx / fy fixed at the initial ratio of 1
                reprojection_error = cv::calibrateCamera(point_list, corner_list, frame.size(),
                                                         camera_matrix, distortion_coefficients,
                                                         rotations, translations,
                                                         cv::CALIB_FIX_ASPECT_RATIO);

                std::cout << "\nCamera matrix (after):\n" << camera_matrix << std::endl;
                std::cout << "Distortion coefficients (after):\n" << distortion_coefficients.t() << std::endl;
                printf("Re-projection error: %.4f pixels (%zu images)\n\n", reprojection_error, corner_list.size());
            }
        }

        // Task 3: write the calibration to a file
        if (key == 'w') {
            if (reprojection_error < 0) {
                printf("Not calibrated yet, press 'c' first\n");
            } else if (saveCalibration("data/calibration.yml", camera_matrix, distortion_coefficients, reprojection_error)) {
                printf("Calibration saved to data/calibration.yml\n");
            } else {
                printf("Error: could not write data/calibration.yml\n");
            }
        }
    }

    cap.release();
    cv::destroyAllWindows();
    return 0;
}
