/*
  charuco.cpp
  Extension: AR on a ChArUco board, so the pose is found even when part of the board is hidden.

  A ChArUco board is a 10 x 7 checkerboard with a unique ArUco marker in each white square.
  The markers tell us which corners we are looking at, so any visible corners can be used.
  It has the same 9 x 6 internal corners as the plain checkerboard, so the same calibration,
  axes and rocket are reused.

  Usage: ./build/charuco [camera_id]      (run from the project folder)
         The board image is written to data/charuco_board.png; show it on a phone or print it.
  Keys:  a = show / hide the 3D axes
         f = mirror the camera image (for cameras that flip it; mirrored markers cannot be read)
         p = save screenshot to output/
         q = quit
*/
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>
#include "target.h"
#include "calib_io.h"
#include "draw.h"

const int MIN_CORNERS = 6;   // solvePnP needs at least 4; a few more keeps the pose stable
const float ROCKET_SCALE = 0.5f;

int main(int argc, char *argv[]) {
    int camera_id = (argc > 1) ? std::atoi(argv[1]) : 0;

    cv::Mat camera_matrix, distortion_coefficients;
    if (!loadCalibration("data/calibration.yml", camera_matrix, distortion_coefficients)) {
        printf("Error: could not read data/calibration.yml (run calibrate first)\n");
        return -1;
    }

    // 10 x 7 squares, square = 1 unit, marker = 0.7 of a square
    cv::aruco::Dictionary dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::aruco::CharucoBoard board(cv::Size(10, 7), 1.0f, 0.7f, dictionary);
    cv::aruco::CharucoDetector detector(board);

    cv::Mat board_image;
    board.generateImage(cv::Size(1000, 700), board_image, 20);
    cv::imwrite("data/charuco_board.png", board_image);
    printf("Board image saved -> data/charuco_board.png\n");

    cv::VideoCapture cap(camera_id);
    if (!cap.isOpened()) {
        printf("Error: could not open camera %d\n", camera_id);
        return -1;
    }

    // Corner i of the board has id i, in the same row-by-row order as the checkerboard,
    // so its world position is simply point_set[id]
    std::vector<cv::Vec3f> point_set = makePointSet();
    // Shrink the rocket about the board centre (4, -2.5, 0) so it fits the board better
    std::vector<Line3D> rocket = makeRocket();
    cv::Point3f centre(4, -2.5, 0);
    for (Line3D &line : rocket) {
        line.start = centre + (line.start - centre) * ROCKET_SCALE;
        line.end = centre + (line.end - centre) * ROCKET_SCALE;
    }
    bool show_axes = true;
    bool flip_frame = false;
    int screenshot_count = 0;
    cv::Mat frame;

    while (true) {
        cap >> frame;
        if (frame.empty()) {
            printf("Error: empty frame\n");
            break;
        }

        // Some cameras mirror the image; mirrored markers cannot be read, so allow flipping it back
        if (flip_frame) {
            cv::flip(frame, frame, 1);
        }

        std::vector<cv::Point2f> corners;
        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> marker_corners;
        std::vector<int> marker_ids;
        detector.detectBoard(frame, corners, ids, marker_corners, marker_ids);

        // Markers are found first; corners are then found between them
        if (!marker_ids.empty()) {
            cv::aruco::drawDetectedMarkers(frame, marker_corners, marker_ids);
        }
        if (!ids.empty()) {
            cv::aruco::drawDetectedCornersCharuco(frame, corners, ids, cv::Scalar(255, 0, 255));
        }

        if ((int)ids.size() >= MIN_CORNERS) {
            std::vector<cv::Vec3f> world_points;
            for (int id : ids) {
                world_points.push_back(point_set[id]);
            }

            cv::Mat rvec, tvec;
            cv::solvePnP(world_points, corners, camera_matrix, distortion_coefficients, rvec, tvec);

            if (show_axes) {
                drawAxes(frame, rvec, tvec, camera_matrix, distortion_coefficients);
            }
            drawObject(frame, rocket, rvec, tvec, camera_matrix, distortion_coefficients);
        }

        std::string text = "Markers: " + std::to_string(marker_ids.size()) + " / 35  Corners: " + std::to_string(ids.size()) + " / 54";
        cv::Scalar color = ((int)ids.size() >= MIN_CORNERS) ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
        cv::putText(frame, text, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1.0, color, 2);

        cv::imshow("ChArUco AR", frame);

        char key = (char)cv::waitKey(1);
        if (key == 'q') {
            break;
        } else if (key == 'a') {
            show_axes = !show_axes;
        } else if (key == 'f') {
            flip_frame = !flip_frame;
            printf("Mirror flip %s\n", flip_frame ? "on" : "off");
        } else if (key == 'p') {
            screenshot_count++;
            std::string name = "output/charuco_" + std::to_string(screenshot_count) + ".png";
            cv::imwrite(name, frame);
            printf("Screenshot saved -> %s\n", name.c_str());
        }
    }

    return 0;
}
