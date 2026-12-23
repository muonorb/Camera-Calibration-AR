/*
  picture_ar.cpp
  Extension (Uber 2): AR on any textured picture (book cover, poster) using ORB features
  instead of the checkerboard.

  The picture is treated as a flat target at Z = 0. Each ORB keypoint on the reference
  picture gets a 3D position from its pixel position. In every frame, keypoints are matched
  to the reference, and solvePnPRansac finds the pose from the matches (ignoring wrong ones).

  Usage: ./build/picture_ar [camera_id] [reference_image]      (run from the project folder)
         Without a reference image, press r, then drag a box around the picture.
  Keys:  r = select a new reference picture from the current frame
         a = show / hide the 3D axes
         k = show / hide the matched keypoints
         p = save screenshot to output/
         q = quit
*/
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include <opencv2/features.hpp>
#include "calib_io.h"
#include "draw.h"

const float RATIO = 0.75f;     // Lowe's ratio test: best match must be clearly better than the 2nd best
const int MIN_INLIERS = 15;    // matches that agree on the pose before we draw

// Reference picture: its keypoints, descriptors and their 3D positions on the target
struct Reference {
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;
    std::vector<cv::Point3f> world_points;
};

// Find ORB features on the picture and give each a 3D position.
// The picture is scaled to 9 units wide and centred where the board centre was (4, -2.5),
// so the rocket from Task 6 stands in the middle of the picture. Y points up, as on the board.
bool makeReference(const cv::Mat &picture, cv::Ptr<cv::ORB> orb, Reference &ref) {
    ref = Reference();
    orb->detectAndCompute(picture, cv::noArray(), ref.keypoints, ref.descriptors);
    if (ref.keypoints.size() < 50) {
        printf("Only %zu features on the reference; pick a picture with more texture\n", ref.keypoints.size());
        return false;
    }

    float scale = 9.0f / picture.cols;
    for (const cv::KeyPoint &kp : ref.keypoints) {
        float x = (kp.pt.x - picture.cols / 2.0f) * scale + 4.0f;
        float y = -(kp.pt.y - picture.rows / 2.0f) * scale - 2.5f;
        ref.world_points.push_back(cv::Point3f(x, y, 0));
    }
    printf("Reference set: %zu features\n", ref.keypoints.size());
    return true;
}

int main(int argc, char *argv[]) {
    int camera_id = (argc > 1) ? std::atoi(argv[1]) : 0;

    cv::Mat camera_matrix, distortion_coefficients;
    if (!loadCalibration("data/calibration.yml", camera_matrix, distortion_coefficients)) {
        printf("Error: could not read data/calibration.yml (run calibrate first)\n");
        return -1;
    }

    cv::Ptr<cv::ORB> orb = cv::ORB::create(1500);
    cv::BFMatcher matcher(cv::NORM_HAMMING);   // ORB descriptors are binary

    Reference ref;
    bool has_reference = false;
    if (argc > 2) {
        cv::Mat picture = cv::imread(argv[2]);
        if (picture.empty()) {
            printf("Could not read %s\n", argv[2]);
        } else {
            has_reference = makeReference(picture, orb, ref);
        }
    }

    cv::VideoCapture cap(camera_id);
    if (!cap.isOpened()) {
        printf("Error: could not open camera %d\n", camera_id);
        return -1;
    }

    std::vector<Line3D> rocket = makeRocket();
    bool show_axes = true, show_keypoints = true;
    int screenshot_count = 0;
    cv::Mat frame;

    while (true) {
        cap >> frame;
        if (frame.empty()) {
            printf("Error: empty frame\n");
            break;
        }
        cv::Mat display = frame.clone();
        std::string status = "Press r to select a reference picture";
        cv::Scalar status_color(0, 255, 255);

        if (has_reference) {
            std::vector<cv::KeyPoint> keypoints;
            cv::Mat descriptors;
            orb->detectAndCompute(frame, cv::noArray(), keypoints, descriptors);

            // Match frame features to the reference, keep only clear matches
            std::vector<cv::Point3f> world_points;
            std::vector<cv::Point2f> image_points;
            if (!descriptors.empty()) {
                std::vector<std::vector<cv::DMatch>> knn;
                matcher.knnMatch(descriptors, ref.descriptors, knn, 2);
                for (const auto &m : knn) {
                    if (m.size() == 2 && m[0].distance < RATIO * m[1].distance) {
                        image_points.push_back(keypoints[m[0].queryIdx].pt);
                        world_points.push_back(ref.world_points[m[0].trainIdx]);
                    }
                }
            }

            // RANSAC finds which matches agree (inliers); the pose is then re-solved from the inliers
            // with IPPE, a solver for flat targets, which is more accurate than RANSAC's own estimate
            std::vector<int> inliers;
            cv::Mat rvec, tvec;
            if (image_points.size() >= MIN_INLIERS) {
                cv::solvePnPRansac(world_points, image_points, camera_matrix, distortion_coefficients,
                                   rvec, tvec, false, 200, 6.0, 0.99, inliers);
            }
            if ((int)inliers.size() >= MIN_INLIERS) {
                std::vector<cv::Point3f> inlier_world;
                std::vector<cv::Point2f> inlier_image;
                for (int i : inliers) {
                    inlier_world.push_back(world_points[i]);
                    inlier_image.push_back(image_points[i]);
                }
                cv::solvePnP(inlier_world, inlier_image, camera_matrix, distortion_coefficients,
                             rvec, tvec, false, cv::SOLVEPNP_IPPE);
            }

            if (show_keypoints) {
                for (int i : inliers) {
                    cv::circle(display, image_points[i], 4, cv::Scalar(0, 255, 0), -1);
                }
            }

            status = "Matches: " + std::to_string(image_points.size()) + "  Inliers: " + std::to_string(inliers.size());
            if ((int)inliers.size() >= MIN_INLIERS) {
                if (show_axes) {
                    drawAxes(display, rvec, tvec, camera_matrix, distortion_coefficients);
                }
                drawObject(display, rocket, rvec, tvec, camera_matrix, distortion_coefficients);
                status_color = cv::Scalar(0, 255, 0);
            } else {
                status_color = cv::Scalar(0, 0, 255);
            }
        }

        cv::putText(display, status, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1.0, status_color, 2);
        cv::imshow("Picture AR", display);

        char key = (char)cv::waitKey(1);
        if (key == 'q') {
            break;
        } else if (key == 'r') {
            // Hold the picture flat and facing the camera, then drag a box around it
            cv::Rect box = cv::selectROI("Picture AR", frame);
            if (box.area() > 0) {
                cv::Mat picture = frame(box).clone();
                cv::imwrite("data/reference.png", picture);
                has_reference = makeReference(picture, orb, ref);
            }
        } else if (key == 'a') {
            show_axes = !show_axes;
        } else if (key == 'k') {
            show_keypoints = !show_keypoints;
        } else if (key == 'p') {
            screenshot_count++;
            std::string name = "output/picture_ar_" + std::to_string(screenshot_count) + ".png";
            cv::imwrite(name, display);
            printf("Screenshot saved -> %s\n", name.c_str());
        }
    }

    return 0;
}
