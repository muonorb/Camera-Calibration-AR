/*
  ar.cpp
  Tasks 4-6: estimate the board pose and draw virtual content on it.
  Extension: draw 3D models loaded from OBJ files.

  Usage: ./build/ar [camera_id] [model1.obj model2.obj ...]      (run from the project folder)
  Keys:  a = show / hide the 3D axes
         m = switch object: rocket -> model 1 -> model 2 -> ... -> rocket
         w = models: switch between shaded and wireframe
         p = save screenshot to output/
         q = quit
*/
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include "target.h"
#include "calib_io.h"
#include "model.h"
#include "draw.h"

int main(int argc, char *argv[]) {
    int camera_id = (argc > 1) ? std::atoi(argv[1]) : 0;

    // Load the calibration written by the calibrate program
    cv::Mat camera_matrix, distortion_coefficients;
    if (!loadCalibration("data/calibration.yml", camera_matrix, distortion_coefficients)) {
        printf("Error: could not read data/calibration.yml (run calibrate first)\n");
        return -1;
    }
    std::cout << "Camera matrix:\n" << camera_matrix << std::endl;
    std::cout << "Distortion coefficients:\n" << distortion_coefficients.t() << std::endl;

    cv::VideoCapture cap(camera_id);
    if (!cap.isOpened()) {
        printf("Error: could not open camera %d\n", camera_id);
        return -1;
    }

    cv::Mat frame;
    std::vector<cv::Point2f> corner_set;
    std::vector<cv::Vec3f> point_set = makePointSet();
    int frame_count = 0;
    int screenshot_count = 0;
    bool show_axes = true;
    std::vector<Line3D> rocket = makeRocket();

    // Extension: optional OBJ models, one per command-line argument after the camera id
    std::vector<Model> models;
    std::vector<std::string> model_names;
    for (int i = 2; i < argc; i++) {
        Model model;
        if (loadOBJ(argv[i], model)) {
            fitToBoard(model, 8.0);
            models.push_back(model);

            // Name shown on screen: file name without folder and ".obj"
            std::string name = argv[i];
            name = name.substr(name.find_last_of('/') + 1);
            model_names.push_back(name.substr(0, name.find_last_of('.')));

            printf("Loaded model %s: %zu vertices, %zu triangles\n", argv[i], model.vertices.size(), model.faces.size());
        } else {
            printf("Could not load model %s\n", argv[i]);
        }
    }

    int current_object = 0;     // 0 = rocket, 1..N = models
    bool shaded = true;         // how models are drawn

    while (true) {
        cap >> frame;
        if (frame.empty()) {
            printf("Error: empty frame\n");
            break;
        }

        bool found = findTarget(frame, corner_set);

        if (found) {
            // Task 4: board pose relative to the camera
            cv::Mat rvec, tvec;
            cv::solvePnP(point_set, corner_set, camera_matrix, distortion_coefficients, rvec, tvec);

            double rx = rvec.at<double>(0), ry = rvec.at<double>(1), rz = rvec.at<double>(2);
            double tx = tvec.at<double>(0), ty = tvec.at<double>(1), tz = tvec.at<double>(2);

            // Print every 10 frames so the terminal stays readable
            if (frame_count % 10 == 0) {
                printf("Rotation: (%6.3f, %6.3f, %6.3f) | Translation: (%7.3f, %7.3f, %7.3f)\n",
                       rx, ry, rz, tx, ty, tz);
            }

            char text[100];
            snprintf(text, sizeof(text), "R: %.2f %.2f %.2f", rx, ry, rz);
            cv::putText(frame, text, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
            snprintf(text, sizeof(text), "T: %.2f %.2f %.2f", tx, ty, tz);
            cv::putText(frame, text, cv::Point(20, 80), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);

            // Task 5: project and draw the 3D axes
            if (show_axes) {
                drawAxes(frame, rvec, tvec, camera_matrix, distortion_coefficients);
            }

            // Task 6: project and draw the virtual object (or an OBJ model, extension)
            if (current_object == 0) {
                drawObject(frame, rocket, rvec, tvec, camera_matrix, distortion_coefficients);
            } else if (shaded) {
                drawModelShaded(frame, models[current_object - 1], rvec, tvec, camera_matrix, distortion_coefficients);
            } else {
                drawModelWireframe(frame, models[current_object - 1], rvec, tvec, camera_matrix, distortion_coefficients);
            }
        } else {
            cv::putText(frame, "Target not found", cv::Point(20, 40),
                        cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 2);
        }

        std::string label = "Object: Rocket";
        if (current_object > 0) {
            label = "Object: " + model_names[current_object - 1] + (shaded ? " (shaded)" : " (wireframe)");
        }
        cv::putText(frame, label, cv::Point(20, 120), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 255), 2);

        cv::imshow("AR", frame);
        frame_count++;

        char key = (char)cv::waitKey(1);
        if (key == 'q') {
            break;
        }

        if (key == 'a') {
            show_axes = !show_axes;
        }

        if (key == 'm') {
            if (models.empty()) {
                printf("No model loaded. Run: ./build/ar 0 \"data/Alien Animal.obj\" data/Drone_obj.obj\n");
            } else {
                current_object = (current_object + 1) % (models.size() + 1);
            }
        }

        if (key == 'w') {
            shaded = !shaded;
        }

        // Save a screenshot for the report
        if (key == 'p') {
            screenshot_count++;
            std::string filename = "output/ar_" + std::to_string(screenshot_count) + ".png";
            cv::imwrite(filename, frame);
            printf("Screenshot saved -> %s\n", filename.c_str());
        }
    }

    cap.release();
    cv::destroyAllWindows();
    return 0;
}
