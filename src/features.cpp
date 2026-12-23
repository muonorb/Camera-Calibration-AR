/*
  features.cpp
  Task 7: detect Harris corners live on video, on a pattern of our own choice.

  Usage: ./build/features [camera_id]      (run from the project folder)
  Trackbars: Threshold % = keep corners above this % of the strongest response
             Block size  = size of the neighbourhood each corner is measured over
  Keys:  p = save screenshot to output/
         q = quit
*/
#include <cstdio>
#include <cstdlib>
#include <string>
#include <opencv2/opencv.hpp>

int main(int argc, char *argv[]) {
    int camera_id = (argc > 1) ? std::atoi(argv[1]) : 0;

    cv::VideoCapture cap(camera_id);
    if (!cap.isOpened()) {
        printf("Error: could not open camera %d\n", camera_id);
        return -1;
    }

    const std::string window = "Features";
    cv::namedWindow(window);
    cv::createTrackbar("Threshold %", window, nullptr, 100);
    cv::createTrackbar("Block size", window, nullptr, 10);
    cv::setTrackbarPos("Threshold %", window, 10);
    cv::setTrackbarPos("Block size", window, 2);

    cv::Mat frame, gray, response, local_max;
    int screenshot_count = 0;

    while (true) {
        cap >> frame;
        if (frame.empty()) {
            printf("Error: empty frame\n");
            break;
        }

        int threshold_percent = std::max(1, cv::getTrackbarPos("Threshold %", window));
        int block_size = std::max(2, cv::getTrackbarPos("Block size", window));

        // Harris corner response for every pixel
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        gray.convertTo(gray, CV_32F);
        cv::cornerHarris(gray, response, block_size, 3, 0.04);

        double max_response;
        cv::minMaxLoc(response, nullptr, &max_response);
        double threshold = max_response * threshold_percent / 100.0;

        // Keep only local maxima above the threshold, so each corner is marked once
        cv::dilate(response, local_max, cv::Mat());
        int count = 0;
        for (int y = 0; y < response.rows; y++) {
            for (int x = 0; x < response.cols; x++) {
                float r = response.at<float>(y, x);
                if (r > threshold && r == local_max.at<float>(y, x)) {
                    cv::circle(frame, cv::Point(x, y), 5, cv::Scalar(0, 0, 255), 2);
                    count++;
                }
            }
        }

        char text[100];
        snprintf(text, sizeof(text), "Corners: %d  Threshold: %d%%  Block: %d", count, threshold_percent, block_size);
        cv::putText(frame, text, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);

        cv::imshow(window, frame);

        char key = cv::waitKey(10);
        if (key == 'q') {
            break;
        } else if (key == 'p') {
            screenshot_count++;
            std::string name = "output/features_" + std::to_string(screenshot_count) + ".png";
            cv::imwrite(name, frame);
            printf("Saved %s\n", name.c_str());
        }
    }

    return 0;
}
