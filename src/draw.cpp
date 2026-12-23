/*
  draw.cpp
  Drawing on the board: 3D axes (Task 5) and the virtual rocket (Task 6).
  Shared by the checkerboard and ChArUco AR programs.
*/
#include "draw.h"
#include <cmath>

// Task 5: draw 3D axes at the board origin (X red, Y green, Z blue)
void drawAxes(cv::Mat &frame, const cv::Mat &rvec, const cv::Mat &tvec,
              const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients) {
    float length = 3.0;   // axis length in squares
    std::vector<cv::Point3f> axis_points = {
        {0, 0, 0},          // origin (first corner)
        {length, 0, 0},     // X
        {0, length, 0},     // Y
        {0, 0, length}      // Z (towards the camera)
    };

    // 3D points -> 2D image points using the current pose and the calibration
    std::vector<cv::Point2f> image_points;
    cv::projectPoints(axis_points, rvec, tvec, camera_matrix, distortion_coefficients, image_points);

    cv::arrowedLine(frame, image_points[0], image_points[1], cv::Scalar(0, 0, 255), 4);   // X red
    cv::arrowedLine(frame, image_points[0], image_points[2], cv::Scalar(0, 255, 0), 4);   // Y green
    cv::arrowedLine(frame, image_points[0], image_points[3], cv::Scalar(255, 0, 0), 4);   // Z blue
}

// Point on a circle around the rocket's vertical axis (board centre x = 4, y = -2.5)
static cv::Point3f ringPoint(float radius, float angle_deg, float z) {
    float a = angle_deg * CV_PI / 180.0f;
    return cv::Point3f(4 + radius * std::cos(a), -2.5f + radius * std::sin(a), z);
}

// Task 6: a rocket standing upright above the middle of the board (Z points up, out of the board)
std::vector<Line3D> makeRocket() {
    std::vector<Line3D> lines;
    cv::Scalar grey(200, 200, 200), red(0, 0, 255), blue(255, 0, 0), cyan(255, 255, 0), orange(0, 140, 255);

    float radius = 1.0;
    float body_bottom = 2.0, body_top = 7.0, nose_tip = 9.5;
    int sides = 8;

    // Body: 8-sided tube (bottom ring, top ring, vertical edges)
    for (int i = 0; i < sides; i++) {
        float a1 = i * 360.0f / sides, a2 = (i + 1) * 360.0f / sides;
        lines.push_back({ringPoint(radius, a1, body_bottom), ringPoint(radius, a2, body_bottom), grey});
        lines.push_back({ringPoint(radius, a1, body_top), ringPoint(radius, a2, body_top), grey});
        lines.push_back({ringPoint(radius, a1, body_bottom), ringPoint(radius, a1, body_top), grey});
    }

    // Nose cone: from the top ring to a single tip
    cv::Point3f tip(4, -2.5, nose_tip);
    for (int i = 0; i < sides; i++) {
        lines.push_back({ringPoint(radius, i * 360.0f / sides, body_top), tip, red});
    }

    // Fins: 4 triangles sticking out from the bottom of the body
    for (int i = 0; i < 4; i++) {
        float a = i * 90.0f;
        cv::Point3f fin_top = ringPoint(radius, a, body_bottom + 1.5f);
        cv::Point3f fin_out = ringPoint(radius + 1.2f, a, body_bottom - 0.4f);
        cv::Point3f fin_bottom = ringPoint(radius, a, body_bottom);
        lines.push_back({fin_top, fin_out, blue});
        lines.push_back({fin_out, fin_bottom, blue});
    }

    // Window: small circle on one side of the body (makes the rocket asymmetric)
    int window_sides = 12;
    float window_r = 0.35, window_z = 5.5;
    for (int i = 0; i < window_sides; i++) {
        float a1 = i * 2 * CV_PI / window_sides, a2 = (i + 1) * 2 * CV_PI / window_sides;
        cv::Point3f p1(5.0, -2.5f + window_r * std::cos(a1), window_z + window_r * std::sin(a1));
        cv::Point3f p2(5.0, -2.5f + window_r * std::cos(a2), window_z + window_r * std::sin(a2));
        lines.push_back({p1, p2, cyan});
    }

    // Exhaust flame: cone from a small ring under the body down to a point
    cv::Point3f flame_tip(4, -2.5, 0.5);
    for (int i = 0; i < sides; i++) {
        lines.push_back({ringPoint(0.6f, i * 360.0f / sides, body_bottom), flame_tip, orange});
    }

    return lines;
}

// Task 6: project each line's endpoints into the image and draw the line
void drawObject(cv::Mat &frame, const std::vector<Line3D> &lines, const cv::Mat &rvec, const cv::Mat &tvec,
                const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients) {
    std::vector<cv::Point3f> points_3d;
    for (const Line3D &line : lines) {
        points_3d.push_back(line.start);
        points_3d.push_back(line.end);
    }

    std::vector<cv::Point2f> points_2d;
    cv::projectPoints(points_3d, rvec, tvec, camera_matrix, distortion_coefficients, points_2d);

    // points_2d[2i] and points_2d[2i + 1] are the two ends of line i
    for (size_t i = 0; i < lines.size(); i++) {
        cv::line(frame, points_2d[2 * i], points_2d[2 * i + 1], lines[i].color, 3);
    }
}
