/*
  model.cpp
  Extension: OBJ model loading and drawing.
*/
#include "model.h"
#include <algorithm>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <opencv2/geometry.hpp>

// One colour per material group (BGR)
static const std::vector<cv::Scalar> COLORS = {
    {80, 200, 80}, {60, 120, 230}, {220, 160, 60}, {200, 80, 200}, {80, 220, 240}, {180, 180, 180}
};

bool loadOBJ(const std::string &filename, Model &model) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        return false;
    }

    std::map<std::string, int> material_ids;
    int current_material = 0;
    std::set<std::pair<int, int>> edge_set;
    std::string line;

    while (std::getline(file, line)) {
        std::istringstream ss(line);
        std::string type;
        ss >> type;

        if (type == "v") {
            // Vertex: v x y z
            float x, y, z;
            ss >> x >> y >> z;
            model.vertices.push_back(cv::Point3f(x, y, z));
        } else if (type == "usemtl") {
            // Material group: give each new name the next id
            std::string name;
            ss >> name;
            if (material_ids.count(name) == 0) {
                int id = material_ids.size();
                material_ids[name] = id;
            }
            current_material = material_ids[name];
        } else if (type == "f") {
            // Face: f v1/vt1/vn1 v2/vt2/vn2 ...  (only the vertex index is used, OBJ counts from 1)
            std::vector<int> ids;
            std::string token;
            while (ss >> token) {
                ids.push_back(std::stoi(token.substr(0, token.find('/'))) - 1);
            }
            // Split polygons into triangles (fan from the first vertex)
            for (size_t i = 1; i + 1 < ids.size(); i++) {
                model.faces.push_back(cv::Vec3i(ids[0], ids[i], ids[i + 1]));
                model.face_material.push_back(current_material);
            }
            // Store each polygon edge once
            for (size_t i = 0; i < ids.size(); i++) {
                int a = ids[i], b = ids[(i + 1) % ids.size()];
                edge_set.insert({std::min(a, b), std::max(a, b)});
            }
        }
    }

    model.edges.assign(edge_set.begin(), edge_set.end());
    model.num_materials = std::max(1, (int)material_ids.size());
    return !model.vertices.empty();
}

void fitToBoard(Model &model, float length) {
    // Rotate upright: OBJ (x, y, z) with Y up  ->  board (x, -z, y) with Z up
    for (cv::Point3f &p : model.vertices) {
        p = cv::Point3f(p.x, -p.z, p.y);
    }

    // Bounding box
    cv::Point3f lo = model.vertices[0], hi = model.vertices[0];
    for (const cv::Point3f &p : model.vertices) {
        lo = cv::Point3f(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z));
        hi = cv::Point3f(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z));
    }

    // Scale so the longest horizontal side is `length` squares
    float scale = length / std::max(hi.x - lo.x, hi.y - lo.y);

    // Centre over the board (x = 4, y = -2.5), bottom 0.5 squares above it
    cv::Point3f centre((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, lo.z);
    for (cv::Point3f &p : model.vertices) {
        p = cv::Point3f((p.x - centre.x) * scale + 4.0f,
                        (p.y - centre.y) * scale - 2.5f,
                        (p.z - centre.z) * scale + 0.5f);
    }
}

void drawModelWireframe(cv::Mat &frame, const Model &model, const cv::Mat &rvec, const cv::Mat &tvec,
                        const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients) {
    std::vector<cv::Point2f> points_2d;
    cv::projectPoints(model.vertices, rvec, tvec, camera_matrix, distortion_coefficients, points_2d);

    for (const auto &edge : model.edges) {
        cv::line(frame, points_2d[edge.first], points_2d[edge.second], cv::Scalar(80, 220, 80), 1);
    }
}

void drawModelShaded(cv::Mat &frame, const Model &model, const cv::Mat &rvec, const cv::Mat &tvec,
                     const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients) {
    // Vertices in the image
    std::vector<cv::Point2f> points_2d;
    cv::projectPoints(model.vertices, rvec, tvec, camera_matrix, distortion_coefficients, points_2d);

    // Vertices in camera coordinates (needed for depth and lighting)
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    cv::Matx33d Rm(R);
    cv::Vec3d t(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
    std::vector<cv::Vec3d> cam(model.vertices.size());
    for (size_t i = 0; i < model.vertices.size(); i++) {
        const cv::Point3f &p = model.vertices[i];
        cam[i] = Rm * cv::Vec3d(p.x, p.y, p.z) + t;
    }

    // Painter's algorithm: draw the farthest triangles first
    std::vector<std::pair<double, int>> order;
    for (size_t f = 0; f < model.faces.size(); f++) {
        const cv::Vec3i &tri = model.faces[f];
        double depth = cam[tri[0]][2] + cam[tri[1]][2] + cam[tri[2]][2];
        order.push_back({depth, (int)f});
    }
    std::sort(order.begin(), order.end(), [](const auto &a, const auto &b) { return a.first > b.first; });

    for (const auto &item : order) {
        const cv::Vec3i &tri = model.faces[item.second];

        // Brightness from the angle between the face and the viewing direction
        cv::Vec3d normal = (cam[tri[1]] - cam[tri[0]]).cross(cam[tri[2]] - cam[tri[0]]);
        cv::Vec3d to_camera = -(cam[tri[0]] + cam[tri[1]] + cam[tri[2]]) / 3.0;
        double n = cv::norm(normal) * cv::norm(to_camera);
        double light = (n > 0) ? std::abs(normal.dot(to_camera)) / n : 0;
        double brightness = 0.25 + 0.75 * light;

        cv::Scalar color = COLORS[model.face_material[item.second] % COLORS.size()] * brightness;

        cv::Point triangle[3] = {points_2d[tri[0]], points_2d[tri[1]], points_2d[tri[2]]};
        cv::fillConvexPoly(frame, triangle, 3, color, cv::LINE_8);
    }
}
