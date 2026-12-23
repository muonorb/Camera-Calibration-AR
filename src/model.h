/*
  model.h
  Extension: load a 3D model from an OBJ file and draw it on the board,
  either as a wireframe or as a shaded solid.
*/
#ifndef MODEL_H
#define MODEL_H

#include <string>
#include <vector>
#include <opencv2/opencv.hpp>

struct Model {
    std::vector<cv::Point3f> vertices;
    std::vector<cv::Vec3i> faces;                 // triangles (vertex indices)
    std::vector<int> face_material;               // material group of each face
    std::vector<std::pair<int, int>> edges;       // unique edges, for the wireframe
    int num_materials = 0;
};

// Read vertices, faces and material groups from an OBJ file
bool loadOBJ(const std::string &filename, Model &model);

// Rotate the model upright (OBJ Y-up -> board Z-up), scale it to `length` squares
// and centre it over the board, floating slightly above it
void fitToBoard(Model &model, float length);

void drawModelWireframe(cv::Mat &frame, const Model &model, const cv::Mat &rvec, const cv::Mat &tvec,
                        const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients);

void drawModelShaded(cv::Mat &frame, const Model &model, const cv::Mat &rvec, const cv::Mat &tvec,
                     const cv::Mat &camera_matrix, const cv::Mat &distortion_coefficients);

#endif
