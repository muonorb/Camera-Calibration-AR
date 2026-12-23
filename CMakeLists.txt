cmake_minimum_required(VERSION 3.16)
project(Project4_Calibration_AR CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)

# Shared code used by more than one program
add_library(target_lib src/target.cpp src/calib_io.cpp src/model.cpp src/draw.cpp)
target_include_directories(target_lib PUBLIC src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(target_lib PUBLIC ${OpenCV_LIBS})

# Program 1: Tasks 1-3 (detect target, select calibration images, calibrate)
add_executable(calibrate src/calibrate.cpp)
target_link_libraries(calibrate PRIVATE target_lib)

# Program 2: Tasks 4-6 (camera pose, projected axes, virtual object)
add_executable(ar src/ar.cpp)
target_link_libraries(ar PRIVATE target_lib)

# Program 3: Task 7 (Harris corner features)
add_executable(features src/features.cpp)
target_link_libraries(features PRIVATE ${OpenCV_LIBS})

# Program 4: Extension (AR on a ChArUco board, works with a partly hidden board)
add_executable(charuco src/charuco.cpp)
target_link_libraries(charuco PRIVATE target_lib)

# Program 5: Extension Uber 2 (AR on any textured picture using ORB features)
add_executable(picture_ar src/picture_ar.cpp)
target_link_libraries(picture_ar PRIVATE target_lib)
