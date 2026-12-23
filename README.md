# Camera Calibration and Augmented Reality in C++

A real-time augmented reality system built with C++ and OpenCV. It calibrates a camera from
checkerboard images, estimates the 6-DoF pose of a target in every frame, and renders virtual 3D
content that stays attached to it: coordinate axes, a wireframe rocket, and full 3D models loaded from
OBJ files with flat shading. Beyond the checkerboard, it tracks **ChArUco boards** (robust to partial
occlusion) and **any textured picture** such as a book cover, using ORB features, RANSAC and a planar
pose solver, with no special marker needed.

**Demo video:** [AR demo](https://drive.google.com/file/d/1Anlo3s_OBeRd0Tk0BklJQE4jHLkhhm3W/view?usp=sharing)

## Results

| Pose and 3D axes | Virtual rocket | OBJ model (shaded) |
|:---:|:---:|:---:|
| ![](assets/axes.jpg) | ![](assets/rocket_1.jpg) | ![](assets/model_drone_1.jpg) |
| **ChArUco, partly covered** | **Markerless AR on a book cover** | **Harris corners** |
| ![](assets/charuco_partial.jpg) | ![](assets/picture_1.jpg) | ![](assets/features_b8.jpg) |

**Calibration** (14 images, 1920 × 1080):

| | |
|---|---|
| Re-projection error | **0.384 px** (every individual image between 0.27 and 0.55 px) |
| Focal length | fx = fy = 1349.6 px |
| Principal point | (967.3, 544.3) |

A key finding for markerless tracking: on the same set of inlier matches, RANSAC's own pose was 49°
off in rotation, while the planar IPPE solver recovered the correct pose. The full analysis is in
[report/report.pdf](report/report.pdf).

## Programs

| Program | What it does |
|---|---|
| `calibrate` | Detects the checkerboard, collects calibration views and calibrates the camera |
| `ar` | Estimates the board pose and draws 3D axes, a rocket, or OBJ models (wireframe or shaded) |
| `features` | Live Harris corner detection with adjustable threshold and block size |
| `charuco` | AR on a ChArUco board; keeps tracking when part of the board is covered |
| `picture_ar` | Markerless AR on any textured picture using ORB features |

## Requirements

- C++17 compiler
- [OpenCV](https://opencv.org/) 4 or 5 (tested with 5.0; Homebrew: `brew install opencv`)
- CMake 3.16 or newer
- A webcam

## Build

```bash
cmake -S . -B build
cmake --build build
```

This builds five programs in `build/`. **Run them from the repository root** (not from inside
`build/`) so they can find `data/` and `output/`. The first argument of every program is the camera
number; `0` is the built-in webcam.

## Usage

A calibration for the camera used in this project is already in `data/calibration.yml`. For a
different camera, run `calibrate` first. `ar`, `charuco` and `picture_ar` all need this file.

**Keys only work when the video window is selected.** Click on it before pressing a key.

### `calibrate`

```bash
./build/calibrate 0
```

Show `data/checkerboard.png` (9 × 6 internal corners) on a phone or print it and tape it flat.

1. Hold the board in view until it shows "Target found: 54 corners".
2. Press `s` 12-15 times, changing the angle, rotation and distance each time.
3. Press `c` to calibrate. The terminal prints the camera matrix, distortion coefficients and
   re-projection error.
4. Press `w` to save to `data/calibration.yml`, then `q`.

`r` clears all saved views. Captures go to `output/calib_N.png` (and `_corners.png` with the corners
drawn).

### `ar`

```bash
./build/ar 0                                           # axes + rocket
./build/ar 0 data/your_model.obj                       # with a 3D model
./build/ar 0 "data/model one.obj" data/model_two.obj   # several models
```

**3D models are not included in this repository.** To use one, download any open-source Wavefront
`.obj` model (for example from [Sketchfab](https://sketchfab.com/features/free-3d-models),
[Free3D](https://free3d.com/3d-models/obj) or [TurboSquid's free section](https://www.turbosquid.com/Search/3D-Models/free/obj)),
place the `.obj` file in the `data/` folder and pass its path after the camera number. The terminal
prints `Loaded model: ... vertices, ... triangles` when it loads. The results above used open-source
Alien Animal, Drone and Formula 1 models.

| Key | Action |
|---|---|
| `a` | Show / hide the 3D axes (X red, Y green, Z blue toward the camera) |
| `m` | Cycle Rocket → Model wireframe → Model shaded (when models are loaded) |
| `p` | Save a screenshot to `output/` |
| `q` | Quit |

The board's rotation and translation are shown on screen and printed to the terminal. Loaded models
are rotated upright, scaled to the board and centred on it automatically.

**Using your own model:** Wavefront `.obj`, Y-up (Blender: File > Export > Wavefront .obj). Vertices
and faces are read; each `usemtl` material group gets its own colour. Texture coordinates and normals
are ignored, and negative (relative) face indices are not supported. Use quotes for paths with spaces.

### `features`

```bash
./build/features 0
```

Hold up any detailed picture. Harris corners are marked in red. Sliders control the threshold
(percentage of the strongest response) and the block size. `p` saves a screenshot, `q` quits.

### `charuco`

```bash
./build/charuco 0
```

The board is generated on start as `data/charuco_board.png`; show it full screen on a phone or print
it. Every white square has a unique marker, so tracking continues when part of the board is hidden.
The rocket is drawn when at least 6 corners are found.

| Key | Action |
|---|---|
| `a` | Show / hide the 3D axes |
| `f` | Mirror the camera image (for cameras that flip it; mirrored markers cannot be read) |
| `p` | Save a screenshot |
| `q` | Quit |

### `picture_ar`

```bash
./build/picture_ar 0                       # select a new reference picture
./build/picture_ar 0 data/reference.png    # reuse a saved reference
```

1. Hold a detailed picture (book cover, poster) flat and facing the camera.
2. Press `r`, drag a box around the picture and press **Enter**. The crop is saved as
   `data/reference.png`.
3. Move and tilt the picture; the rocket stays on it.

| Key | Action |
|---|---|
| `r` | Select a new reference picture |
| `a` | Show / hide the 3D axes |
| `k` | Show / hide the matched keypoints (inliers in green) |
| `p` | Save a screenshot |
| `q` | Quit |

Match and inlier counts are shown at the top; the rocket is drawn when at least 15 inliers are found.
Plain or repetitive pictures do not give enough features.

## Data

| File / folder | Contents |
|---|---|
| `data/checkerboard.png` | 10 × 7 checkerboard target |
| `data/charuco_board.png` | ChArUco board target |
| `data/calibration_images/` | the 14 views used for calibration (1920 × 1080) |
| `data/calibration.yml` | resulting camera matrix, distortion coefficients and error |
| `data/reference.png` | reference picture for `picture_ar` |
| `data/*.obj` | your 3D models (not included; add your own, see [`ar`](#ar)) |

## Project structure

```
.
├── src/
│   ├── calibrate.cpp       # calibration program
│   ├── ar.cpp              # checkerboard AR and OBJ models
│   ├── features.cpp        # Harris corners
│   ├── charuco.cpp         # ChArUco AR
│   ├── picture_ar.cpp      # markerless AR with ORB
│   ├── target.*            # checkerboard detection and 3D corner positions
│   ├── calib_io.*          # read / write the calibration file
│   ├── draw.*              # axes and rocket rendering
│   └── model.*             # OBJ loading and rendering
├── data/                   # targets, calibration images and file (add .obj models here)
├── report/                 # report PDF, LaTeX source and figures
├── assets/                 # images used in this README
└── CMakeLists.txt
```

## Troubleshooting

| Problem | Fix |
|---|---|
| Keys do nothing | Click on the video window first |
| `could not read data/calibration.yml` | Run `calibrate` and press `w`; run from the repository root |
| "Target not found" | Show the whole board, keep fingers off the squares, reduce glare |
| `Could not load model` | Check the path and quotes; run from the repository root |
| `could not open camera 0` | Allow camera access (System Settings > Privacy & Security > Camera) or try camera `1` |

## Author

Akashdeep Gangatkar Madhusudhan

Built as part of CS 5330 Computer Vision at Northeastern University (Prof. Bruce A. Maxwell).
