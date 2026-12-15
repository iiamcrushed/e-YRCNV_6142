# e-Yantra-NV_6142
# e-Yantra NV_6142: Niti Vahan

Our codebase for the **e-Yantra Robotics Competition (eYRC) 2026-27, Niti Vahan** theme, built by **Team NV_6142**.

This repository holds our solutions to each task of the competition, from lane perception to path tracking to the full camera-only lap.

---

## Team NV_6142

| Name | GitHub |
|------|--------|
| Suyash Maurya | [@iiamcrushed](https://github.com/iiamcrushed) |
| Pathikrit Roy Choudhury | [@rcPathikrit](https://github.com/rcPathikrit) |
| Guru Anand Jha | [@glidy21](https://github.com/glidy21) |

---

## Repository Structure

```
e-YRCNV_6142/
├── task1a/    # Task 1A
├── task1b/    # Task 1B: path tracking controller
├── task1c/    # Task 1C: lane detection
├── task2a/    # Task 2A: camera-only lap
├── task2b/    # Task 2B
├── task2c/    # Task 2C
├── task3/     # Task 3
└── README.md
```

| Task | Folder | Summary |
|------|--------|---------|
| 1A | `task1a/` | _Add a one-line summary_ |
| 1B | `task1b/` | Stanley path-tracking controller with Ackermann steering |
| 1C | `task1c/` | Classical computer-vision lane detector |
| 2A | `task2a/` | Camera-only lap, reusing our Task 1 code |
| 2B | `task2b/` | _Add a one-line summary_ |
| 2C | `task2c/` | _Add a one-line summary_ |
| 3 | `task3/` | _Add a one-line summary_ |

---

## Highlights

### Task 1B: Path Tracking (`path_tracking.py`)

A **Stanley controller** that steers on both cross-track error and heading error.

- Gain `k = 0.5` on the cross-track term
- Steering angle is split into left and right wheel angles using **Ackermann geometry**
- Vehicle constants:

| Constant | Value (m) |
|----------|-----------|
| `WHEELBASE` | 0.120 |
| `TRACK_WIDTH` | 0.110 |
| `WHEEL_OFFSET` | 0.0275 |

### Task 1C: Lane Detection (`lane_detection.py`)

A classical OpenCV pipeline with no learned models:

1. Convert to **HLS** and threshold for **white** and **yellow** lane markings
2. Apply a **region-of-interest** mask
3. **Bird's-eye perspective warp** of the road
4. **Histogram peaks** to locate each lane line
5. Compute the **lane centre** as the line peak ±170 px in the warped view

### Task 2A: Camera-Only Lap (`task2a.py`)

The vehicle completes a lap using only the camera, driven by our Task 1 lane detection and path tracking code.

---

## Getting Started

### Prerequisites

- Python 3.x
- OpenCV
- NumPy
- _Add the simulator or platform required by the competition (e.g. CoppeliaSim, ROS 2) and its version_

### Installation

```bash
git clone https://github.com/iiamcrushed/e-YRCNV_6142.git
cd e-YRCNV_6142
pip install -r requirements.txt   # if you add one
```

### Running a task

Each task lives in its own folder. Open the folder and run the main script, for example:

```bash
cd task1c
python lane_detection.py
```

Check the comments at the top of each script for task-specific arguments and setup.

---

## About the Competition

The **e-Yantra Robotics Competition (eYRC)** is a national robotics competition run by IIT Bombay for undergraduate students. Teams solve a series of progressive tasks on a themed problem. This year's theme is **Niti Vahan**.

---

## License

_Add a license (e.g. MIT) or remove this section._

---

## Acknowledgements

- e-Yantra, IIT Bombay, for organizing the competition and providing the problem statements
