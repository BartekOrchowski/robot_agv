# AGV Robot Digital Twin – Sensor-Based Autonomous Delivery System

This project presents a digital twin of an autonomous AGV robot developed in Webots.
The robot follows a black line, detects ArUco markers, recognizes package colors, chooses the correct route, delivers packages to dedicated drop-off zones, and returns to the pickup point for the next delivery cycle.

The main goal of this project was not only to build a working robot simulation, but also to design and integrate a complete sensor-based decision system for an autonomous mobile robot.

---

## Project Preview

![AGV robot overview](results/06_overview.png)

---

## System Overview

The AGV robot is designed as a small autonomous delivery platform.
It uses multiple sensors and a state-machine-based control system to complete a full logistics mission:

1. Follow the black line on the map.
2. Detect ArUco markers placed at intersections and action points.
3. Stop at the pickup station.
4. Detect the color of the loaded package.
5. Select the correct route based on the package color.
6. Navigate to the correct drop-off zone.
7. Push the package out using a linear actuator.
8. Return to the pickup point and wait for the next package.

---

## My Role in the Project

This was a group project created by three people.
My responsibility was the sensor and control-logic part of the AGV system.

My contribution included:

* designing the sensor concept for the robot,
* selecting and positioning the cameras and lidar in the Webots model,
* defining how the robot should use camera data, ArUco markers and lidar information,
* designing the marker-based navigation logic,
* defining the mission flow and robot states,
* integrating color recognition, line following, marker detection and obstacle safety logic,
* testing and tuning the robot behavior in simulation.

The implementation was developed with AI-assisted coding.
My role was focused on system design, requirements definition, sensor integration, behavior logic, testing, debugging and validation of the final robot operation.

---

## Sensor System

The robot uses three main sensing modules:

### Downward Camera

The downward-facing camera is used for:

* black line detection,
* line following,
* ArUco marker detection,
* route decision support.

The line is detected from the camera image and converted into a line error value.
This error is then used by the differential-drive controller to keep the robot aligned with the path.

### Upward Camera

The upward-facing camera is used for package color recognition.

Detected package colors:

* red,
* yellow,
* blue.

Each color corresponds to a different drop-off marker and therefore a different route.

### Lidar

The lidar is used as a safety sensor.
It monitors the front area of the robot and stops the AGV when an obstacle is detected too close to the vehicle.

Special ArUco markers are also used to define safe zones where lidar behavior can be logically enabled or disabled depending on the mission context.

---

## Sensor Field of View

![Lidar and camera field of view](results/02_lidar_view.png.png)

![Sensor view near package station](results/04_red_package.png.png)

---

## ArUco-Based Navigation

ArUco markers are used as high-level navigation and action points.

Main marker logic:

| Marker ID | Function                                       |
| --------- | ---------------------------------------------- |
| 1         | Initial right turn after start                 |
| 2         | Main route decision intersection               |
| 3         | Package pickup station                         |
| 4         | Red package drop-off                           |
| 5         | Yellow package drop-off                        |
| 6         | Blue package drop-off                          |
| 0         | Additional turn used for the red package route |
| 7 / 8 / 9 | Lidar safe-zone control markers                |

The robot does not react to every visible marker in the same way.
The currently selected marker depends on the mission state, package color and current navigation context.

---

## Package Handling

The robot detects the package color using the upper camera and then assigns the correct destination:

| Package color | Drop-off marker |
| ------------- | --------------- |
| Red           | Marker 4        |
| Yellow        | Marker 5        |
| Blue          | Marker 6        |

After reaching the correct drop-off marker, the robot stops and activates a linear actuator to push the package out of the robot platform.

![Package pickup](results/01_package_pickup.png.png)

![Yellow package handling](results/05_yellow_package.png.png)

![Red package handling](results/03_red_package.png.png)

---

## Control Architecture

The robot controller is based on a finite state machine.

Main states include:

* line following,
* stopping on action markers,
* package pickup waiting,
* short reverse maneuver,
* 180-degree turn,
* line recovery,
* route turn left / right,
* package drop-off,
* actuator retraction,
* return to pickup point.

This structure makes the robot behavior easier to understand, debug and extend.

---

## Repository Structure

```text
.
├── assets/
│   └── aruco_markers/
├── controllers/
│   ├── generator/
│   └── kontroler_robota/
├── results/
│   ├── 01_package_pickup.png.png
│   ├── 02_lidar_view.png.png
│   ├── 03_red_package.png.png
│   ├── 04_red_package.png.png
│   ├── 05_yellow_package.png.png
│   └── 06_overview.png
├── worlds/
│   └── robot_kolo_bierne_offset_x2.wbt
├── .gitignore
└── README.md
```

---

## Main Controller Modules

The robot controller was divided into smaller Python modules:

| File                  | Responsibility                                            |
| --------------------- | --------------------------------------------------------- |
| `kontroler_robota.py` | Main Webots control loop and mission state machine        |
| `mission_config.py`   | Mission constants, marker IDs and tuning parameters       |
| `mission_state.py`    | Robot state definitions                                   |
| `vision_down.py`      | Line detection and ArUco detection from the bottom camera |
| `vision_up.py`        | Package color detection from the upper camera             |
| `aruco_logic.py`      | Marker selection and interpretation logic                 |
| `route_logic.py`      | Movement primitives and line recovery logic               |
| `drive_base.py`       | Differential drive control and line following             |
| `lidar.py`            | Obstacle detection and safe-zone logic                    |
| `package_actuator.py` | Linear actuator control for package drop-off              |
| `camera_wrapper.py`   | Webots camera image wrapper                               |
| `debug_tools.py`      | Debug printing and diagnostic output                      |

---

## Technologies Used

* Webots
* Python
* OpenCV
* NumPy
* ArUco markers
* Lidar-based obstacle detection
* Differential drive control
* Finite state machine logic

---

## Key Engineering Concepts Demonstrated

This project demonstrates:

* sensor placement and integration,
* multi-sensor robot perception,
* marker-based navigation,
* state-machine control,
* color-based decision making,
* lidar safety logic,
* autonomous route selection,
* actuator integration,
* simulation-based testing,
* AI-assisted engineering workflow.

---

## Project Goal

The project was developed as part of a digital twin / robotics simulation course.

The main engineering objective was to design a complete autonomous AGV behavior in simulation, with a strong focus on sensor integration and system-level decision logic rather than only low-level programming.

---

## Status

The robot successfully performs the main mission sequence:

* follows the line,
* detects markers,
* picks up a package,
* recognizes package color,
* selects the correct route,
* reaches the correct drop-off zone,
* releases the package,
* returns to the pickup point.
