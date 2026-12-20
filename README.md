# TEAM---42-SANCHARANETRA
Swarm Drones for Disaster Management
# SANCHARANETRA — Swarm Drones for Disaster Management

**Project Code:** HWA26-G5WB  
**Team:** 42  
**Hall:** 2.1

## Overview

SANCHARANETRA is a cooperative multi-UAV disaster-response system designed to support search and rescue, victim detection, disaster-area assessment, and emergency supply delivery.

The system is designed around four UAVs:

- **UAV 1:** Search and rescue
- **UAV 2:** Search and rescue
- **UAV 3:** Search and rescue
- **UAV 4:** Emergency supply delivery

A Ground Control Station (GCS) supports mission monitoring, operator access, telemetry, and coordination.

The project combines ROS 2, PX4, Gazebo, computer vision, LiDAR-based perception, and a web-based control interface.

## Problem Statement

During floods, earthquakes, and other disasters, locating survivors and delivering emergency supplies can be difficult due to damaged infrastructure, unsafe terrain, and limited accessibility.

SANCHARANETRA aims to support disaster-response teams through cooperative UAV search, automated victim detection, environmental assessment, and coordinated supply-delivery workflows.

## Project Objectives

- Divide disaster-affected areas into search regions.
- Coordinate multiple UAVs during search missions.
- Detect people using camera-based perception.
- Assess obstacles and environmental conditions using LiDAR.
- Support emergency supply-delivery workflows.
- Provide a centralized Ground Control Station.
- Implement role-based access and secure operator workflows.
- Support English, Telugu, and Hindi interfaces.

## System Architecture

```text
                       GROUND CONTROL STATION
                         React + FastAPI
                               |
                       Mission Coordination
                               |
                       Swarm Communication
                               |
              +----------------+----------------+
              |                |                |
            UAV 1            UAV 2            UAV 3
         Search & Rescue  Search & Rescue  Search & Rescue
              |                |                |
              +----------------+----------------+
                               |
                             UAV 4
                        Supply Delivery

                   ROS 2 + PX4 + Gazebo
```

## Technology Stack

| Component | Technologies |
|---|---|
| Flight control | PX4 |
| Robotics middleware | ROS 2 Humble |
| Simulation | Gazebo Sim 8 / Harmonic |
| Programming | Python |
| Computer vision | YOLO-based detection, OpenCV |
| Range sensing | LiDAR |
| Backend | FastAPI |
| Frontend | React, Vite |
| Security | Authentication, role-based access control |
| Visualization | Gazebo, RViz, GCS |

## Repository Structure

```text
MY_AUTONOMOUS_DRONE_SWARM/
│
├── assets/
│   └── Simulation and project assets
│
├── docs/
│   ├── archive/
│   └── dependencies/
│
├── gcs/
│   ├── backend/
│   └── frontend/
│
├── px4_custom/
│   ├── airframes/
│   ├── gz/
│   │   ├── models/
│   │   └── worlds/
│   └── patches/
│
├── px4_ros2_ws/
│
├── r1_results/
│
├── ros2_ws/
│   └── src/
│       └── drone_perception/
│
├── rviz/
├── swarm_sim/
├── vision/
├── worlds/
│
├── create_r1_gazebo.py
├── r1_acceptance_sim.py
├── r1_gazebo_mission.py
├── r1_payload_delivery.py
│
├── .gitignore
└── README.md
```

## Requirement Implementation

### R1 — Cooperative Swarm Search

The project contains grid-based multi-UAV search simulations and Gazebo mission scenarios.

Available evidence:

- `r1_results/r1_metrics.json`
- `r1_results/r1_results.json`
- `r1_results/gazebo_mission_results.json`
- `r1_results/r1_cell_coverage.csv`
- `r1_results/r1_coverage_demo.svg`

The Python grid/kinematic simulation and Gazebo kinematic mission are separate experiments. Their results should not be interpreted as proof of real-world flight performance or complete PX4 SITL validation.

### R2 — Victim Detection and Area Assessment

The perception implementation includes:

- Camera-based person detection.
- YOLO-based detection components.
- LiDAR-based obstacle and environmental assessment.

Example detection evidence:

`r1_results/detection_evidence/uav1_person_detection.jpg`

Formal precision, recall, and real-world detection accuracy benchmarking remain necessary.

### R3 — Ground Control Station and Emergency Supply Delivery

The Ground Control Station includes:

- FastAPI backend.
- React frontend.
- Authentication and operator workflows.
- Commander and administrator functionality.
- Mission monitoring and audit-related API routes.
- Voice-related functionality.

Supply-delivery logic is included in:

`r1_payload_delivery.py`

Complete end-to-end delivery acceptance remains to be demonstrated.

### R4 — Security and Access Control

The backend includes authentication and role-based access control.

Relevant test files:

- `gcs/backend/r4_role_test.py`
- `gcs/backend/r4_security_test.py`
- `gcs/backend/r4_token_test.py`

The backend test suite has previously completed with **29 passing tests**.

### R5 — Multilingual Interface and Accessibility

The frontend includes:

- English
- Telugu
- Hindi

Translation key parity has been checked, with 68 keys per language and no missing keys.

Accessibility-related implementation includes ARIA labels, status announcements, dialog semantics, and keyboard focus styling.

Manual accessibility and translation-quality validation remain necessary.

## Development Environment

The validated development environment includes:

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Sim 8 / Harmonic
- PX4 `v1.18.0-beta1-954-gb12d17f632`

**PX4 source commit:**

`b12d17f63241e7c875a0394e7b52064ca3a34946`

The upstream PX4 source tree is not included in this repository. Project-specific PX4 airframes, Gazebo models, worlds, and patches are maintained in `px4_custom/`.

## Testing and Verification

Previously recorded verification:

| Test | Result |
|---|---|
| Backend pytest suite | 29 passed |
| Frontend production build | Passed |
| Frontend ESLint | Passed |
| Translation key parity | Passed |

These results describe completed checks and do not establish complete system-level acceptance.

## Dependencies and Limitations

- PX4 upstream source must be obtained at the compatible revision listed above.
- The external LiDAR obstacle-detection dependency is documented in `docs/dependencies/object_detection_dependency.md`. Its redistribution license has not been confirmed, so its source is not included.
- Model weights and generated flight logs are excluded from Git.
- A complete one-command installation and launch workflow has not yet been validated.
- Simulation results do not establish field-tested autonomous flight or disaster-response deployment.

Refer to `docs/setup.md` for the available setup reference. Some archived setup documentation describes an earlier autonomous-survey prototype and is not a complete SANCHARANETRA installation guide.

## Project Status

SANCHARANETRA contains implementation, simulation, perception, GCS, and testing artifacts for a cooperative disaster-response UAV system.

Some system-level requirements remain subject to integration testing and acceptance validation.

## Team

**Team 42 — SANCHARANETRA**

**Project:** Swarm Drones for Disaster Management

## License

No repository-wide open-source license has been declared yet. Individual third-party dependencies and assets may have separate licensing requirements.
