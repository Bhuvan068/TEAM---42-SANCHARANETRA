# TEAM---42-SANCHARANETRA
Swarm Drones for Disaster Management
# SANCHARANETRA — Swarm Drones for Disaster Management

**Project Code:** HWA26-G5WB  
**Team:** 42  
**Hall:** 2.1

## Overview
https://drive.google.com/drive/folders/1zzib8Rw3fSNvD_iSfPSJW4cf54vPa1mj?usp=sharing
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
<img width="2000" height="1125" alt="image" src="https://github.com/user-attachments/assets/b93f8f57-0606-41da-8c76-076fd095f97b" />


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
<img width="1919" height="1143" alt="image" src="https://github.com/user-attachments/assets/fc814ae5-aad1-4c57-97eb-92685a47a3d8" />

Figure 1. SANCHARANETRA multi-UAV simulation environment in Gazebo.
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
<img width="1535" height="912" alt="Screenshot 2026-10-29 202535" src="https://github.com/user-attachments/assets/6f018bce-c64f-4c2f-b1ad-6d7639415e57" />
<img width="1535" height="912" alt="Screenshot 2026-10-29 210633" src="https://github.com/user-attachments/assets/eb352c62-c310-4888-9123-a33902179bed" />
<img width="1535" height="907" alt="Screenshot 2026-11-19 155000" src="https://github.com/user-attachments/assets/138e44a1-e44b-4379-b61e-09215c537641" />

Available evidence:

- `r1_results/r1_metrics.json`
- `r1_results/r1_results.json`
- `r1_results/gazebo_mission_results.json`
- `r1_results/r1_cell_coverage.csv`
- `r1_results/r1_coverage_demo.svg`
Figure 3. Grid-based search-area coverage visualization.
<img width="1286" height="1059" alt="image" src="https://github.com/user-attachments/assets/bc0a16ba-88bf-406a-886c-b8cdcfff8833" />
<img width="1127" height="654" alt="image" src="https://github.com/user-attachments/assets/f797762a-cf6b-40be-9dff-d5f767101d2e" />
<img width="1600" height="729" alt="WhatsApp Image 2026-12-20 at 1 12 34 PM (2)" src="https://github.com/user-attachments/assets/a9f50a22-496b-4cba-8e2d-514f1c7007b2" />
<img width="1324" height="896" alt="WhatsApp Image 2026-12-20 at 1 12 34 PM (3)" src="https://github.com/user-attachments/assets/49efee0f-b46d-4d03-bf89-7059ed31dec3" />
<img width="1600" height="496" alt="WhatsApp Image 2026-12-20 at 1 12 36 PM (2)" src="https://github.com/user-attachments/assets/6e7f7537-aa14-4722-8531-e1d80fa3fc31" />


The Python grid/kinematic simulation and Gazebo kinematic mission are separate experiments. Their results should not be interpreted as proof of real-world flight performance or complete PX4 SITL validation.

### R2 — Victim Detection and Area Assessment

The perception implementation includes:

- Camera-based person detection.
- YOLO-based detection components.
- LiDAR-based obstacle and environmental assessment.

Example detection evidence:
<img width="935" height="1026" alt="image" src="https://github.com/user-attachments/assets/9e3c575f-87e5-469d-83a3-6f85ec483c02" />
<img width="1919" height="475" alt="image" src="https://github.com/user-attachments/assets/a32bfce7-2ccf-4cad-b3b7-c7ffd72d0b31" />
<img width="767" height="568" alt="image" src="https://github.com/user-attachments/assets/a931e078-e82d-45fa-80ed-55b5804cd7be" />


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
<img width="1770" height="981" alt="image" src="https://github.com/user-attachments/assets/9eccc1cd-809b-4a95-96c1-dd8cc1969603" />

<img width="799" height="850" alt="image" src="https://github.com/user-attachments/assets/7f9a0206-880c-4c83-9990-3abad4e408b4" />
Complete end-to-end delivery acceptance remains to be demonstrated.

### R4 — Security and Access Control

The backend includes authentication and role-based access control.

Relevant test files:

- `gcs/backend/r4_role_test.py`
- `gcs/backend/r4_security_test.py`
- `gcs/backend/r4_token_test.py`
<img width="1917" height="1139" alt="image" src="https://github.com/user-attachments/assets/46b3f892-6fb3-40f5-9539-03e3168b121a" />
<img width="1911" height="1086" alt="image" src="https://github.com/user-attachments/assets/a84db0fc-eec6-43fd-ae82-9c0f7be5c90c" />


The backend test suite has previously completed with **29 passing tests**.

### R5 — Multilingual Interface and Accessibility

The frontend includes:

- English
- Telugu
  <img width="1919" height="997" alt="image" src="https://github.com/user-attachments/assets/ace66090-55d7-4676-b512-c41ad42ffba8" />
- Hindi <img width="1919" height="1012" alt="image" src="https://github.com/user-attachments/assets/281d8f48-655d-4be7-a6a5-7e74ace2ead5" />

<img width="1600" height="656" alt="WhatsApp Image 2026-12-20 at 1 12 36 PM (3)" src="https://github.com/user-attachments/assets/f5e9f7da-cb83-4607-b191-44b8115db3cd" />
<img width="1324" height="896" alt="WhatsApp Image 2026-12-20 at 1 12 34 PM" src="https://github.com/user-attachments/assets/30ed82a8-a98b-46d7-894c-80466e1d6961" />
<img width="1600" height="669" alt="WhatsApp Image 2026-12-20 at 1 12 34 PM (1)" src="https://github.com/user-attachments/assets/5c1c1189-12d6-4bd6-ba19-5d2cbbededcb" />
<img width="1600" height="904" alt="WhatsApp Image 2026-12-20 at 1 12 36 PM" src="https://github.com/user-attachments/assets/43e9f129-61ab-48bc-bd8c-e3bbd0d53ab1" />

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
