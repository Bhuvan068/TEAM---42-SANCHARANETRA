# SANCHARANETRA — Project Evidence

This document identifies the available implementation and simulation evidence
for the SANCHARANETRA cooperative swarm drone project.

## 1. Swarm Search and Coverage

| Evidence | Repository path |
|---|---|
| Gazebo mission results | `r1_results/gazebo_mission_results.json` |
| Coverage metrics | `r1_results/r1_metrics.json` |
| Search results | `r1_results/r1_results.json` |
| Cell coverage data | `r1_results/r1_cell_coverage.csv` |
| Coverage visualization | `r1_results/r1_coverage_demo.svg` |
| Swarm simulation | `swarm_sim/r1_swarm_sim.py` |

## 2. Human Detection

| Evidence | Repository path |
|---|---|
| Person detection image | `r1_results/detection_evidence/uav1_person_detection.jpg` |
| YOLO detector implementation | `ros2_ws/src/drone_perception/drone_perception/yolo_person_detector.py` |
| Detection ROS 2 node | `ros2_ws/src/drone_perception/drone_perception/person_detector_node.py` |
| Camera node | `ros2_ws/src/drone_perception/drone_perception/camera_node.py` |

The detection image is an example of simulation-based detection evidence.
It should not be interpreted as a real-world detection benchmark.

## 3. LiDAR and Obstacle Assessment

| Evidence | Repository path |
|---|---|
| LiDAR processing node | `ros2_ws/src/drone_perception/drone_perception/lidar_node.py` |
| Scan processor | `ros2_ws/src/drone_perception/drone_perception/scan_processor_node.py` |
| Swarm LiDAR assessment | `ros2_ws/src/drone_perception/drone_perception/swarm_lidar_assessment_node.py` |
| LiDAR RViz configuration | `rviz/uav1_lidar_view.rviz` |
| LiDAR Gazebo model | `px4_custom/gz/models/lidar_3d_v1/` |

The implementation includes LiDAR point-cloud processing and obstacle
assessment. These artifacts alone do not establish a fully validated
SLAM system.

## 4. Payload Delivery

| Evidence | Repository path |
|---|---|
| Payload delivery workflow | `r1_payload_delivery.py` |
| Delivery pre-integration audit | `r1_results/delivery_preintegration_audit.txt` |

The workflow and audit are implementation evidence. They do not, by
themselves, establish successful end-to-end physical payload delivery.

## 5. Ground Control Station and Security

| Evidence | Repository path |
|---|---|
| Backend application | `gcs/backend/app/main.py` |
| Role tests | `gcs/backend/r4_role_test.py` |
| Security tests | `gcs/backend/r4_security_test.py` |
| Token tests | `gcs/backend/r4_token_test.py` |
| Audit coverage | `gcs/backend/r4_audit_coverage.py` |
| Backend NFR tests | `gcs/backend/tests/nfr/` |
| Frontend application | `gcs/frontend/src/` |

Test source files are included in the repository. Test results should be
reported only when the corresponding test execution has been performed.

## 6. Screenshots and Visual Material

Additional project screenshots and visual evidence are stored in:

`assets/IMAGES/`

These files document project visuals and simulation/GCS views. Refer to
the individual images for the specific scenario shown.

## 7. Validation Scope and Limitations

- The repository contains simulation, implementation, and test artifacts.
- Simulation evidence must not be represented as real-world flight validation.
- Human detection examples must not be represented as measured accuracy
  or precision/recall benchmarks unless those metrics have been evaluated.
- LiDAR obstacle assessment must not be represented as complete SLAM
  validation without localization and mapping evaluation.
- Payload workflow code must not be represented as confirmed end-to-end
  delivery acceptance without corresponding test evidence.
- Full real-world multi-UAV deployment and flight validation are not
  claimed by this evidence document.

## 8. Reproducibility

Refer to `docs/setup.md` for environment and setup instructions.
Refer to the project README for architecture, components, and execution
information.
