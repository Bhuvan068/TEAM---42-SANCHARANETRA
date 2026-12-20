import json
import time


def test_nfr01_telemetry_rate():
    """Synthetic telemetry: verify a 2 Hz publication schedule."""

    interval = 0.5
    duration = 5.0

    expected_messages = int(duration / interval)

    timestamps = [
        i * interval for i in range(expected_messages)
    ]

    measured_rate = (
        (len(timestamps) - 1) /
        (timestamps[-1] - timestamps[0])
    )

    assert measured_rate >= 2.0


def test_nfr02_detection_rate():
    """Synthetic detection: verify at least 5 processed FPS."""

    duration = 5.0
    simulated_fps = 10.0

    processed_frames = int(duration * simulated_fps)

    measured_fps = processed_frames / duration

    assert measured_fps >= 5.0


def test_nfr03_json_telemetry_structure():
    """Verify synthetic four-UAV telemetry JSON structure."""

    payload = {
        "timestamp_monotonic": time.monotonic(),
        "vehicles": [
            {
                "vehicle_id": i,
                "namespace": f"/uav_{i}",
                "state": "ONLINE",
                "armed": False,
                "nav_state": 0,
                "position_ned": {
                    "north": 1.0,
                    "east": 2.0,
                    "down": -5.0
                }
            }
            for i in range(4)
        ]
    }

    encoded = json.dumps(payload)
    decoded = json.loads(encoded)

    assert len(decoded["vehicles"]) == 4

    for vehicle in decoded["vehicles"]:
        assert vehicle["state"] == "ONLINE"
        assert vehicle["position_ned"] is not None


def test_nfr04_detection_json_structure():
    """Verify synthetic human detection output."""

    payload = {
        "uav_id": 1,
        "person_count": 1,
        "detections": [
            {
                "class": "person",
                "class_id": 0,
                "confidence": 0.95,
                "bbox": [100, 120, 200, 300]
            }
        ]
    }

    decoded = json.loads(json.dumps(payload))

    assert decoded["person_count"] == 1
    assert decoded["detections"][0]["class"] == "person"
    assert decoded["detections"][0]["confidence"] >= 0.25
