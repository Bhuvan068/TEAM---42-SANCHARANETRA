import httpx
from getpass import getpass

BASE = "http://127.0.0.1:8000"

username = input("Admin username: ").strip()
password = getpass("Admin password: ")

with httpx.Client(timeout=15) as client:

    login = client.post(
        f"{BASE}/api/auth/login",
        json={"username": username, "password": password}
    )

    print("\n========== ADMIN LOGIN ==========")
    print("HTTP:", login.status_code)

    if login.status_code != 200:
        print("FAIL: Could not authenticate as admin")
        raise SystemExit(1)

    token = login.json().get("access_token")

    response = client.get(
        f"{BASE}/api/admin/audit",
        headers={"Authorization": f"Bearer {token}"}
    )

    print("\n========== AUDIT COVERAGE ==========")
    print("HTTP:", response.status_code)

    if response.status_code != 200:
        print("FAIL: Could not retrieve audit records")
        raise SystemExit(1)

    data = response.json()
    records = data if isinstance(data, list) else data.get("items", [])

    actions = sorted({
        str(record.get("action", "UNKNOWN"))
        for record in records
    })

    print("Records returned:", len(records))
    print("\nRecorded action types:")

    for action in actions:
        print("-", action)

    expected = [
        "LOGIN_SUCCESS",
        "LOGIN_FAILED",
        "CREATE_USER",
        "UPDATE_USER_ROLE",
        "ACTIVATE_USER",
        "DEACTIVATE_USER",
    ]

    print("\n========== EXPECTED ACTION CHECK ==========")

    for action in expected:
        print(
            f"{'PASS' if action in actions else 'NOT FOUND'}: {action}"
        )

    print("\n========== FLIGHT ACTION COVERAGE ==========")

    flight_actions = [
        "MISSION_START",
        "MISSION_STOP",
        "ARM",
        "TAKEOFF",
        "LAND",
        "ROUTE_CHANGE",
        "PAYLOAD_RELEASE",
        "IMAGE_EXPORT",
        "IMAGE_ACCESS",
    ]

    for action in flight_actions:
        print(
            f"{'FOUND' if action in actions else 'NOT IMPLEMENTED/NOT RECORDED'}: {action}"
        )
