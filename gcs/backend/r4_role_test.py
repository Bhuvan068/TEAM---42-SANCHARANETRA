import httpx
from getpass import getpass

BASE = "http://127.0.0.1:8000"

def login(client, username, password):
    r = client.post(
        f"{BASE}/api/auth/login",
        json={"username": username, "password": password}
    )
    if r.status_code != 200:
        raise RuntimeError(f"Login failed: HTTP {r.status_code} {r.text}")
    return r.json()["access_token"]

def create_user(client, token, username, password, role):
    r = client.post(
        f"{BASE}/api/admin/users",
        headers={"Authorization": f"Bearer {token}"},
        json={"username": username, "password": password, "role": role}
    )
    print(f"Create {role}: HTTP {r.status_code}")
    if r.status_code not in (200, 201):
        raise RuntimeError(r.text)

def main():
    with httpx.Client(timeout=10) as client:
        print("\n========== ADMIN LOGIN ==========")
        admin_username = input("Admin username: ").strip()
        admin_password = getpass("Admin password: ")
        admin_token = login(client, admin_username, admin_password)
        print("Admin login: PASS")

        print("\n========== CREATE TEST USERS ==========")
        operator_username = input("Operator username: ").strip()
        operator_password = getpass("Operator password (12+ chars): ")

        commander_username = input("Commander username: ").strip()
        commander_password = getpass("Commander password (12+ chars): ")

        create_user(client, admin_token, operator_username,
                    operator_password, "operator")
        create_user(client, admin_token, commander_username,
                    commander_password, "commander")

        print("\n========== ROLE PERMISSION TESTS ==========")
        operator_token = login(client, operator_username, operator_password)
        commander_token = login(client, commander_username, commander_password)

        tests = [
            ("Unauthenticated operator endpoint",
             "/api/operator/dashboard", None, 401),
            ("Operator dashboard",
             "/api/operator/dashboard", operator_token, 200),
            ("Operator blocked from commander endpoint",
             "/api/commander/missions", operator_token, 403),
            ("Commander operator endpoint",
             "/api/operator/dashboard", commander_token, 200),
            ("Commander missions endpoint",
             "/api/commander/missions", commander_token, 200),
            ("Admin audit endpoint",
             "/api/admin/audit", admin_token, 200),
        ]

        failed = 0
        for name, path, token, expected in tests:
            headers = {"Authorization": f"Bearer {token}"} if token else {}
            response = client.get(f"{BASE}{path}", headers=headers)
            passed = response.status_code == expected
            print(
                f"{'PASS' if passed else 'FAIL'}: {name} "
                f"| expected={expected}, actual={response.status_code}"
            )
            if not passed:
                failed += 1
                print("Response:", response.text[:500])

        print("\n========== SUMMARY ==========")
        print(f"Passed: {len(tests) - failed}/{len(tests)}")
        print(f"Failed: {failed}/{len(tests)}")

if __name__ == "__main__":
    main()
