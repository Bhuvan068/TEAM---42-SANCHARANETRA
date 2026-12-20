import os
import httpx
from getpass import getpass

BASE = "http://127.0.0.1:8000"


def check(name, actual, expected):
    passed = actual == expected
    print(
        f"{'PASS' if passed else 'FAIL'}: {name} "
        f"| expected={expected}, actual={actual}"
    )
    return passed


def main():
    passed = 0
    failed = 0

    def test(name, actual, expected):
        nonlocal passed, failed
        if check(name, actual, expected):
            passed += 1
        else:
            failed += 1

    admin_username = input("Admin username: ").strip()
    admin_password = getpass("Admin password: ")

    operator_username = input("Existing operator username: ").strip()
    operator_password = getpass("Operator password: ")

    with httpx.Client(timeout=15) as client:
        print("\n========== AUTHENTICATION ==========")

        response = client.get(f"{BASE}/api/operator/dashboard")
        test("Missing authentication returns 401", response.status_code, 401)

        response = client.post(
            f"{BASE}/api/auth/login",
            json={"username": admin_username, "password": admin_password},
        )
        test("Admin login", response.status_code, 200)

        if response.status_code != 200:
            print("Cannot continue without admin login.")
            return

        admin_token = response.json()["access_token"]
        admin_headers = {"Authorization": f"Bearer {admin_token}"}

        response = client.post(
            f"{BASE}/api/auth/login",
            json={"username": operator_username, "password": operator_password},
        )
        test("Operator login", response.status_code, 200)

        if response.status_code != 200:
            print("Cannot continue operator permission tests.")
            return

        operator_token = response.json()["access_token"]
        operator_headers = {"Authorization": f"Bearer {operator_token}"}

        print("\n========== ROLE AUTHORIZATION ==========")

        response = client.get(
            f"{BASE}/api/admin/users",
            headers=operator_headers,
        )
        test("Operator blocked from admin user list", response.status_code, 403)

        response = client.get(
            f"{BASE}/api/admin/audit",
            headers=operator_headers,
        )
        test("Operator blocked from admin audit", response.status_code, 403)

        print("\n========== ADMIN SELF-PROTECTION ==========")

        response = client.get(
            f"{BASE}/api/auth/me",
            headers=admin_headers,
        )
        test("Admin identity endpoint", response.status_code, 200)

        if response.status_code != 200:
            print("Cannot identify admin account.")
            return

        admin_id = response.json()["id"]

        response = client.patch(
            f"{BASE}/api/admin/users/{admin_id}/role",
            headers=admin_headers,
            json={"role": "operator"},
        )
        test("Admin cannot change own role", response.status_code, 409)

        response = client.patch(
            f"{BASE}/api/admin/users/{admin_id}/status",
            headers=admin_headers,
            json={"active": False},
        )
        test("Admin cannot deactivate own account", response.status_code, 409)

        print("\n========== INPUT VALIDATION ==========")

        response = client.patch(
            f"{BASE}/api/admin/users/999999/role",
            headers=admin_headers,
            json={"role": "operator"},
        )
        test("Nonexistent user returns 404", response.status_code, 404)

        response = client.patch(
            f"{BASE}/api/admin/users/999999/role",
            headers=admin_headers,
            json={"role": "superadmin"},
        )
        test("Invalid role rejected with 422", response.status_code, 422)

        response = client.post(
            f"{BASE}/api/admin/users",
            headers=admin_headers,
            json={
                "username": "x",
                "password": "short",
                "role": "operator",
            },
        )
        test("Invalid user input rejected with 422", response.status_code, 422)

        print("\n========== SENSITIVE DATA EXPOSURE ==========")

        response = client.get(
            f"{BASE}/api/admin/users",
            headers=admin_headers,
        )
        test("Admin user list available", response.status_code, 200)

        if response.status_code == 200:
            users = response.json()
            forbidden_keys = {
                "password",
                "password_hash",
                "token",
                "access_token",
                "jwt_secret",
            }

            leaked = any(
                forbidden_keys.intersection(
                    str(key).lower() for key in item.keys()
                )
                for item in users
            )
            test("User list excludes sensitive fields", leaked, False)

        response = client.get(
            f"{BASE}/api/auth/me",
            headers=admin_headers,
        )

        if response.status_code == 200:
            me = response.json()
            leaked = bool(
                {"password", "password_hash", "jwt_secret", "access_token"}
                .intersection(str(key).lower() for key in me.keys())
            )
            test("Identity endpoint excludes sensitive fields", leaked, False)

        response = client.get(
            f"{BASE}/api/admin/audit",
            headers=admin_headers,
        )
        test("Admin audit endpoint available", response.status_code, 200)

        if response.status_code == 200:
            audit_text = response.text
            leaked = admin_password in audit_text or admin_token in audit_text
            test("Audit response excludes login credentials and token", leaked, False)

    print("\n========== R4 SECURITY TEST SUMMARY ==========")
    print(f"Passed: {passed}")
    print(f"Failed: {failed}")
    print(f"Total:  {passed + failed}")

    if failed:
        print("\nR4 security verification: NOT FULLY PASSED")
    else:
        print("\nAll executed security checks passed.")


if __name__ == "__main__":
    main()
