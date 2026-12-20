import httpx

BASE = "http://127.0.0.1:8000"
URL = f"{BASE}/api/auth/me"

tests = [
    ("Malformed JWT", "not.a.valid.jwt"),
    ("Invalid JWT signature", "eyJhbGciOiJIUzI1NiJ9.eyJzdWIiOiIxIn0.invalidsignature"),
    ("Random bearer token", "random-invalid-token"),
]

passed = 0
failed = 0

with httpx.Client(timeout=15) as client:
    for name, token in tests:
        response = client.get(
            URL,
            headers={"Authorization": f"Bearer {token}"}
        )

        success = response.status_code == 401

        print(
            f"{'PASS' if success else 'FAIL'}: {name} "
            f"| expected=401 actual={response.status_code}"
        )

        passed += success
        failed += not success

print("\n========== TOKEN TEST SUMMARY ==========")
print(f"Passed: {passed}")
print(f"Failed: {failed}")
print(f"Total:  {passed + failed}")

if failed:
    raise SystemExit(1)
