import os
import asyncio
import tempfile

# Configure an isolated database before importing the application.
_fd, _db_path = tempfile.mkstemp(prefix="sancharanetra_nfr_", suffix=".db")
os.close(_fd)
os.environ["JWT_SECRET"] = "nfr-test-secret-not-for-production"
os.environ["DATABASE_URL"] = f"sqlite:///{_db_path}"

import bcrypt
import httpx
import pytest
from sqlalchemy import create_engine
from sqlalchemy.orm import sessionmaker
from sqlalchemy.pool import StaticPool

from app import main


TEST_ENGINE = create_engine(
    "sqlite://",
    connect_args={"check_same_thread": False},
    poolclass=StaticPool,
)
TestingSession = sessionmaker(
    bind=TEST_ENGINE,
    autoflush=False,
    autocommit=False,
)

main.Base.metadata.create_all(bind=TEST_ENGINE)


def override_get_db():
    db = TestingSession()
    try:
        yield db
    finally:
        db.close()


main.app.dependency_overrides[main.get_db] = override_get_db


def api_request(method, path, token=None, json=None):
    async def run():
        headers = {}
        if token:
            headers["Authorization"] = f"Bearer {token}"

        transport = httpx.ASGITransport(app=main.app)
        async with httpx.AsyncClient(
            transport=transport,
            base_url="http://test",
        ) as client:
            return await client.request(
                method,
                path,
                headers=headers,
                json=json,
            )

    return asyncio.run(run())


@pytest.fixture(autouse=True)
def clean_database():
    main.Base.metadata.drop_all(bind=TEST_ENGINE)
    main.Base.metadata.create_all(bind=TEST_ENGINE)

    # Reset limiter state so tests do not affect each other's limits.
    main.limiter.reset()

    yield


@pytest.fixture
def accounts():
    db = TestingSession()

    admin = main.User(
        username="testadmin",
        password_hash=bcrypt.hashpw(
            b"AdminPassword123!", bcrypt.gensalt()
        ).decode(),
        role="admin",
        active=1,
    )
    operator = main.User(
        username="testoperator",
        password_hash=bcrypt.hashpw(
            b"OperatorPass123!", bcrypt.gensalt()
        ).decode(),
        role="operator",
        active=1,
    )
    inactive = main.User(
        username="inactiveuser",
        password_hash=bcrypt.hashpw(
            b"InactivePass123!", bcrypt.gensalt()
        ).decode(),
        role="operator",
        active=0,
    )

    db.add_all([admin, operator, inactive])
    db.commit()
    db.refresh(admin)
    db.refresh(operator)
    db.refresh(inactive)

    result = {
        "admin_id": admin.id,
        "operator_id": operator.id,
        "inactive_id": inactive.id,
        "admin_token": main.create_token(admin),
        "operator_token": main.create_token(operator),
    }
    db.close()
    return result


def test_health_endpoint():
    response = api_request("GET", "/api/health")
    assert response.status_code == 200
    assert response.json()["status"] == "ok"


def test_login_success_and_audit(accounts):
    response = api_request(
        "POST",
        "/api/auth/login",
        json={
            "username": "testadmin",
            "password": "AdminPassword123!",
        },
    )
    assert response.status_code == 200
    assert response.json()["token_type"] == "bearer"
    assert response.json()["user"]["role"] == "admin"

    db = TestingSession()
    log = db.query(main.AuditLog).filter_by(
        action="LOGIN_SUCCESS"
    ).first()
    assert log is not None
    assert log.outcome == "SUCCESS"
    db.close()


def test_login_failure_and_audit():
    response = api_request(
        "POST",
        "/api/auth/login",
        json={
            "username": "unknownuser",
            "password": "WrongPassword123!",
        },
    )
    assert response.status_code == 401

    db = TestingSession()
    log = db.query(main.AuditLog).filter_by(
        action="LOGIN_FAILED"
    ).first()
    assert log is not None
    db.close()


def test_login_rejects_inactive_user():
    response = api_request(
        "POST",
        "/api/auth/login",
        json={
            "username": "inactiveuser",
            "password": "InactivePass123!",
        },
    )
    assert response.status_code == 401


def test_login_validation():
    response = api_request(
        "POST",
        "/api/auth/login",
        json={"username": "x", "password": "short"},
    )
    assert response.status_code == 422


def test_missing_authentication():
    response = api_request("GET", "/api/auth/me")
    assert response.status_code == 401


@pytest.mark.parametrize(
    "token",
    [
        "not.a.valid.jwt",
        "random-invalid-token",
        "eyJhbGciOiJIUzI1NiJ9.eyJzdWIiOiIxIn0.invalidsignature",
    ],
)
def test_invalid_tokens(token):
    response = api_request("GET", "/api/auth/me", token=token)
    assert response.status_code == 401


def test_inactive_account_token_rejected(accounts):
    db = TestingSession()
    inactive = db.query(main.User).filter_by(
        username="inactiveuser"
    ).first()
    token = main.create_token(inactive)
    db.close()

    response = api_request("GET", "/api/auth/me", token=token)
    assert response.status_code == 401


def test_identity_endpoint(accounts):
    response = api_request(
        "GET", "/api/auth/me", token=accounts["admin_token"]
    )
    assert response.status_code == 200
    assert response.json()["username"] == "testadmin"
    assert "password_hash" not in response.json()


def test_role_permissions(accounts):
    operator = accounts["operator_token"]

    assert api_request(
        "GET", "/api/operator/dashboard", token=operator
    ).status_code == 200

    assert api_request(
        "GET", "/api/commander/missions", token=operator
    ).status_code == 403

    assert api_request(
        "GET", "/api/admin/users", token=operator
    ).status_code == 403


def test_commander_permissions(accounts):
    db = TestingSession()
    commander = main.User(
        username="testcommander",
        password_hash=bcrypt.hashpw(
            b"CommanderPass123!", bcrypt.gensalt()
        ).decode(),
        role="commander",
        active=1,
    )
    db.add(commander)
    db.commit()
    db.refresh(commander)
    token = main.create_token(commander)
    db.close()

    assert api_request(
        "GET", "/api/operator/dashboard", token=token
    ).status_code == 200

    assert api_request(
        "GET", "/api/commander/missions", token=token
    ).status_code == 200


def test_admin_create_and_duplicate_user(accounts):
    admin_token = accounts["admin_token"]
    payload = {
        "username": "newoperator",
        "password": "NewOperator123!",
        "role": "operator",
    }

    response = api_request(
        "POST", "/api/admin/users", token=admin_token, json=payload
    )
    assert response.status_code == 201
    assert response.json()["username"] == "newoperator"

    duplicate = api_request(
        "POST", "/api/admin/users", token=admin_token, json=payload
    )
    assert duplicate.status_code == 409

    db = TestingSession()
    created = db.query(main.User).filter_by(
        username="newoperator"
    ).first()
    assert created is not None
    assert created.password_hash != payload["password"]
    assert bcrypt.checkpw(
        payload["password"].encode(),
        created.password_hash.encode(),
    )
    db.close()


def test_list_users_excludes_passwords(accounts):
    response = api_request(
        "GET", "/api/admin/users", token=accounts["admin_token"]
    )
    assert response.status_code == 200
    assert len(response.json()) == 3

    for user in response.json():
        assert "password" not in user
        assert "password_hash" not in user


def test_update_user_role(accounts):
    admin_token = accounts["admin_token"]
    operator_id = accounts["operator_id"]

    response = api_request(
        "PATCH",
        f"/api/admin/users/{operator_id}/role",
        token=admin_token,
        json={"role": "commander"},
    )
    assert response.status_code == 200
    assert response.json()["role"] == "commander"

    unchanged = api_request(
        "PATCH",
        f"/api/admin/users/{operator_id}/role",
        token=admin_token,
        json={"role": "commander"},
    )
    assert unchanged.status_code == 200
    assert unchanged.json()["message"] == "Role unchanged"


def test_admin_cannot_change_own_role(accounts):
    response = api_request(
        "PATCH",
        f"/api/admin/users/{accounts['admin_id']}/role",
        token=accounts["admin_token"],
        json={"role": "operator"},
    )
    assert response.status_code == 409


def test_update_user_status(accounts):
    admin_token = accounts["admin_token"]
    operator_id = accounts["operator_id"]

    response = api_request(
        "PATCH",
        f"/api/admin/users/{operator_id}/status",
        token=admin_token,
        json={"active": False},
    )
    assert response.status_code == 200
    assert response.json()["active"] is False

    unchanged = api_request(
        "PATCH",
        f"/api/admin/users/{operator_id}/status",
        token=admin_token,
        json={"active": False},
    )
    assert unchanged.status_code == 200
    assert unchanged.json()["message"] == "Account status unchanged"

    activated = api_request(
        "PATCH",
        f"/api/admin/users/{operator_id}/status",
        token=admin_token,
        json={"active": True},
    )
    assert activated.status_code == 200
    assert activated.json()["active"] is True


def test_admin_cannot_deactivate_self(accounts):
    response = api_request(
        "PATCH",
        f"/api/admin/users/{accounts['admin_id']}/status",
        token=accounts["admin_token"],
        json={"active": False},
    )
    assert response.status_code == 409


def test_missing_user_returns_404(accounts):
    response = api_request(
        "PATCH",
        "/api/admin/users/999999/role",
        token=accounts["admin_token"],
        json={"role": "operator"},
    )
    assert response.status_code == 404


def test_last_admin_protection(accounts):
    response = api_request(
        "PATCH",
        f"/api/admin/users/{accounts['admin_id']}/role",
        token=accounts["admin_token"],
        json={"role": "operator"},
    )
    assert response.status_code == 409

    response = api_request(
        "PATCH",
        f"/api/admin/users/{accounts['admin_id']}/status",
        token=accounts["admin_token"],
        json={"active": False},
    )
    assert response.status_code == 409


def test_admin_audit_endpoint(accounts):
    response = api_request(
        "GET", "/api/admin/audit", token=accounts["admin_token"]
    )
    assert response.status_code == 200
    assert isinstance(response.json(), list)


def test_voice_generation_success(accounts, monkeypatch):
    class FakeTTS:
        def __init__(self, text, lang, timeout):
            self.text = text
            self.lang = lang

        def write_to_fp(self, buffer):
            buffer.write(b"synthetic-audio-data")

    monkeypatch.setattr(main, "gTTS", FakeTTS)

    response = api_request(
        "POST",
        "/api/voice/generate",
        token=accounts["admin_token"],
        json={"language": "en"},
    )
    assert response.status_code == 200
    assert response.headers["content-type"] == "audio/mpeg"
    assert response.content == b"synthetic-audio-data"


def test_voice_generation_failure(accounts, monkeypatch):
    class BrokenTTS:
        def __init__(self, *args, **kwargs):
            raise RuntimeError("simulated TTS failure")

    monkeypatch.setattr(main, "gTTS", BrokenTTS)

    response = api_request(
        "POST",
        "/api/voice/generate",
        token=accounts["admin_token"],
        json={"language": "hi"},
    )
    assert response.status_code == 502


def test_voice_language_validation(accounts):
    response = api_request(
        "POST",
        "/api/voice/generate",
        token=accounts["admin_token"],
        json={"language": "fr"},
    )
    assert response.status_code == 422
