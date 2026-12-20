import os
from datetime import datetime, timedelta, timezone
from enum import Enum

import bcrypt
import jwt
from dotenv import load_dotenv
from fastapi import FastAPI, Depends, HTTPException, Request, status
from fastapi.responses import Response
from gtts import gTTS
from io import BytesIO
from fastapi.middleware.cors import CORSMiddleware
from fastapi.security import HTTPBearer, HTTPAuthorizationCredentials
from pydantic import BaseModel, Field
from sqlalchemy import create_engine, Column, Integer, String, DateTime, Text
from sqlalchemy.orm import declarative_base, sessionmaker, Session
from slowapi import Limiter, _rate_limit_exceeded_handler
from slowapi.errors import RateLimitExceeded
from slowapi.util import get_remote_address

load_dotenv()

JWT_SECRET = os.getenv("JWT_SECRET")
if not JWT_SECRET:
    raise RuntimeError("JWT_SECRET is missing from .env")

DATABASE_URL = os.getenv("DATABASE_URL", "sqlite:///./gcs_audit.db")
TOKEN_MINUTES = int(os.getenv("ACCESS_TOKEN_EXPIRE_MINUTES", "30"))

engine = create_engine(
    DATABASE_URL,
    connect_args={"check_same_thread": False} if DATABASE_URL.startswith("sqlite") else {}
)
SessionLocal = sessionmaker(bind=engine, autoflush=False, autocommit=False)
Base = declarative_base()

limiter = Limiter(key_func=get_remote_address)
app = FastAPI(title="SANCHARANETRA GCS API", version="1.0.0")
app.state.limiter = limiter
app.add_exception_handler(RateLimitExceeded, _rate_limit_exceeded_handler)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://127.0.0.1:5173", "http://localhost:5173"],
    allow_credentials=True,
    allow_methods=["GET", "POST", "PATCH", "OPTIONS"],
    allow_headers=["Authorization", "Content-Type"],
)

security = HTTPBearer(auto_error=False)


class Role(str, Enum):
    OPERATOR = "operator"
    COMMANDER = "commander"
    ADMIN = "admin"


class User(Base):
    __tablename__ = "users"

    id = Column(Integer, primary_key=True, index=True)
    username = Column(String(50), unique=True, nullable=False, index=True)
    password_hash = Column(String(255), nullable=False)
    role = Column(String(20), nullable=False)
    active = Column(Integer, default=1, nullable=False)
    created_at = Column(DateTime(timezone=True), default=lambda: datetime.now(timezone.utc))


class AuditLog(Base):
    __tablename__ = "audit_logs"

    id = Column(Integer, primary_key=True, index=True)
    user_id = Column(Integer, nullable=True)
    username = Column(String(50), nullable=False)
    role = Column(String(20), nullable=True)
    action = Column(String(100), nullable=False)
    target = Column(String(100), nullable=True)
    outcome = Column(String(20), nullable=False)
    details = Column(Text, nullable=True)
    timestamp = Column(DateTime(timezone=True), default=lambda: datetime.now(timezone.utc))


Base.metadata.create_all(bind=engine)


class LoginRequest(BaseModel):
    username: str = Field(min_length=3, max_length=50)
    password: str = Field(min_length=8, max_length=128)


class UserCreate(BaseModel):
    username: str = Field(min_length=3, max_length=50, pattern=r"^[a-zA-Z0-9_.-]+$")
    password: str = Field(min_length=12, max_length=128)
    role: Role


class UserRoleUpdate(BaseModel):
    role: Role


class UserStatusUpdate(BaseModel):
    active: bool


def get_db():
    db = SessionLocal()
    try:
        yield db
    finally:
        db.close()


def write_audit(
    db: Session,
    username: str,
    action: str,
    outcome: str,
    user_id=None,
    role=None,
    target=None,
    details=None,
):
    db.add(AuditLog(
        user_id=user_id,
        username=username,
        role=role,
        action=action,
        target=target,
        outcome=outcome,
        details=details,
    ))
    db.commit()


def create_token(user: User):
    now = datetime.now(timezone.utc)
    payload = {
        "sub": str(user.id),
        "username": user.username,
        "role": user.role,
        "iat": now,
        "exp": now + timedelta(minutes=TOKEN_MINUTES),
    }
    return jwt.encode(payload, JWT_SECRET, algorithm="HS256")


def current_user(
    credentials: HTTPAuthorizationCredentials = Depends(security),
    db: Session = Depends(get_db),
):
    if credentials is None:
        raise HTTPException(status_code=401, detail="Authentication required")

    try:
        payload = jwt.decode(
            credentials.credentials,
            JWT_SECRET,
            algorithms=["HS256"],
        )
        user_id = int(payload["sub"])
    except (jwt.InvalidTokenError, ValueError, KeyError):
        raise HTTPException(status_code=401, detail="Invalid or expired token")

    user = db.query(User).filter(User.id == user_id).first()
    if not user or not user.active:
        raise HTTPException(status_code=401, detail="User is inactive or unavailable")

    return user


def require_roles(*allowed_roles):
    def checker(user: User = Depends(current_user)):
        if user.role not in allowed_roles:
            raise HTTPException(
                status_code=status.HTTP_403_FORBIDDEN,
                detail="Insufficient permissions",
            )
        return user
    return checker


@app.get("/api/health")
def health():
    return {"status": "ok", "service": "SANCHARANETRA GCS API"}


@app.post("/api/auth/login")
@limiter.limit("5/minute")
def login(request: Request, data: LoginRequest, db: Session = Depends(get_db)):
    user = db.query(User).filter(User.username == data.username).first()

    valid = (
        user is not None
        and user.active
        and bcrypt.checkpw(data.password.encode(), user.password_hash.encode())
    )

    if not valid:
        write_audit(
            db,
            username=data.username,
            action="LOGIN_FAILED",
            outcome="FAILURE",
            details="Invalid credentials",
        )
        raise HTTPException(status_code=401, detail="Invalid username or password")

    token = create_token(user)

    write_audit(
        db,
        username=user.username,
        user_id=user.id,
        role=user.role,
        action="LOGIN_SUCCESS",
        outcome="SUCCESS",
    )

    return {
        "access_token": token,
        "token_type": "bearer",
        "expires_in": TOKEN_MINUTES * 60,
        "user": {"id": user.id, "username": user.username, "role": user.role},
    }


@app.get("/api/auth/me")
@limiter.limit("30/minute")
def me(request: Request, user: User = Depends(current_user)):
    return {"id": user.id, "username": user.username, "role": user.role}


@app.get("/api/operator/dashboard")
@limiter.limit("30/minute")
def operator_dashboard(
    request: Request,
    user: User = Depends(require_roles(Role.OPERATOR.value, Role.COMMANDER.value)),
):
    return {
        "message": "Operator dashboard access granted",
        "username": user.username,
        "role": user.role,
        "flight_commands_enabled": False,
    }


@app.get("/api/commander/missions")
@limiter.limit("30/minute")
def commander_missions(
    request: Request,
    user: User = Depends(require_roles(Role.COMMANDER.value)),
):
    return {
        "message": "Commander mission access granted",
        "username": user.username,
        "role": user.role,
        "flight_commands_enabled": False,
    }


@app.post("/api/admin/users", status_code=201)
@limiter.limit("10/minute")
def create_user(
    request: Request,
    data: UserCreate,
    admin: User = Depends(require_roles(Role.ADMIN.value)),
    db: Session = Depends(get_db),
):
    if db.query(User).filter(User.username == data.username).first():
        raise HTTPException(status_code=409, detail="Username already exists")

    password_hash = bcrypt.hashpw(
        data.password.encode(),
        bcrypt.gensalt(rounds=12),
    ).decode()

    new_user = User(
        username=data.username,
        password_hash=password_hash,
        role=data.role.value,
    )
    db.add(new_user)
    db.commit()
    db.refresh(new_user)

    write_audit(
        db,
        username=admin.username,
        user_id=admin.id,
        role=admin.role,
        action="CREATE_USER",
        target=new_user.username,
        outcome="SUCCESS",
        details=f"Created account with role {new_user.role}",
    )

    return {
        "id": new_user.id,
        "username": new_user.username,
        "role": new_user.role,
    }



@app.get("/api/admin/users")
@limiter.limit("30/minute")
def list_users(
    request: Request,
    admin: User = Depends(require_roles(Role.ADMIN.value)),
    db: Session = Depends(get_db),
):
    users = db.query(User).order_by(User.id.asc()).all()
    return [
        {
            "id": u.id,
            "username": u.username,
            "role": u.role,
            "active": bool(u.active),
            "created_at": u.created_at.isoformat() if u.created_at else None,
        }
        for u in users
    ]


@app.patch("/api/admin/users/{user_id}/role")
@limiter.limit("10/minute")
def update_user_role(
    user_id: int,
    data: UserRoleUpdate,
    request: Request,
    admin: User = Depends(require_roles(Role.ADMIN.value)),
    db: Session = Depends(get_db),
):
    if user_id == admin.id:
        raise HTTPException(status_code=409, detail="You cannot change your own role")

    target = db.query(User).filter(User.id == user_id).first()
    if target is None:
        raise HTTPException(status_code=404, detail="User not found")

    new_role = data.role.value

    if target.role == Role.ADMIN.value and target.active and new_role != Role.ADMIN.value:
        count = db.query(User).filter(
            User.role == Role.ADMIN.value, User.active == 1
        ).count()
        if count <= 1:
            raise HTTPException(
                status_code=409,
                detail="Cannot remove the last active administrator",
            )

    old_role = target.role
    if old_role == new_role:
        return {"message": "Role unchanged", "id": target.id, "role": target.role}

    target.role = new_role
    db.commit()

    write_audit(
        db,
        username=admin.username,
        user_id=admin.id,
        role=admin.role,
        action="UPDATE_USER_ROLE",
        target=target.username,
        outcome="SUCCESS",
        details=f"Changed role from {old_role} to {new_role}",
    )

    return {
        "message": "User role updated",
        "id": target.id,
        "username": target.username,
        "role": target.role,
    }


@app.patch("/api/admin/users/{user_id}/status")
@limiter.limit("10/minute")
def update_user_status(
    user_id: int,
    data: UserStatusUpdate,
    request: Request,
    admin: User = Depends(require_roles(Role.ADMIN.value)),
    db: Session = Depends(get_db),
):
    if user_id == admin.id and not data.active:
        raise HTTPException(
            status_code=409,
            detail="You cannot deactivate your own account",
        )

    target = db.query(User).filter(User.id == user_id).first()
    if target is None:
        raise HTTPException(status_code=404, detail="User not found")

    new_active = 1 if data.active else 0

    if target.role == Role.ADMIN.value and target.active and new_active == 0:
        count = db.query(User).filter(
            User.role == Role.ADMIN.value, User.active == 1
        ).count()
        if count <= 1:
            raise HTTPException(
                status_code=409,
                detail="Cannot deactivate the last active administrator",
            )

    if target.active == new_active:
        return {
            "message": "Account status unchanged",
            "id": target.id,
            "active": bool(target.active),
        }

    target.active = new_active
    db.commit()

    write_audit(
        db,
        username=admin.username,
        user_id=admin.id,
        role=admin.role,
        action="ACTIVATE_USER" if data.active else "DEACTIVATE_USER",
        target=target.username,
        outcome="SUCCESS",
        details="Account activated" if data.active else "Account deactivated",
    )

    return {
        "message": "User status updated",
        "id": target.id,
        "username": target.username,
        "active": bool(target.active),
    }


@app.get("/api/admin/audit")
@limiter.limit("30/minute")
def get_audit_logs(
    request: Request,
    admin: User = Depends(require_roles(Role.ADMIN.value)),
    db: Session = Depends(get_db),
):
    logs = (
        db.query(AuditLog)
        .order_by(AuditLog.id.desc())
        .limit(200)
        .all()
    )

    return [
        {
            "id": item.id,
            "user_id": item.user_id,
            "username": item.username,
            "role": item.role,
            "action": item.action,
            "target": item.target,
            "outcome": item.outcome,
            "details": item.details,
            "timestamp": item.timestamp.isoformat() if item.timestamp else None,
        }
        for item in logs
    ]


class VoiceRequest(BaseModel):
    language: str = Field(pattern="^(en|te|hi)$")


@app.post("/api/voice/generate")
@limiter.limit("10/minute")
def generate_voice(
    data: VoiceRequest,
    request: Request,
    user: User = Depends(current_user),
):
    messages = {
        "en": "This is a demonstration alert. No real drone command was sent.",
        "te": "ఇది డెమో హెచ్చరిక మాత్రమే. నిజమైన డ్రోన్ కమాండ్ పంపబడలేదు.",
        "hi": "यह एक डेमो अलर्ट है। कोई वास्तविक ड्रోన్ कमांड नहीं भेजा गया।",
    }

    try:
        buffer = BytesIO()
        gTTS(text=messages[data.language], lang=data.language,
             timeout=(5, 15)).write_to_fp(buffer)
        return Response(
            content=buffer.getvalue(),
            media_type="audio/mpeg",
            headers={"Cache-Control": "no-store"},
        )
    except Exception:
        raise HTTPException(status_code=502, detail="Voice generation unavailable")
