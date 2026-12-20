import getpass
import os

import bcrypt
from dotenv import load_dotenv
from sqlalchemy import create_engine
from sqlalchemy.orm import sessionmaker

from app.main import User

load_dotenv()

database_url = os.getenv("DATABASE_URL", "sqlite:///./gcs_audit.db")
engine = create_engine(
    database_url,
    connect_args={"check_same_thread": False} if database_url.startswith("sqlite") else {},
)
Session = sessionmaker(bind=engine)

username = input("Admin username: ").strip()
password = getpass.getpass("Admin password (minimum 12 characters): ")

if len(username) < 3 or len(username) > 50:
    raise SystemExit("Username must be 3–50 characters.")
if len(password) < 12 or len(password) > 128:
    raise SystemExit("Password must be 12–128 characters.")

db = Session()
try:
    if db.query(User).filter(User.username == username).first():
        raise SystemExit("Username already exists.")

    hashed = bcrypt.hashpw(password.encode(), bcrypt.gensalt(rounds=12)).decode()
    db.add(User(username=username, password_hash=hashed, role="admin"))
    db.commit()
    print("Admin account created.")
finally:
    db.close()
