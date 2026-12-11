"""Database persistence supporting Neon PostgreSQL (DATABASE_URL) with SQLite fallback."""

import os
from datetime import datetime, timezone
from dotenv import load_dotenv
from sqlalchemy import Boolean, Column, DateTime, Float, Integer, String, create_engine
from sqlalchemy.orm import declarative_base, sessionmaker

load_dotenv()

DATABASE_URL = os.getenv("DATABASE_URL", "sqlite:///./uav_missions.db")

connect_args = {"check_same_thread": False} if DATABASE_URL.startswith("sqlite") else {}
engine = create_engine(DATABASE_URL, connect_args=connect_args, pool_pre_ping=True)
SessionLocal = sessionmaker(autocommit=False, autoflush=False, bind=engine)
Base = declarative_base()


class TrialRecord(Base):
    __tablename__ = "trial_records"

    id = Column(Integer, primary_key=True, index=True)
    trial_id = Column(String, unique=True, index=True, nullable=False)
    scenario_id = Column(String, index=True, nullable=False)
    fault_duration_s = Column(Float, nullable=False, default=0.0)
    transition_latency_ms = Column(Float, nullable=False, default=0.0)
    min_clearance_m = Column(Float, nullable=True)
    rtl_or_hold_correct = Column(Boolean, nullable=False, default=True)
    false_positive_avoid = Column(Boolean, nullable=False, default=False)
    final_mode = Column(String, nullable=False, default="LAND")
    created_at = Column(DateTime, default=lambda: datetime.now(timezone.utc))


class AuditLog(Base):
    """Tamper-evident, hash-chained Black-Box Flight Data Recorder (FDR) entry."""

    __tablename__ = "audit_logs"

    id = Column(Integer, primary_key=True, index=True)
    trial_id = Column(String, index=True, nullable=False)
    step = Column(Integer, nullable=False)
    mode = Column(String, nullable=False)
    payload_json = Column(String, nullable=False)
    prev_hash = Column(String, nullable=False)
    entry_hash = Column(String, nullable=False)
    created_at = Column(DateTime, default=lambda: datetime.now(timezone.utc))


def init_db() -> None:
    Base.metadata.create_all(bind=engine)
