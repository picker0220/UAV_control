#!/usr/bin/env python3
from enum import Enum, auto
from dataclasses import dataclass, field
from typing import List


class FlightState(Enum):
    DISARMED = auto()
    ARMED = auto()
    TAKEOFF = auto()
    HOVER = auto()
    MISSION = auto()
    RETURN_HOME = auto()
    LANDING = auto()
    EMERGENCY = auto()
    FAULT = auto()


class ControlSource(Enum):
    RC = auto()
    GCS = auto()
    AUTO = auto()
    SAFETY = auto()


class HealthStatus(Enum):
    OK = auto()
    WARNING = auto()
    ERROR = auto()
    CRITICAL = auto()
    UNKNOWN = auto()


@dataclass
class SensorData:
    timestamp: float
    imu_ok: bool = False
    imu_stable: bool = True
    lidar_ok: bool = False
    lidar_range: float = 0.0
    camera_ok: bool = False
    gimbal_angle: tuple = (0.0, 0.0, 0.0)
    rgb_depth_ok: bool = False
    gps_ok: bool = False
    gps_satellites: int = 0
    battery_level: float = 100.0
    battery_voltage: float = 0.0


@dataclass
class FlightMission:
    waypoints: List[tuple] = field(default_factory=list)
    inspection_points: List[tuple] = field(default_factory=list)
    return_home_altitude: float = 20.0
    max_flight_time: float = 1800.0
    low_battery_threshold: float = 20.0
    lost_signal_timeout: float = 5.0


@dataclass
class HealthReport:
    status: HealthStatus = HealthStatus.UNKNOWN
    motor_ok: bool = False
    esc_ok: bool = False
    imu_ok: bool = False
    communication_ok: bool = False
    storage_ok: bool = False
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    timestamp: float = 0.0


@dataclass
class DegradationStrategy:
    level: int = 0
    reason: str = ""
    max_speed: float = 5.0
    max_altitude: float = 30.0
    position_hold_only: bool = False
    safety_landing_required: bool = False
