"""Trajectory tracking, motion-state transitions, obstacle-triggered stopping."""

from .state_machine import (
    Action, Command, Config, ExecutionFeedback, Observation,
    ParkingStateMachine, PlanResult, State,
)
from .bay_observer import BayObserver, BayUpdate, step_with_map
from .tracker import PathLeg, PurePursuitTracker, TrackerConfig, TrackingCommand
from .lidar_guard import GuardResult, LidarGuard

__all__ = ["Action", "Command", "Config", "ExecutionFeedback", "Observation",
           "ParkingStateMachine", "PlanResult", "State", "BayObserver", "BayUpdate", "step_with_map",
           "PathLeg", "PurePursuitTracker", "TrackerConfig", "TrackingCommand", "GuardResult", "LidarGuard"]
