"""Compatibility shim for the shared bounded line planner."""

from linkerbot_arm.arm.common._linear_trajectory import (
    LinearPlanningError,
    plan_bounded_linear,
)

__all__ = ["LinearPlanningError", "plan_bounded_linear"]
