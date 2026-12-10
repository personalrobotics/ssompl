"""OMPL as an ssrobot planner adapter.

``make(package, manipulator)`` is the planner conformance kit's factory: an
``OmplPlanner`` for the package's robot with the default ``OmplOptions``. Build an
``OmplPlanner`` directly to choose other options::

    python -m ssrobot.planner_conformance --adapter ssompl:make \\
        --processor rest_to_rest --out DIR
"""

from __future__ import annotations

from ssrobot import RobotPackage

from ssompl._adapter import PLANNERS, SIMPLIFIERS, OmplOptions, OmplPlanner, OmplValidator

__all__ = ["PLANNERS", "SIMPLIFIERS", "OmplOptions", "OmplPlanner", "OmplValidator", "make"]


def make(package: RobotPackage, manipulator: str) -> OmplPlanner:
    """An ``OmplPlanner`` for ``package``'s robot, with the default options. A
    configuration-space planner needs nothing of the manipulator."""
    return OmplPlanner(package.description)
