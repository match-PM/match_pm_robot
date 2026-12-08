"""Minimal calibration frame dictionary (CF_*.json) for a new tool tip or jaw."""

from __future__ import annotations

import json


def _frame(name: str, constraints: dict | None = None) -> dict:
    return {
        "name": name,
        "parent_frame": "PM_Robot_Tool_TCP",
        "transformation": {
            "translation": {"X": 0.0, "Y": 0.0, "Z": 0.0},
            "rotation": {"X": 0.0, "Y": 0.0, "Z": 0.0, "W": 1.0},
        },
        "constraints": constraints or {},
    }


def minimal_calibration_frames(component_name: str) -> str:
    """Same structure as CF_Sensing_Jaw.json: a vision frame and the TCP calibration frames."""
    doc = {
        "document_units": "mm",
        "unique_identifier": f"CAL_{component_name}_",
        "frames": [
            _frame("Vision_Frame"),
            _frame("CALIBRATION_PM_Robot_Tool_TCP", {
                "centroid": {
                    "refFrameNames": ["Vision_Frame"],
                    "dim": "xyz",
                    "offsetValues": [0.0, 0.0, 0.0],
                }
            }),
            _frame("CALIBRATION_PM_Robot_Tool_TCP_initial"),
        ],
    }
    return json.dumps(doc, indent=2) + "\n"
