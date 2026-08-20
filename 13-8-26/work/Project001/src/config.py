"""
Configuration Manager — Loads and saves settings.json and position_calibration.json
"""

import json
import os
import datetime

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

SETTINGS_PATH = os.path.join(BASE_DIR, "settings.json")
CALIBRATION_PATH = os.path.join(BASE_DIR, "position_calibration.json")


def load_settings():
    """Load settings.json and return as nested dict."""
    try:
        with open(SETTINGS_PATH, "r") as f:
            return json.load(f)
    except Exception as e:
        print(f"  ⚠️ Failed to load settings.json: {e}")
        return {}


def save_settings(data):
    """Save settings dict to settings.json."""
    try:
        with open(SETTINGS_PATH, "w") as f:
            json.dump(data, f, indent=4)
        return True
    except Exception as e:
        print(f"  ⚠️ Failed to save settings.json: {e}")
        return False


def load_calibration():
    """Load calibration from the 'calibration' section of settings.json."""
    settings = load_settings()
    cal = settings.get("calibration", {})
    if not cal:
        return {
            "calibrated": False,
            "limit_right": 0,
            "limit_left": 0,
            "center": 0,
            "travel_range": 0,
            "timestamp": "",
            "calibration_params": {}
        }
    return cal


def save_calibration(data):
    """Save calibration data into the 'calibration' section of settings.json."""
    data["timestamp"] = datetime.datetime.now().isoformat()
    try:
        settings = load_settings()
        settings["calibration"] = data
        save_settings(settings)
        print(f"  ✅ Calibration saved to settings.json: L={data['limit_left']} R={data['limit_right']} C={data['center']}")
        return True
    except Exception as e:
        print(f"  ⚠️ Failed to save calibration to settings.json: {e}")
        return False
