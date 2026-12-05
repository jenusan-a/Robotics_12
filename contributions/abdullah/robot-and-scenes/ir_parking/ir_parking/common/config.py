"""Load parameter files in which every value carries its unit and the reason it was chosen.

Each parameter in ``ir_parking/config/*.json`` is written as::

    "planning_steering_reserve": {
        "value": 0.10,
        "unit": "fraction",
        "reason": "Why this number was chosen."
    }

Keys starting with ``_`` (for example ``_about``) are comments and are skipped.
``tests/test_config_reasons.py`` fails if any parameter has no reason.
"""

import json
from pathlib import Path

CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"


def config_path(name):
    """Return the path of a config file, from the source tree or the installed share directory."""
    local = CONFIG_DIR / name
    if local.exists():
        return local
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError:
        return local
    return Path(get_package_share_directory("ir_parking")) / "config" / name


def load_parameter_file(path):
    """Return {name: value} from a parameter file, dropping units, reasons and comments."""
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    return {name: entry["value"] for name, entry in raw.items() if not name.startswith("_")}


def load_config(name):
    """Load ``config/<name>.json`` as a plain dictionary of values."""
    return load_parameter_file(config_path(f"{name}.json"))
