"""The values of config/vehicle.toml, typed. A key that is missing or not known is an error."""
import tomllib
from dataclasses import dataclass
from pathlib import Path

import numpy as np

DEFAULT = Path(__file__).resolve().parents[2] / "config" / "vehicle.toml"

# field of Params -> (table, key, shape)
_KEYS = {
    "gravity": (None, "gravity", ()),
    "load_mass": ("load", "mass", ()),
    "load_inertia": ("load", "inertia", (3,)),
    "load_hooks": ("load", "hooks", (4, 3)),
    "uav_mass": ("uav", "mass", ()),
    "uav_inertia": ("uav", "inertia", (3,)),
    "uav_hook": ("uav", "hook", (3,)),
    "cable_length": ("cable", "length", ()),
    "cable_stiffness": ("cable", "stiffness", ()),
    "cable_damping": ("cable", "damping", ()),
    "arm": ("rotors", "arm", ()),
    "rotor_max": ("rotors", "thrust_max", ()),
    "yaw_ratio": ("rotors", "yaw_ratio", ()),
    "rotor_speed_max": ("rotors", "speed_max", ()),
    "rotor_lag": ("rotors", "lag", ()),
    "air_density": ("air", "density", ()),
    "load_area": ("air", "load_area", ()),
    "uav_area": ("air", "uav_area", ()),
    "thrust_min": ("limits", "thrust_min", ()),
    "thrust_max": ("limits", "thrust_max", ()),
    "tension_min_plan": ("limits", "tension_min_plan", ()),
    "tension_min_mpc": ("limits", "tension_min_mpc", ()),
    "clearance_deg": ("limits", "clearance_deg", ()),
    "tilt_max_deg": ("limits", "tilt_max_deg", ()),
    "load_clearance_deg": ("limits", "load_clearance_deg", ()),
    "separation_min": ("limits", "separation_min", ()),
}


@dataclass(frozen=True)
class Params:
    gravity: float
    load_mass: float
    load_inertia: np.ndarray
    load_hooks: np.ndarray
    uav_mass: float
    uav_inertia: np.ndarray
    uav_hook: np.ndarray
    cable_length: float
    cable_stiffness: float
    cable_damping: float
    arm: float
    rotor_max: float
    yaw_ratio: float
    rotor_speed_max: float
    rotor_lag: float
    air_density: float
    load_area: float
    uav_area: float
    thrust_min: float
    thrust_max: float
    tension_min_plan: float
    tension_min_mpc: float
    clearance_deg: float
    tilt_max_deg: float
    load_clearance_deg: float
    separation_min: float


def load_params(path: Path = DEFAULT) -> Params:
    with open(path, "rb") as file:
        flat = {}
        for key, value in tomllib.load(file).items():
            if isinstance(value, dict):
                if key == "sensors":  # the tools have no use for them
                    continue
                flat.update({f"{key}.{name}": inner for name, inner in value.items()})
            else:
                flat[key] = value
    names = {field: key if table is None else f"{table}.{key}" for field, (table, key, _) in _KEYS.items()}
    unknown = sorted(flat.keys() - set(names.values()))
    missing = sorted(set(names.values()) - flat.keys())
    if unknown or missing:
        raise ValueError(f"{path}: unknown keys {unknown}, missing keys {missing}")
    flat["load.hooks"] = [hook["at"] for hook in flat["load.hooks"]]
    values = {}
    for field, (_, _, shape) in _KEYS.items():
        value = np.asarray(flat[names[field]], dtype=float)
        if value.shape != shape:
            raise ValueError(f"{path}: {names[field]} has the shape {value.shape}, not {shape}")
        values[field] = value if shape else float(value)
    return Params(**values)
