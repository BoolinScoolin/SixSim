from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd
import yaml


@dataclass
class SimulationOutput:
    directory: Path
    config: dict
    truth: pd.DataFrame


def load_simulation_output(directory: str | Path) -> SimulationOutput:
    """Load the saved scenario and truth data from a SixSim run directory."""
    directory = Path(directory).expanduser().resolve()
    with (directory / "manifest.yaml").open(encoding="utf-8") as stream:
        manifest = yaml.safe_load(stream)

    with (directory / manifest["scenario"]["copied"]).open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    truth = pd.read_csv(directory / manifest["raw"]["truth"], float_precision="round_trip")
    return SimulationOutput(directory=directory, config=config, truth=truth)


# Kinematics

def altitude_m(truth: pd.DataFrame) -> pd.Series:
    """Height above the NED origin, positive upward."""
    return -truth["position_ned_m.z"]


def euler_angles_rad(truth: pd.DataFrame) -> tuple[pd.Series, pd.Series, pd.Series]:
    """Return roll, pitch, and yaw using the body-to-NED ZYX convention."""
    w, x, y, z = (truth[f"q_body2ned.{axis}"] for axis in "wxyz")
    roll = np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    pitch = np.arcsin((2 * (w*y - z*x)).clip(-1, 1))
    yaw = np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return roll, pitch, yaw


def flight_path_angle_rad(truth: pd.DataFrame) -> pd.Series:
    """Ground-relative climb angle above horizontal, undefined at zero speed."""
    north, east, down = (truth[f"position_ned_derivative_mps.{axis}"] for axis in "xyz")
    horizontal = np.hypot(north, east)
    return np.arctan2(-down, horizontal).mask((horizontal == 0) & (down == 0))


# Flight conditions

def aoa_total_rad(truth: pd.DataFrame) -> pd.Series:
    """Angle between body +x and air-relative velocity, zero at rest."""
    u, v, w = (truth[f"air_relative_velocity_body_mps.{axis}"] for axis in "xyz")
    transverse = np.hypot(v, w)
    return np.arctan2(transverse, u).mask((u == 0) & (transverse == 0), 0.0)


def aoa_roll_rad(truth: pd.DataFrame) -> pd.Series:
    """Aerodynamic roll from body +z toward +y, zero for axial flow."""
    v, w = (truth[f"air_relative_velocity_body_mps.{axis}"] for axis in "yz")
    return np.arctan2(v, w).mask((v == 0) & (w == 0), 0.0)


def reynolds_number(truth: pd.DataFrame, reference_length_m: float) -> pd.Series:
    """Reynolds number using the supplied length and Sutherland's law for air."""
    temperature = truth["temperature_k"]
    viscosity = 1.716e-5 * (temperature / 273.15)**1.5 * (273.15 + 110.4) / (temperature + 110.4)
    return truth["density_kg_per_m3"] * truth["airspeed_mps"] * reference_length_m / viscosity


# Aerodynamic forces

def wind_axis_forces_n(truth: pd.DataFrame) -> tuple[pd.Series, pd.Series, pd.Series]:
    """Return lift (-wind z), drag (-wind x), and side force (+wind y) in newtons."""
    fx, fy, fz = (truth[f"aerodynamics.force_body_n.{axis}"] for axis in "xyz")
    alpha = truth["angle_of_attack_rad"]
    beta = truth["sideslip_rad"]

    forward = fx * np.cos(alpha) + fz * np.sin(alpha)
    lift = fx * np.sin(alpha) - fz * np.cos(alpha)
    drag = -forward * np.cos(beta) - fy * np.sin(beta)
    side = -forward * np.sin(beta) + fy * np.cos(beta)
    return lift, drag, side


# Aerodynamic coefficients

def body_axis_coefficients(
    truth: pd.DataFrame, sref_m2: float, lref_m: float, latref_m: float
) -> pd.DataFrame:
    """Body force and moment coefficients. Roll and yaw use the lateral length."""
    q_s = truth["dynamic_pressure_pa"] * sref_m2
    q_s = q_s.where(q_s > 0)
    fx, fy, fz = (truth[f"aerodynamics.force_body_n.{axis}"] for axis in "xyz")
    mx, my, mz = (truth[f"aerodynamics.moment_body_nm.{axis}"] for axis in "xyz")
    return pd.DataFrame({
        "CA": -fx / q_s,
        "CY": fy / q_s,
        "CN": -fz / q_s,
        "Cl": mx / (q_s * latref_m),
        "Cm": my / (q_s * lref_m),
        "Cn": mz / (q_s * latref_m),
    })


def wind_axis_coefficients(truth: pd.DataFrame, sref_m2: float) -> pd.DataFrame:
    """Wind-axis lift, drag, and side force coefficients."""
    q_s = truth["dynamic_pressure_pa"] * sref_m2
    q_s = q_s.where(q_s > 0)
    lift, drag, side = wind_axis_forces_n(truth)
    return pd.DataFrame({"CL": lift / q_s, "CD": drag / q_s, "CY": side / q_s})
