#!/usr/bin/env python3

from pathlib import Path
import argparse
import math
import sys

from fcu_profile import (
    parse_typed_value,
    render_scenario_fcu_config_assignments,
    require_cpp_identifier,
    resolve_fcu_profile,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOLS_PYTHON_DIR = REPO_ROOT / "tools" / "python"
sys.path.insert(0, str(TOOLS_PYTHON_DIR))

try:
    import yaml
except ModuleNotFoundError:
    print(
        "Missing dependency: PyYAML. Install with "
        "`python3 -m pip install -r tools/codegen/requirements.txt`.",
        file=sys.stderr,
    )
    raise SystemExit(1)

try:
    from sixsim_gnc import q_body2ned_from_az_el_roll
except ModuleNotFoundError:
    print(
        f"Missing local package: sixsim_gnc. Expected it under {TOOLS_PYTHON_DIR}.",
        file=sys.stderr,
    )
    raise SystemExit(1)


# Generate scenario_config.hpp manually:
#
#   python -m pip install -r tools/codegen/requirements.txt
#   python tools/codegen/generate_scenario_config.py configs/scenarios/test/smoke.yaml build/generated/smoke/scenario_config.hpp
#
# Generated C++ lives under build/ and is not committed.
#
# To register a new model or integrator type, add its parser, C++ include
# renderer, C++ construction or advance-state renderer, and table entry in that
# category's section below. Register entries immediately below their functions.


def require_mapping(value, path):
    if not isinstance(value, dict):
        raise ValueError(f"{path} must be a mapping")
    return value


def require_number(mapping, key, path):
    if key not in mapping:
        raise ValueError(f"{path}.{key} is required")
    value = mapping[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{path}.{key} must be a number")
    return float(value)


def require_int(mapping, key, path):
    if key not in mapping:
        raise ValueError(f"{path}.{key} is required")
    value = mapping[key]
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{path}.{key} must be an integer")
    return value


def whole_ticks(seconds, tick_rate_hz, path):
    ticks = seconds * tick_rate_hz
    rounded_ticks = round(ticks)
    if not math.isclose(
        ticks, rounded_ticks, rel_tol=0.0, abs_tol=1e-9
    ):
        raise ValueError(
            f"{path} must represent a whole tick for the "
            f"{tick_rate_hz} Hz base tick"
        )
    if rounded_ticks <= 0:
        raise ValueError(f"{path} must be greater than zero")
    return rounded_ticks


def require_type(mapping, valid_types, path):
    actual = mapping.get("type")
    if actual not in valid_types:
        valid = ", ".join(sorted(repr(value) for value in valid_types))
        raise ValueError(f"{path}.type must be one of {valid}, got {actual!r}")
    return actual


def require_value(mapping, key, valid_values, path):
    actual = mapping.get(key)
    if actual not in valid_values:
        valid = ", ".join(sorted(repr(value) for value in valid_values))
        raise ValueError(f"{path}.{key} must be one of {valid}, got {actual!r}")
    return actual


def require_vector(mapping, key, length, path):
    if key not in mapping:
        raise ValueError(f"{path}.{key} is required")
    value = mapping[key]
    if not isinstance(value, list) or len(value) != length:
        raise ValueError(f"{path}.{key} must be a list of {length} numbers")
    if not all(
        not isinstance(item, bool) and isinstance(item, (int, float))
        for item in value
    ):
        raise ValueError(f"{path}.{key} must be a list of {length} numbers")
    return [float(item) for item in value]


def cpp_number(value):
    return repr(float(value))


def cpp_vector(values):
    return "{" + ", ".join(cpp_number(value) for value in values) + "}"


def cpp_string(value):
    return '"' + value.replace("\\", "\\\\").replace('"', '\\"') + '"'


def model(type_name, parse, include, construct, component, sources):
    return {
        "type": type_name,
        "parse": parse,
        "include": include,
        "construct": construct,
        "component": component,
        "sources": sources,
    }


def integrator(type_name, parse, include, advance_state):
    return {
        "type": type_name,
        "parse": parse,
        "include": include,
        "advance_state": advance_state,
    }


def parse_model(category, model_config, support_table):
    path = f"models.{category}"
    model_type = require_type(model_config, support_table.keys(), path)
    model_support = support_table[model_type]
    return {
        "type": model_type,
        "data": model_support["parse"](model_config, path),
        "include": model_support["include"],
        "construct": model_support["construct"],
        "component": model_support["component"],
        "sources": model_support["sources"],
    }


def render_model_include(parsed_model):
    return parsed_model["include"](parsed_model["data"])


def render_model_construction(parsed_model):
    return parsed_model["construct"](parsed_model["data"])


def parse_initial_attitude(rigid_body):
    path = "initial_state.rigid_body"
    has_q_body2ned = "q_body2ned" in rigid_body
    aer_fields = ("azimuth_rad", "elevation_rad", "roll_rad")
    present_aer_fields = [field for field in aer_fields if field in rigid_body]
    has_aer = bool(present_aer_fields)

    if has_q_body2ned and has_aer:
        raise ValueError(
            f"{path} must specify either q_body2ned or "
            "azimuth_rad/elevation_rad/roll_rad, not both"
        )

    if has_q_body2ned:
        return require_vector(rigid_body, "q_body2ned", 4, path)

    if has_aer:
        missing_aer_fields = [
            field for field in aer_fields if field not in rigid_body
        ]
        if missing_aer_fields:
            missing = ", ".join(missing_aer_fields)
            raise ValueError(f"{path} is missing AER field(s): {missing}")
        return q_body2ned_from_az_el_roll(
            require_number(rigid_body, "azimuth_rad", path),
            require_number(rigid_body, "elevation_rad", path),
            require_number(rigid_body, "roll_rad", path),
        )

    raise ValueError(
        f"{path} must specify q_body2ned or azimuth_rad/elevation_rad/roll_rad"
    )


def resolve_scenario_config_values(owner, supplied_values, path, profile_name):
    supplied_values = require_mapping(supplied_values, path)
    common_declarations = owner["config"]
    sitl_declarations = owner["sitl_config"]
    parsed_values = {}

    for config_name, config_value in supplied_values.items():
        config_path = f"{path}.{config_name}"
        require_cpp_identifier(config_name, config_path)
        scenario_declarations = [
            (scope, declaration)
            for scope, declaration in (
                ("common", common_declarations.get(config_name)),
                ("sitl", sitl_declarations.get(config_name)),
            )
            if declaration is not None
            and declaration["value"] == "set_by_scenario"
        ]
        if not scenario_declarations:
            raise ValueError(
                f"{config_path} is not declared with value: set_by_scenario "
                f"by FCU profile {profile_name}"
            )
        if len(scenario_declarations) > 1:
            raise ValueError(
                f"{config_path} is ambiguous because both common and SITL "
                "config declare it with value: set_by_scenario"
            )

        scope, declaration = scenario_declarations[0]
        parsed_values[config_name] = {
            "scope": scope,
            "datatype": declaration["datatype"],
            "value": parse_typed_value(
                config_value,
                declaration["datatype"],
                config_path,
            ),
        }

    for scope, declarations in (
        ("common", common_declarations),
        ("SITL", sitl_declarations),
    ):
        for config_name, declaration in declarations.items():
            if (
                declaration["value"] == "set_by_scenario"
                and config_name not in parsed_values
            ):
                raise ValueError(
                    f"{path}.{config_name} is required by the {scope} config "
                    "declaration value: set_by_scenario"
                )

    owner["scenario_config"] = parsed_values


# =============================================================================
# Integrators
# =============================================================================

INTEGRATORS = {}

# RK4

def parse_rk4_integrator(_simulation_config, _path):
    return {}


def include_rk4_integrator(_parsed):
    return '#include "sixsim/sim/rk4.hpp"'


def construct_rk4_integrator(_parsed):
    return """inline auto advance_state(
    const auto& current_state,
    double dt_s,
    const auto& derivative_function,
    const auto& post_step_routine) {
  return step_rk4(
      current_state, dt_s, derivative_function, post_step_routine);
}"""


INTEGRATORS["rk4"] = integrator(
    "rk4",
    parse_rk4_integrator,
    include_rk4_integrator,
    construct_rk4_integrator,
)


def parse_integrator(simulation_config):
    path = "simulation"
    integrator_type = require_value(
        simulation_config, "integrator", INTEGRATORS.keys(), path
    )
    integrator_support = INTEGRATORS[integrator_type]
    return {
        "type": integrator_type,
        "data": integrator_support["parse"](simulation_config, path),
        "include": integrator_support["include"],
        "advance_state": integrator_support["advance_state"],
    }


def render_integrator_include(parsed_integrator):
    return parsed_integrator["include"](parsed_integrator["data"])


def render_integrator_advance_state(parsed_integrator):
    return parsed_integrator["advance_state"](parsed_integrator["data"])


# =============================================================================
# Atmosphere Models
# =============================================================================

ATMOSPHERE_MODELS = {}

# Constant atmosphere

def parse_constant_atmosphere(model_config, path):
    return {
        "density_kg_per_m3": require_number(
            model_config, "density_kg_per_m3", path
        ),
        "pressure_pa": require_number(model_config, "pressure_pa", path),
        "temperature_k": require_number(model_config, "temperature_k", path),
        "speed_of_sound_m_per_s": require_number(
            model_config, "speed_of_sound_m_per_s", path
        ),
    }


def include_constant_atmosphere(_parsed):
    return '#include "sim/models/atmosphere/constant_atmosphere.hpp"'


def construct_constant_atmosphere(parsed):
    return f"""  scenario.environment.atmosphere =
      std::make_unique<ConstantAtmosphere>(AtmosphereState{{
          {cpp_number(parsed["density_kg_per_m3"])},
          {cpp_number(parsed["pressure_pa"])},
          {cpp_number(parsed["temperature_k"])},
          {cpp_number(parsed["speed_of_sound_m_per_s"])},
      }});"""


ATMOSPHERE_MODELS["constant"] = model(
    "constant",
    parse_constant_atmosphere,
    include_constant_atmosphere,
    construct_constant_atmosphere,
    "sixsim_model_atmosphere_constant",
    ["sim/models/atmosphere/constant_atmosphere.cpp"],
)


# ISA 1976 atmosphere

def parse_isa1976_atmosphere(_model_config, _path):
    return {}


def include_isa1976_atmosphere(_parsed):
    return '#include "sim/models/atmosphere/isa1976_atmosphere.hpp"'


def construct_isa1976_atmosphere(_parsed):
    return """  scenario.environment.atmosphere =
      std::make_unique<Isa1976Atmosphere>(
          scenario.environment.origin_altitude_msl_m);"""


ATMOSPHERE_MODELS["isa1976"] = model(
    "isa1976",
    parse_isa1976_atmosphere,
    include_isa1976_atmosphere,
    construct_isa1976_atmosphere,
    "sixsim_model_atmosphere_isa1976",
    ["sim/models/atmosphere/isa1976_atmosphere.cpp"],
)


# =============================================================================
# Wind Models
# =============================================================================

WIND_MODELS = {}

# Constant wind

def parse_constant_wind(model_config, path):
    return {
        "wind_ned_mps": require_vector(model_config, "wind_ned_mps", 3, path),
    }


def include_constant_wind(_parsed):
    return '#include "sim/models/wind/constant_wind.hpp"'


def construct_constant_wind(parsed):
    return f"""  scenario.environment.wind =
      std::make_unique<ConstantWind>(
          math::Vector3{cpp_vector(parsed["wind_ned_mps"])});"""


WIND_MODELS["constant"] = model(
    "constant",
    parse_constant_wind,
    include_constant_wind,
    construct_constant_wind,
    "sixsim_model_wind_constant",
    ["sim/models/wind/constant_wind.cpp"],
)


# =============================================================================
# Gravity Models
# =============================================================================

GRAVITY_MODELS = {}

# Constant gravity

def parse_constant_gravity(model_config, path):
    return {
        "gravity_mps2": require_number(model_config, "gravity_mps2", path),
    }


def include_constant_gravity(_parsed):
    return '#include "sim/models/gravity/constant_gravity.hpp"'


def construct_constant_gravity(parsed):
    return f"""  scenario.environment.gravity =
      std::make_unique<ConstantGravity>(
          {cpp_number(parsed["gravity_mps2"])});"""


GRAVITY_MODELS["constant"] = model(
    "constant",
    parse_constant_gravity,
    include_constant_gravity,
    construct_constant_gravity,
    "sixsim_model_gravity_constant",
    ["sim/models/gravity/constant_gravity.cpp"],
)


# =============================================================================
# Aerodynamics Models
# =============================================================================

AERODYNAMICS_MODELS = {}

# Zero aerodynamics

def parse_zero_aerodynamics(_model_config, _path):
    return {}


def include_zero_aerodynamics(_parsed):
    return '#include "sim/models/aerodynamics/zero_aerodynamics.hpp"'


def construct_zero_aerodynamics(_parsed):
    return (
        "  vehicle.aerodynamics = "
        "std::make_unique<ZeroAerodynamics>();"
    )


AERODYNAMICS_MODELS["zero"] = model(
    "zero",
    parse_zero_aerodynamics,
    include_zero_aerodynamics,
    construct_zero_aerodynamics,
    "sixsim_model_aerodynamics_zero",
    ["sim/models/aerodynamics/zero_aerodynamics.cpp"],
)


# SimpleAerodynamicsModelV1

def parse_simple_aerodynamics_model_v1(model_config, path):
    return {
        "reference_area_m2": require_number(
            model_config, "reference_area_m2", path
        ),
        "drag_coefficient": require_number(
            model_config, "drag_coefficient", path
        ),
        "fin_count": require_int(model_config, "fin_count", path),
        "fin_planform_area_m2": require_number(
            model_config, "fin_planform_area_m2", path
        ),
        "fin_normal_force_slope_per_rad": require_number(
            model_config, "fin_normal_force_slope_per_rad", path
        ),
        "nose_normal_force_slope_per_rad": require_number(
            model_config, "nose_normal_force_slope_per_rad", path
        ),
        "cg2cp_m_v3": require_vector(
            model_config, "cg2cp_m_v3", 3, path
        ),
    }


def include_simple_aerodynamics_model_v1(_parsed):
    return '#include "sim/models/aerodynamics/simple_aerodynamics_model_v1.hpp"'


def construct_simple_aerodynamics_model_v1(parsed):
    return f"""  vehicle.aerodynamics =
      std::make_unique<SimpleAerodynamicsModelV1>(
          SimpleAerodynamicsModelV1Params{{
              {cpp_number(parsed["reference_area_m2"])},
              {cpp_number(parsed["drag_coefficient"])},
              {parsed["fin_count"]},
              {cpp_number(parsed["fin_planform_area_m2"])},
              {cpp_number(parsed["fin_normal_force_slope_per_rad"])},
              {cpp_number(parsed["nose_normal_force_slope_per_rad"])},
              math::Vector3{cpp_vector(parsed["cg2cp_m_v3"])},
          }});"""


AERODYNAMICS_MODELS["simple_aerodynamics_model_v1"] = model(
    "simple_aerodynamics_model_v1",
    parse_simple_aerodynamics_model_v1,
    include_simple_aerodynamics_model_v1,
    construct_simple_aerodynamics_model_v1,
    "sixsim_model_aerodynamics_simple_v1",
    ["sim/models/aerodynamics/simple_aerodynamics_model_v1.cpp"],
)


# =============================================================================
# Propulsion Models
# =============================================================================

PROPULSION_MODELS = {}

# Hardcoded thrust curve propulsion

def parse_hardcoded_thrust_curve_propulsion(model_config, path):
    return {
        "thrust_direction_body": require_vector(
            model_config, "thrust_direction_body", 3, path
        ),
    }


def include_hardcoded_thrust_curve_propulsion(_parsed):
    return '#include "sim/models/propulsion/hardcoded_thrust_curve_propulsion.hpp"'


def construct_hardcoded_thrust_curve_propulsion(parsed):
    return f"""  vehicle.propulsion =
      std::make_unique<HardcodedThrustCurvePropulsion>(
          math::Vector3{cpp_vector(parsed["thrust_direction_body"])});"""


PROPULSION_MODELS["hardcoded_thrust_curve"] = model(
    "hardcoded_thrust_curve",
    parse_hardcoded_thrust_curve_propulsion,
    include_hardcoded_thrust_curve_propulsion,
    construct_hardcoded_thrust_curve_propulsion,
    "sixsim_model_propulsion_hardcoded_thrust_curve",
    ["sim/models/propulsion/hardcoded_thrust_curve_propulsion.cpp"],
)


# Hardcoded two-stage propulsion

def parse_hardcoded_two_stage_propulsion(model_config, path):
    return {
        "booster_thrust_direction_body": require_vector(
            model_config, "booster_thrust_direction_body", 3, path
        ),
        "upper_stage_thrust_direction_body": require_vector(
            model_config, "upper_stage_thrust_direction_body", 3, path
        ),
    }


def include_hardcoded_two_stage_propulsion(_parsed):
    return '#include "sim/models/propulsion/hardcoded_two_stage_propulsion.hpp"'


def construct_hardcoded_two_stage_propulsion(parsed):
    return f"""  vehicle.propulsion =
      std::make_unique<HardcodedTwoStagePropulsion>(
          HardcodedTwoStagePropulsionConfig{{
              math::Vector3{cpp_vector(parsed["booster_thrust_direction_body"])},
              math::Vector3{cpp_vector(parsed["upper_stage_thrust_direction_body"])},
          }});"""


PROPULSION_MODELS["hardcoded_two_stage"] = model(
    "hardcoded_two_stage",
    parse_hardcoded_two_stage_propulsion,
    include_hardcoded_two_stage_propulsion,
    construct_hardcoded_two_stage_propulsion,
    "sixsim_model_propulsion_hardcoded_two_stage",
    ["sim/models/propulsion/hardcoded_two_stage_propulsion.cpp"],
)


# Zero propulsion

def parse_zero_propulsion(_model_config, _path):
    return {}


def include_zero_propulsion(_parsed):
    return '#include "sim/models/propulsion/zero_propulsion.hpp"'


def construct_zero_propulsion(_parsed):
    return (
        "  vehicle.propulsion = "
        "std::make_unique<ZeroPropulsion>();"
    )


PROPULSION_MODELS["zero"] = model(
    "zero",
    parse_zero_propulsion,
    include_zero_propulsion,
    construct_zero_propulsion,
    "sixsim_model_propulsion_zero",
    ["sim/models/propulsion/zero_propulsion.cpp"],
)


MODEL_CATEGORIES = {
    "atmosphere": ATMOSPHERE_MODELS,
    "wind": WIND_MODELS,
    "gravity": GRAVITY_MODELS,
    "aerodynamics": AERODYNAMICS_MODELS,
    "propulsion": PROPULSION_MODELS,
}


def parse_actuators(vehicle):
    entries = vehicle.get("actuators", [])
    if not isinstance(entries, list):
        raise ValueError("vehicle.actuators must be a list")
    parsed = []
    names = set()
    parameter_fields = (
        "wn_rps", "zeta", "min_deflection", "max_deflection",
        "max_deflection_rate", "max_deflection_acceleration",
    )
    for index, entry in enumerate(entries):
        path = f"vehicle.actuators[{index}]"
        entry = require_mapping(entry, path)
        unknown_keys = set(entry) - {"name", "type", "initial_state", *parameter_fields}
        if unknown_keys:
            raise ValueError(f"{path} has unknown keys: {', '.join(sorted(unknown_keys))}")
        name = entry.get("name")
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f"{path}.name must be a non-empty string")
        if name in names:
            raise ValueError(f"{path}.name duplicates actuator {name!r}")
        names.add(name)
        require_type(entry, ("second_order",), path)
        params = {}
        for field in parameter_fields:
            if field in ("wn_rps", "zeta") or field in entry:
                value = require_number(entry, field, path)
                if not math.isfinite(value):
                    raise ValueError(f"{path}.{field} must be finite; omit limits for unbounded defaults")
                params[field] = value
        if params["wn_rps"] <= 0.0 or params["zeta"] < 0.0:
            raise ValueError(f"{path} requires positive wn_rps and nonnegative zeta")
        for field in ("max_deflection_rate", "max_deflection_acceleration"):
            if params.get(field, 0.0) < 0.0:
                raise ValueError(f"{path}.{field} must be nonnegative")
        minimum = params.get("min_deflection", -math.inf)
        maximum = params.get("max_deflection", math.inf)
        if minimum > maximum:
            raise ValueError(f"{path} requires min_deflection <= max_deflection")
        initial_path = f"{path}.initial_state"
        initial = require_mapping(entry.get("initial_state", {}), initial_path)
        if set(initial) - {"deflection", "deflection_rate"}:
            raise ValueError(f"{initial_path} only accepts deflection and deflection_rate")
        state = {}
        for field in ("deflection", "deflection_rate"):
            value = require_number(initial, field, initial_path) if field in initial else 0.0
            if not math.isfinite(value):
                raise ValueError(f"{initial_path}.{field} must be finite")
            state[field] = value
        if not minimum <= state["deflection"] <= maximum:
            raise ValueError(f"{initial_path}.deflection must be within deflection bounds")
        if abs(state["deflection_rate"]) > params.get("max_deflection_rate", math.inf):
            raise ValueError(f"{initial_path}.deflection_rate exceeds the rate limit")
        parsed.append({"name": name, "params": params, "initial_state": state})
    return parsed


def render_actuator_constructions(config):
    constructions = []
    for actuator in config["actuators"]:
        params = ", ".join(
            f".{field} = {cpp_number(value)}"
            for field, value in actuator["params"].items()
        )
        state = actuator["initial_state"]
        constructions.append(
            "  vehicle.actuators.create_actuator<SecondOrderActuatorModel>(\n"
            f"      {cpp_string(actuator['name'])},\n"
            f"      SecondOrderActuatorParams{{{params}}},\n"
            f"      ActuatorState{{{cpp_number(state['deflection'])}, "
            f"{cpp_number(state['deflection_rate'])}}});"
        )
    return "\n".join(constructions)


def load_scenario(path):
    with path.open("r", encoding="utf-8") as stream:
        scenario = yaml.safe_load(stream)
    return require_mapping(scenario, "scenario")


def cpp_event_value(value, path):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float) and math.isfinite(value):
        return repr(value)
    if isinstance(value, str):
        return (cpp_string(value)
                .replace("\n", "\\n")
                .replace("\r", "\\r")
                .replace("\t", "\\t"))
    if isinstance(value, list):
        return "{" + ", ".join(
            cpp_event_value(item, f"{path}[{index}]")
            for index, item in enumerate(value)
        ) + "}"
    raise ValueError(
        f"{path} must be a boolean, integer, finite number, string, or list"
    )


def parse_events(scenario):
    entries = scenario.get("events", [])
    if not isinstance(entries, list):
        raise ValueError("events must be a list")
    events = []
    for index, entry in enumerate(entries):
        path = f"events[{index}]"
        entry = require_mapping(entry, path)
        unknown_keys = set(entry) - {"type", "config"}
        if unknown_keys:
            raise ValueError(f"{path}.{sorted(unknown_keys)[0]} is not a supported field")
        event_type = require_cpp_identifier(entry.get("type"), f"{path}.type")
        header = REPO_ROOT / "sim" / "events" / f"{event_type}.hpp"
        if not header.is_file():
            raise ValueError(f"{path}.type has no implementation header: {header}")
        config = require_mapping(entry.get("config", {}), f"{path}.config")
        fields = {}
        for name, value in config.items():
            require_cpp_identifier(name, f"{path}.config key")
            fields[name] = cpp_event_value(value, f"{path}.config.{name}")
        events.append({"type": event_type, "config": fields})
    return events


def render_event_constructions(events):
    lines = []
    for index, event in enumerate(events):
        event_type = event["type"]
        config_name = f"event_{index}_config"
        lines.append(f"  {event_type}Config {config_name}{{}};")
        for name, value in event["config"].items():
            lines.append(f"  {config_name}.{name} = {value};")
        lines.append(f"  events.add(std::make_unique<{event_type}>({config_name}));")
    return "\n".join(lines)


def parse_scenario(scenario):
    environment = require_mapping(scenario.get("environment", {}), "environment")
    origin_altitude_msl_m = (
        require_number(environment, "origin_altitude_msl_m", "environment")
        if "origin_altitude_msl_m" in environment
        else 0.0
    )
    simulation = require_mapping(scenario.get("simulation"), "simulation")
    dt_s = require_number(simulation, "dt_s", "simulation")
    logging_rate_hz = require_number(simulation, "logging_rate_hz", "simulation")
    if logging_rate_hz <= 0.0:
        raise ValueError("simulation.logging_rate_hz must be greater than zero")

    initial_state = require_mapping(scenario.get("initial_state"), "initial_state")
    rigid_body = require_mapping(
        initial_state.get("rigid_body"), "initial_state.rigid_body"
    )
    models = require_mapping(scenario.get("models"), "models")
    vehicle = require_mapping(scenario.get("vehicle"), "vehicle")
    is_two_stage = vehicle.get("is_two_stage", False)
    if not isinstance(is_two_stage, bool):
        raise ValueError("vehicle.is_two_stage must be a boolean")
    vehicle_name = vehicle.get("name", "vehicle_0")
    if not isinstance(vehicle_name, str) or not vehicle_name.strip():
        raise ValueError("vehicle.name must be a non-empty string")
    fcu_entries = vehicle.get("fcus", [])
    if not isinstance(fcu_entries, list):
        raise ValueError("vehicle.fcus must be a list of FCU entries")
    resolved_fcu_profiles = []
    for index, fcu_entry in enumerate(fcu_entries):
        fcu_path = f"vehicle.fcus[{index}]"
        fcu_entry = require_mapping(fcu_entry, fcu_path)
        unknown_keys = set(fcu_entry) - {"profile", "devices"}
        if unknown_keys:
            unknown_key = sorted(unknown_keys)[0]
            raise ValueError(f"{fcu_path}.{unknown_key} is not a supported field")
        fcu_name = fcu_entry.get("profile")
        if not isinstance(fcu_name, str) or not fcu_name.strip():
            raise ValueError(f"{fcu_path}.profile must be a non-empty string")
        profile = resolve_fcu_profile(fcu_name)

        scenario_devices = require_mapping(
            fcu_entry.get("devices", {}), f"{fcu_path}.devices"
        )
        profile_devices = profile["devices"]
        for device_name in scenario_devices:
            require_cpp_identifier(device_name, f"{fcu_path}.devices key")
            if device_name not in profile_devices:
                raise ValueError(
                    f"{fcu_path}.devices.{device_name} is not declared by "
                    f"FCU profile {fcu_name}"
                )

        for device_name, device in profile_devices.items():
            if device_name == "sensors":
                scenario_sensors = require_mapping(
                    scenario_devices.get("sensors", {}),
                    f"{fcu_path}.devices.sensors",
                )
                for sensor_name in scenario_sensors:
                    require_cpp_identifier(
                        sensor_name,
                        f"{fcu_path}.devices.sensors.{sensor_name}",
                    )
                    if sensor_name not in device:
                        raise ValueError(
                            f"{fcu_path}.devices.sensors.{sensor_name} is not "
                            f"declared by FCU profile {fcu_name}"
                        )
                for sensor_name, sensor in device.items():
                    sensor_path = (
                        f"{fcu_path}.devices.sensors.{sensor_name}"
                    )
                    resolve_scenario_config_values(
                        sensor,
                        scenario_sensors.get(sensor_name, {}),
                        sensor_path,
                        fcu_name,
                    )
            else:
                device_path = f"{fcu_path}.devices.{device_name}"
                resolve_scenario_config_values(
                    device,
                    scenario_devices.get(device_name, {}),
                    device_path,
                    fcu_name,
                )
        resolved_fcu_profiles.append(profile)
    for profile in resolved_fcu_profiles:
        step_ticks = whole_ticks(
            dt_s,
            profile["base_tick_hz"],
            f"simulation.dt_s for FCU profile {profile['name']}",
        )
        if profile["base_tick_hz"] % profile["cycle_rate_hz"] != 0:
            raise ValueError(
                f"FCU profile {profile['name']}.cycle_rate_hz must produce a "
                f"whole-tick cycle period at {profile['base_tick_hz']} Hz"
            )
        cycle_period_ticks = profile["base_tick_hz"] // profile["cycle_rate_hz"]
        if cycle_period_ticks % step_ticks != 0:
            raise ValueError(
                f"simulation.dt_s ({step_ticks} ticks) must divide the "
                f"{profile['name']} flight cycle period "
                f"({cycle_period_ticks} ticks)"
            )
    mass_properties = require_mapping(
        vehicle.get("mass_properties"), "vehicle.mass_properties"
    )
    mass_properties_path = "vehicle.mass_properties"
    sustainer_mass_properties = {}
    if is_two_stage:
        stack = require_mapping(
            mass_properties.get("stack"), "vehicle.mass_properties.stack"
        )
        sustainer = require_mapping(
            mass_properties.get("sustainer"), "vehicle.mass_properties.sustainer"
        )
        sustainer_mass_properties = {
            "unloaded_mass_kg": require_number(
                sustainer, "unloaded_mass_kg", "vehicle.mass_properties.sustainer"
            ),
            "inertia_body_kgm2": require_vector(
                sustainer, "inertia_body_kgm2", 3, "vehicle.mass_properties.sustainer"
            ),
        }
        mass_properties = stack
        mass_properties_path = "vehicle.mass_properties.stack"

    parsed_models = {}
    for category, support_table in MODEL_CATEGORIES.items():
        model_config = require_mapping(models.get(category), f"models.{category}")
        parsed_models[category] = parse_model(category, model_config, support_table)

    parsed_integrator = parse_integrator(simulation)
    q_body2ned = parse_initial_attitude(rigid_body)

    return {
        "origin_altitude_msl_m": origin_altitude_msl_m,
        "vehicle_name": vehicle_name,
        "is_two_stage": is_two_stage,
        "actuators": parse_actuators(vehicle),
        "fcu_profiles": resolved_fcu_profiles,
        "dt_s": dt_s,
        "logging_rate_hz": logging_rate_hz,
        "events": parse_events(scenario),
        "position_ned_m": require_vector(
            rigid_body, "position_ned_m", 3, "initial_state.rigid_body"
        ),
        "velocity_body_mps": require_vector(
            rigid_body, "velocity_body_mps", 3, "initial_state.rigid_body"
        ),
        "omega_body_rps": require_vector(
            rigid_body, "omega_body_rps", 3, "initial_state.rigid_body"
        ),
        "q_body2ned": q_body2ned,
        "unloaded_mass_kg": require_number(
            mass_properties, "unloaded_mass_kg", mass_properties_path
        ),
        "inertia_body_kgm2": require_vector(
            mass_properties, "inertia_body_kgm2", 3, mass_properties_path
        ),
        "sustainer_mass_properties": sustainer_mass_properties,
        "integrator": parsed_integrator,
        "models": parsed_models,
    }


def render_model_includes(config):
    return "\n".join(
        render_model_include(config["models"][category])
        for category in MODEL_CATEGORIES
    )


def render_model_constructions(config, categories):
    return "\n\n".join(
        render_model_construction(config["models"][category])
        for category in categories
    )


def render_sitl_sensor_includes(config):
    sensor_types = {
        sensor_config["type"]
        for profile in config["fcu_profiles"]
        for sensor_config in profile["devices"]["sensors"].values()
    }
    return "\n".join(
        f'#include "hal/sitl/{sensor_type}.hpp"'
        for sensor_type in sorted(sensor_types)
    )


def render_sitl_fcu_includes(config):
    includes = []
    for profile in config["fcu_profiles"]:
        for include in (
            f'hal/sitl/{profile["name"]}/hal.hpp',
            f'flight/src/profiles/{profile["name"]}/flight_program.hpp',
        ):
            if include not in includes:
                includes.append(include)
    includes.insert(0, "sixsim/flight/runtime.hpp")
    return "\n".join(f'#include "{include}"' for include in includes)


def render_configured_fcu_types(config):
    if not config["fcu_profiles"]:
        return "using ConfiguredFcus = std::tuple<>;"

    runtime_types = []
    for profile in config["fcu_profiles"]:
        revision = profile["name"]
        runtime_types.append(
            f"std::unique_ptr<sixsim::flight::{revision}::FlightRuntime<"
            f"sixsim::hal::{revision}::SitlFcu>>"
        )
    return "using ConfiguredFcus = std::tuple<\n    " + ",\n    ".join(
        runtime_types
    ) + "\n>;"


def render_fcu_constructions(config):
    lines = []
    for index, profile in enumerate(config["fcu_profiles"]):
        registry = f"fcu_{index}_devices"
        lines.append(
            f"  auto {registry} = "
            "std::make_unique<hal::SitlDeviceRegistry>();"
        )
        for sensor_name, sensor_config in profile["devices"]["sensors"].items():
            sensor_type = sensor_config["type"]
            lines.append(
                f"  {registry}->sensors()"
                f'.create_sensor<hal::Sitl_{sensor_type}>'
                f"({cpp_string(sensor_name)});"
            )
        lines.extend(
            f"  {line}"
            for line in render_scenario_fcu_config_assignments(
                profile, registry + "->"
            )
        )
        lines.append("")

    lines.append("  return ConfiguredFcus{")
    for index, profile in enumerate(config["fcu_profiles"]):
        revision = profile["name"]
        lines.extend(
            (
                f"      std::make_unique<",
                f"          sixsim::flight::{revision}::FlightRuntime<",
                f"              sixsim::hal::{revision}::SitlFcu>>(",
                "          flight::FlightTimingConfig{",
                f'              {profile["base_tick_hz"]},',
                f'              {profile["cycle_rate_hz"]}}},',
                f'          sixsim::hal::{profile["name"]}::SitlHal{{',
                f"              std::move(fcu_{index}_devices)}}",
                "      ),",
            )
        )
    lines.append("  };")
    return "\n".join(lines)


def render_fcu_config_paths(config):
    profile_names = []
    for profile in config["fcu_profiles"]:
        if profile["name"] not in profile_names:
            profile_names.append(profile["name"])
    return "\n".join(
        "  scenario.fcu_config_paths.emplace_back("
        + cpp_string(
            str((REPO_ROOT / "configs" / "fcus" / f"{profile_name}.yaml").resolve())
        )
        + ");"
        for profile_name in profile_names
    )


def render_build_manifest(config):
    lines = [
        "# Generated by generate_scenario_config.py. Do not edit.",
        "",
    ]
    components = []
    for category in MODEL_CATEGORIES:
        model_config = config["models"][category]
        component = model_config["component"]
        if component in components:
            continue
        components.append(component)
        lines.append(f"sixsim_add_model_component({component}")
        for source in model_config["sources"]:
            lines.append(f'  "${{CMAKE_SOURCE_DIR}}/{source}"')
        lines.extend((")", ""))

    lines.append("set(SIXSIM_SCENARIO_MODEL_COMPONENTS")
    lines.extend(f"  {component}" for component in components)
    lines.extend((")", ""))

    lines.append("set(SIXSIM_SCENARIO_FCU_PROFILES")
    profile_names = []
    for profile in config["fcu_profiles"]:
        if profile["name"] not in profile_names:
            profile_names.append(profile["name"])
    lines.extend(f"  {profile_name}" for profile_name in profile_names)
    lines.extend((")", ""))

    lines.append("set(SIXSIM_SCENARIO_CONFIGURATION_DEPENDENCIES")
    for profile in config["fcu_profiles"]:
        lines.append(
            '  "${CMAKE_SOURCE_DIR}/configs/fcus/'
            f'{profile["name"]}.yaml"'
        )
    lines.extend((")", ""))
    return "\n".join(lines)


def render_scenario_config(config):
    event_includes = "\n".join(
        f'#include "sim/events/{name}.hpp"'
        for name in dict.fromkeys(event["type"] for event in config["events"])
    )
    sustainer_mass_initialization = ""
    if config["is_two_stage"]:
        sustainer = config["sustainer_mass_properties"]
        sustainer_mass_initialization = f"""  vehicle.sustainer_mass_properties.unloaded_mass_kg =
      {cpp_number(sustainer["unloaded_mass_kg"])};
  vehicle.sustainer_mass_properties.inertia_body_kgm2 =
      {cpp_vector(sustainer["inertia_body_kgm2"])};"""
    return f"""#pragma once

{render_integrator_include(config["integrator"])}
#include "sixsim/flight/flight_computer.hpp"
#include "sixsim/sim/scenario.hpp"
#include "sixsim/sim/simulation_event.hpp"
{event_includes}
{render_sitl_fcu_includes(config)}
{render_sitl_sensor_includes(config)}

{render_model_includes(config)}
{'#include "sim/models/actuators/second_order_actuator.hpp"' if config['actuators'] else ''}

#include <memory>
#include <tuple>
#include <utility>

namespace sixsim::sim {{

{render_integrator_advance_state(config["integrator"])}

{render_configured_fcu_types(config)}
using ConfiguredVehicle = Vehicle<ConfiguredFcus>;

inline Scenario build_scenario() {{
  Scenario scenario{{}};
  scenario.environment.origin_altitude_msl_m =
      {cpp_number(config["origin_altitude_msl_m"])};
  scenario.simulation.dt_s = {cpp_number(config["dt_s"])};
  scenario.logging_rate_hz = {cpp_number(config["logging_rate_hz"])};
  scenario.source_scenario_path = {cpp_string(config["scenario_path"])};
  scenario.default_run_directory = {cpp_string(config["run_directory"])};
{render_fcu_config_paths(config)}

{render_model_constructions(config, ("atmosphere", "wind", "gravity"))}

  return scenario;
}}

inline SimulationEvents build_events() {{
  SimulationEvents events{{}};
{render_event_constructions(config["events"])}
  return events;
}}

inline ConfiguredFcus build_fcus() {{
{render_fcu_constructions(config)}
}}

inline ConfiguredVehicle build_vehicle() {{
  ConfiguredVehicle vehicle{{build_fcus()}};
  vehicle.name = {cpp_string(config["vehicle_name"])};
  vehicle.is_two_stage = {"true" if config["is_two_stage"] else "false"};
  vehicle.state.position_ned_m =
      {cpp_vector(config["position_ned_m"])};
  vehicle.state.velocity_body_mps =
      {cpp_vector(config["velocity_body_mps"])};
  vehicle.state.omega_body_rps =
      {cpp_vector(config["omega_body_rps"])};
  vehicle.state.q_body2ned = {cpp_vector(config["q_body2ned"])};
  vehicle.mass_properties.unloaded_mass_kg =
      {cpp_number(config["unloaded_mass_kg"])};
  vehicle.mass_properties.mass_kg =
      vehicle.mass_properties.unloaded_mass_kg;
  vehicle.mass_properties.inertia_body_kgm2 =
      {cpp_vector(config["inertia_body_kgm2"])};
{sustainer_mass_initialization}
{render_actuator_constructions(config)}

{render_model_constructions(config, ("aerodynamics", "propulsion"))}

  return vehicle;
}}

}}  // namespace sixsim::sim
"""


def main():
    parser = argparse.ArgumentParser(
        description="Generate SixSim scenario build or C++ configuration."
    )
    parser.add_argument(
        "--build-manifest",
        action="store_true",
        help="generate a configure-time CMake build manifest",
    )
    parser.add_argument("scenario", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    try:
        scenario = load_scenario(args.scenario)
        config = parse_scenario(scenario)
        config["scenario_path"] = str(args.scenario.resolve())
        config["run_directory"] = f"runs/{args.scenario.stem}"
    except OSError as error:
        print(f"Failed to read {args.scenario}: {error}", file=sys.stderr)
        return 1
    except yaml.YAMLError as error:
        print(f"Invalid YAML {args.scenario}: {error}", file=sys.stderr)
        return 1
    except ValueError as error:
        print(f"Invalid scenario {args.scenario}: {error}", file=sys.stderr)
        return 1

    args.output.parent.mkdir(parents=True, exist_ok=True)
    rendered = (
        render_build_manifest(config)
        if args.build_manifest
        else render_scenario_config(config)
    )
    args.output.write_text(rendered, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
