"""Persist the effective ENU frame exposed by the ROS 2 fusion node."""

import math

import yaml


def capture_fusion_origin(read_parameters, run):
    keys = ["effective_map_origin_latitude_deg", "effective_map_origin_longitude_deg",
            "effective_map_origin_altitude_m", "enu_origin_source"]
    values = read_parameters(keys)
    # rcl_interfaces/ParameterType: PARAMETER_DOUBLE=3, PARAMETER_STRING=4.
    if [v.type for v in values] != [3, 3, 3, 4]:
        raise RuntimeError("Fusion did not provide an effective ENU origin")
    numbers = [v.double_value for v in values[:3]]
    if not all(math.isfinite(x) for x in numbers) or not values[3].string_value:
        raise RuntimeError("Invalid Fusion origin")
    result = dict(zip(keys, numbers + [values[3].string_value]))
    (run / "live_enu_origin.yaml").write_text(yaml.safe_dump(result), encoding="utf-8")
    return result
