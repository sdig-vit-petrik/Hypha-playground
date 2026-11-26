#!/usr/bin/env python3
"""usage: ros_args.py <params.toml> <port.toml>

Prints the private ROS 1 parameters of a comparison as `_name:=value` arguments, one per
line. <params.toml> lists each as a row with the setting of the port's TOML file that means
the same; the row's `toml_value` must equal what <port.toml> holds (a row with no
`toml_value` says the key is absent), or the script fails.

A row's `ros` is a parameter name, or `list[element].field` for the field of one struct in a
list parameter; the structs are listed in the order of their first row and each gets
`name: element`. A list is printed as compact JSON, which YAML reads (compare/ros/params-node.sh).
"""
import json
import re
import sys
import tomllib

LIST_FIELD = re.compile(r"(\w+)\[(\w+)\]\.(\w+)")


def lookup(config, dotted_path):
    """The value at the path, or None where a table or the key is missing."""
    for key in dotted_path.split("."):
        if not isinstance(config, dict) or key not in config:
            return None
        config = config[key]
    return config


def ros_values(rows):
    """The ROS parameters of the rows: {name: value}, a list parameter's value a list of dicts."""
    values, elements = {}, {}
    for row in rows:
        field = LIST_FIELD.fullmatch(row["ros"])
        if field:
            name, element, key = field.groups()
            target = elements.setdefault(name, {}).setdefault(element, {"name": element})
        else:
            target, key = values, row["ros"]
        if target.setdefault(key, row["ros_value"]) != row["ros_value"]:
            sys.exit(f"ros_args: {row['ros']} has two values")
    return values | {name: list(structs.values()) for name, structs in elements.items()}


def yaml(value):
    if isinstance(value, list):
        return json.dumps(value, separators=(",", ":"))
    return str(value).lower() if isinstance(value, bool) else str(value)


def main(params_path, port_path):
    with open(params_path, "rb") as f:
        rows = tomllib.load(f)["param"]
    with open(port_path, "rb") as f:
        port = tomllib.load(f)
    for row in rows:
        actual = lookup(port, row["toml"])
        if actual != row.get("toml_value"):
            sys.exit(f"ros_args: {port_path}: {row['toml']} is {actual!r}, "
                     f"{params_path} says {row.get('toml_value')!r}")
    for name, value in ros_values(rows).items():
        print(f"_{name}:={yaml(value)}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
