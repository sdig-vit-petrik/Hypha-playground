#!/usr/bin/env python3
"""usage: ros_args.py <params.toml> <port.toml>

Prints the private ROS 1 parameters of a comparison as `_name:=value` arguments, one per
line. <params.toml> lists each as a row with the setting of the port's TOML file that means
the same; the row's `toml_value` must equal what <port.toml> holds, or the script fails.
"""
import sys
import tomllib


def lookup(config, dotted_path):
    for key in dotted_path.split("."):
        config = config[key]
    return config


def yaml(value):
    return str(value).lower() if isinstance(value, bool) else str(value)


def main(params_path, port_path):
    with open(params_path, "rb") as f:
        rows = tomllib.load(f)["param"]
    with open(port_path, "rb") as f:
        port = tomllib.load(f)
    values = {}
    for row in rows:
        actual = lookup(port, row["toml"])
        if actual != row["toml_value"]:
            sys.exit(f"ros_args: {port_path}: {row['toml']} is {actual!r}, "
                     f"{params_path} says {row['toml_value']!r}")
        if values.setdefault(row["ros"], row["ros_value"]) != row["ros_value"]:
            sys.exit(f"ros_args: {params_path}: {row['ros']} has two values")
    for name, value in values.items():
        print(f"_{name}:={yaml(value)}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
