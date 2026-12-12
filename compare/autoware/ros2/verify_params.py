#!/usr/bin/env python3
"""Checks, on the running stack, that every parameter that compare/autoware/params.py wrote reached its node with the same value and type.

    verify_params.py <dir of the <node>.param.yaml files> [--defaults]

rclcpp drops a parameter that the node never declares (a misspelt or renamed name) without a word, so the files alone prove nothing.
This asks each node (`ros2 param dump`) and exits 1 when a parameter of the files is not declared by the node, or has another value or
type, or when a node is not on the graph. `--defaults` also prints, as Markdown, what each node declares beyond the files: the values
that stay at upstream's default (the table of `params.py --table`, from the nodes themselves).

Runs in the image (Python 3.10, PyYAML, the ROS 2 environment of /opt/autoware/install/setup.bash sourced).
"""
import argparse
import subprocess
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE / "launch"))
import params  # noqa: E402
import topics  # noqa: E402

IGNORED = ("qos_overrides.", "use_sim_time", "start_type_description_service")


def flat(tree, prefix=""):
    out = {}
    for key, value in tree.items():
        name = f"{prefix}.{key}" if prefix else str(key)
        if isinstance(value, dict):
            out.update(flat(value, name))
        else:
            out[name] = value
    return out


def fqn(name):
    namespace = topics.NODE[name][0].rstrip("/")
    return f"{namespace}/{name}"


def dump(node):
    # --no-daemon: `ros2 param` would start a ros2 daemon, a helper process that nobody planned for (a run with one is invalid); a direct node needs the spin time to discover
    result = subprocess.run(["ros2", "param", "dump", "--no-daemon", "--spin-time", "2", node], capture_output=True, text=True, timeout=60)
    if result.returncode != 0 or not result.stdout.strip():
        return None
    loaded = yaml.safe_load(result.stdout)
    return flat(next(iter(loaded.values()))["ros__parameters"])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("params_dir", type=Path)
    parser.add_argument("--defaults", action="store_true")
    args = parser.parse_args()
    failed = False
    report = []
    for name in params.NODES:
        node = fqn(name)
        mine = flat(yaml.safe_load((args.params_dir / f"{name}.param.yaml").read_text())["/**"]["ros__parameters"])
        theirs = dump(node)
        if theirs is None:
            print(f"FAIL {node}: not on the graph (or no parameters)")
            failed = True
            continue
        bad = []
        for key, value in mine.items():
            if key not in theirs:
                bad.append(f"{key}: the node does not declare it")
            elif theirs[key] != value or type(theirs[key]) is not type(value):
                bad.append(f"{key}: file {value!r} ({type(value).__name__}), node {theirs[key]!r} ({type(theirs[key]).__name__})")
        if theirs.get("use_sim_time") is not True:
            bad.append("use_sim_time is not true")
        if bad:
            failed = True
            print(f"FAIL {node}:")
            for line in bad:
                print(f"       {line}")
        else:
            print(f"ok   {node}: {len(mine)} parameters of the files are on the node with their values")
        rest = {k: v for k, v in theirs.items() if k not in mine and not k.startswith(IGNORED[0]) and k not in IGNORED[1:]}
        report.append((name, rest))
    if args.defaults:
        print("\n## Declared by the nodes, not in the files (upstream's values: files of upstream's packages, or the code)\n")
        for name, rest in report:
            print(f"### {name}\n")
            groups = {}
            for key, value in rest.items():
                groups.setdefault(key.split(".")[0], []).append((key, value))
            print("| parameter | value |\n|---|---|")
            for top, items in groups.items():
                if len(items) > 8:
                    print(f"| `{top}.*` | {len(items)} values |")
                else:
                    for key, value in items:
                        print(f"| `{key}` | {value!r} |")
            print()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
