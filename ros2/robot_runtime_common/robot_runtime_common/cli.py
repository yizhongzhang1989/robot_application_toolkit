"""Export central configuration for native ROS nodes without modifying their drivers."""

import argparse
from pathlib import Path

import yaml

from .config import ConfigManager


def native_parameters(config_file, node_name, *, config_key=""):
    return ConfigManager(config_file, expand_environment=False).node_parameters(
        node_name, key=config_key
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config-file", required=True)
    parser.add_argument("--node", required=True, help="Fully qualified ROS node name")
    parser.add_argument("--config-key", default="")
    parser.add_argument("--output", required=True, help="New ROS parameters YAML file")
    args = parser.parse_args()
    if not args.node.startswith("/"):
        parser.error("--node must be a fully qualified name")
    parameters = native_parameters(args.config_file, args.node, config_key=args.config_key)
    with Path(args.output).open("x", encoding="utf-8") as output:
        yaml.safe_dump({args.node: {"ros__parameters": parameters}}, output, sort_keys=False)


if __name__ == "__main__":
    main()
