#!/usr/bin/env python3
"""Save the live SLAM /map as the latest ``map/manda.yaml`` + ``manda.pgm``.

Every run overwrites the previous latest map.  The map is saved through
``nav2_map_server map_saver_cli`` to temporary files first and only replaces
``manda.pgm`` / ``manda.yaml`` after the save succeeds, so an interrupted save
cannot corrupt the last good map.  The YAML ``image`` field is normalised to
``manda.pgm`` (relative to the YAML), which ``airy_3d_sim.launch.py`` resolves
at navigation start-up.

Usage:
    ros2 run airy_nav save_slam_map.py
    ros2 run airy_nav save_slam_map.py --map-dir /path/to/map
"""

import argparse
import os
import subprocess
import sys

import yaml


def _workspace_root():
    """Best-effort workspace root from the installed script or the cwd."""
    starts = [os.path.dirname(os.path.abspath(__file__)), os.getcwd()]
    for start in starts:
        current = start
        for _ in range(8):
            if (os.path.isdir(os.path.join(current, "src"))
                    and os.path.isdir(os.path.join(current, "install"))):
                return current
            parent = os.path.dirname(current)
            if parent == current:
                break
            current = parent
    return None


def _default_map_dir():
    env_dir = os.environ.get("AIRY_MAP_DIR", "").strip()
    if env_dir:
        return os.path.abspath(env_dir)
    root = _workspace_root()
    if root is not None:
        return os.path.join(root, "map")
    return os.path.abspath("map")


def _remove_quietly(path):
    try:
        os.remove(path)
    except OSError:
        pass


def main():
    parser = argparse.ArgumentParser(
        description="Save /map to <map-dir>/manda.yaml and manda.pgm "
                    "(overwrites the latest map).")
    parser.add_argument(
        "--map-dir", default=None,
        help="Output map directory (default: $AIRY_MAP_DIR or <workspace>/map)")
    parser.add_argument(
        "--name", default="manda",
        help="Output file stem (default: manda -> manda.yaml + manda.pgm)")
    parser.add_argument(
        "--topic", default="/map",
        help="OccupancyGrid topic to save (default: /map)")
    args = parser.parse_args()

    if not args.name or os.path.basename(args.name) != args.name:
        parser.error("--name must be a plain file name stem (no directories)")

    map_dir = (os.path.abspath(args.map_dir) if args.map_dir
               else _default_map_dir())
    os.makedirs(map_dir, exist_ok=True)

    final_yaml = os.path.join(map_dir, args.name + ".yaml")
    final_pgm = os.path.join(map_dir, args.name + ".pgm")
    tmp_stem = os.path.join(map_dir, f".{args.name}_saving_{os.getpid()}")
    tmp_yaml = tmp_stem + ".yaml"
    tmp_pgm = tmp_stem + ".pgm"
    norm_yaml = tmp_stem + ".norm.yaml"

    print(f"[save_slam_map] saving {args.topic} -> "
          f"{final_yaml} + {final_pgm}")
    cmd = [
        "ros2", "run", "nav2_map_server", "map_saver_cli",
        "-t", args.topic,
        "-f", tmp_stem,
    ]
    try:
        result = subprocess.run(cmd)
        if result.returncode != 0:
            print(f"[save_slam_map] map_saver_cli failed "
                  f"(exit {result.returncode})", file=sys.stderr)
            return result.returncode
        if not (os.path.isfile(tmp_yaml) and os.path.isfile(tmp_pgm)):
            print("[save_slam_map] map_saver_cli did not produce "
                  "yaml/pgm output", file=sys.stderr)
            return 1

        with open(tmp_yaml, "r") as handle:
            config = yaml.safe_load(handle) or {}
        config["image"] = os.path.basename(final_pgm)
        with open(norm_yaml, "w") as handle:
            yaml.safe_dump(config, handle, sort_keys=False)

        # Replace PGM first, then YAML, so the YAML never points at a missing
        # or half-written image for longer than necessary.
        os.replace(tmp_pgm, final_pgm)
        os.replace(norm_yaml, final_yaml)
        print(f"[save_slam_map] latest map updated: {final_yaml} "
              f"(image: {config['image']})")
        return 0
    finally:
        for path in (tmp_yaml, tmp_pgm, norm_yaml):
            _remove_quietly(path)


if __name__ == "__main__":
    sys.exit(main())
