"""Find files in this repo (maps, global paths) from wherever the package is installed.

The repo lives at ~/Documents/limo_final on the LIMO and at ws_limo_humble on the laptop, and the
installed package sits inside it (install/my_limo_planner/...). So walk up from this file until the
wanted folder shows up. Used by the launch files and global_path_publisher so that a map copied into
maps/ and a path made by tools/make_global_path.sh are picked up without typing their paths.
"""
import glob
import os

MAPS_DIR = 'maps'
OUTPUTS_DIR = os.path.join('src', 'Raceline-Optimization', 'outputs')


def find_dir(relative_dir):
    directory = os.path.dirname(os.path.realpath(__file__))
    while True:
        candidate = os.path.join(directory, relative_dir)
        if os.path.isdir(candidate):
            return candidate
        parent = os.path.dirname(directory)
        if parent == directory:
            return None
        directory = parent


def newest(pattern):
    files = [f for f in glob.glob(pattern) if os.path.isfile(f)]
    return max(files, key=os.path.getmtime) if files else ''


def newest_map():
    """The most recently added or changed maps/*.yaml ('' if none)."""
    d = find_dir(MAPS_DIR)
    return newest(os.path.join(d, '*.yaml')) if d else ''


def newest_global_path():
    """The most recently made src/Raceline-Optimization/outputs/<map>/traj_race_cl.csv ('' if none)."""
    d = find_dir(OUTPUTS_DIR)
    return newest(os.path.join(d, '*', 'traj_race_cl.csv')) if d else ''
