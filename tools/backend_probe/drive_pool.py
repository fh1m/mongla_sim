#!/usr/bin/env python3
"""Compatibility entry point for the original bounded surge probe. Use the installed simulator."""
import argparse
import os
from pathlib import Path
import sys

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--omit-load', action='store_true')
    args = p.parse_args()
    os.environ.setdefault('MONGLA_SIM_PYTHON', sys.executable)
    os.execvp('ros2', ['ros2', 'launch', 'mongla_sim_bringup', 'sim.launch.py', 'profile:=fixture',
                      'archive:=' + str(Path(__file__).resolve().parents[2]),
                      'omit_load:=' + str(args.omit_load).lower()])
