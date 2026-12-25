#!/usr/bin/env python3
"""MarsLab's own main.py with the rovers' lidar read from the raw renderer output (raw_lidar.py; environment LIDAR_SOURCE).
scripts/run.sh uses it for lidar_source raw or both; everything else is MarsLab's."""
import logging
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import raw_lidar  # noqa: E402

from marslab.main import main  # noqa: E402

logging.basicConfig(level=logging.INFO, format='[%(name)s] %(levelname)s: %(message)s')
raw_lidar.install(os.environ.get('LIDAR_SOURCE', 'raw'))
raise SystemExit(main())
