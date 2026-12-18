#!/usr/bin/env python3
"""
REEMAN SLAM Studio
Live monitor for the REEMAN 3.0 robot's BUILT-IN mapping/SLAM system.

This application does not implement a new SLAM backend. It visualizes:
- the robot's exported active map (PNG),
- world-frame LiDAR points from /reeman/laser,
- robot pose from /reeman/pose,
- the robot trajectory observed by this application.

Start mapping using START MAPPING in reeman_remote.py first.
"""

from __future__ import annotations

import json
import math
import os
import re
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np
import requests
from PIL import Image

from PySide6 import QtCore, QtWidgets
import pyqtgraph as pg
from pyqtgraph.exporters import ImageExporter

try:
    from reeman_nav import NavMap
except Exception as exc:
    NavMap = None
    NAV_IMPORT_ERROR = str(exc)
else:
    NAV_IMPORT_ERROR = ""


DEFAULT_HOST = "10.7.101.254"
MAP_DIR = Path(__file__).resolve().parent / "maps"