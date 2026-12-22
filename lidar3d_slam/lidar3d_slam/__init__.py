"""Modular 3-D lidar SLAM: front end (preprocess, odometry, deskew, matcher, local map) + pose-graph back end."""

from . import backend, frontend
from .pipeline import SlamPipeline
from .registry import available, build, register
