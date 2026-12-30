"""TRON2 head and wrist camera calibration utilities.

Importing this package is hardware-free. Live acquisition is only started by
the corresponding explicit command-line action.
"""

import os

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")
os.environ.setdefault("OPENCV_OPENCL_RUNTIME", "disabled")

__version__ = "0.1.0"
