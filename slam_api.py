"""
Unitree G1 SLAM API constants
Service: slam_operate (version 1.0.0.1)
"""

SLAM_SERVICE_NAME = "slam_operate"
SLAM_API_VERSION = "1.0.0.1"

# --- Mapping ---
SLAM_API_ID_START_MAPPING   = 1801  # param: {"slam_type": "indoor"}
SLAM_API_ID_STOP_MAPPING    = 1802  # param: {"address": "/home/unitree/maps/xxx.pcd"}

# --- Localization / Relocalization ---
SLAM_API_ID_START_RELOC     = 1803  # param: {"address": "/home/unitree/maps/xxx.pcd"}
SLAM_API_ID_INIT_POSE       = 1804  # param: {"x": 0.0, "y": 0.0, "yaw": 0.0}

# --- Navigation ---
SLAM_API_ID_NAV_TO_POSE     = 1102  # param: {"x": 2.0, "y": 1.5, "yaw": 0.0}
SLAM_API_ID_NAV_PAUSE       = 1201  # param: {}
SLAM_API_ID_NAV_RESUME      = 1202  # param: {}

# --- General ---
SLAM_API_ID_CLOSE           = 1901  # param: {}

# Error codes
SLAM_ERR_OK = 0
