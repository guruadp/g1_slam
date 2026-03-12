"""
Unitree G1 SLAM Client
Modeled on LocoClient / g1_loco_client.py pattern.

Usage:
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    ChannelFactoryInitialize(0, "enp3s0")

    client = SlamClient()
    client.SetTimeout(10.0)
    client.Init()

    code = client.StartMapping()
    code = client.StopMapping("/home/unitree/maps/my_map.pcd")
"""

import json
from unitree_sdk2py.rpc.client import Client
from slam_api import (
    SLAM_SERVICE_NAME, SLAM_API_VERSION,
    SLAM_API_ID_START_MAPPING, SLAM_API_ID_STOP_MAPPING,
    SLAM_API_ID_START_RELOC, SLAM_API_ID_INIT_POSE,
    SLAM_API_ID_NAV_TO_POSE, SLAM_API_ID_NAV_PAUSE,
    SLAM_API_ID_NAV_RESUME, SLAM_API_ID_CLOSE,
)


class SlamClient(Client):
    def __init__(self):
        super().__init__(SLAM_SERVICE_NAME, False)

    def Init(self):
        self._SetApiVerson(SLAM_API_VERSION)
        self._RegistApi(SLAM_API_ID_START_MAPPING, 0)
        self._RegistApi(SLAM_API_ID_STOP_MAPPING,  0)
        self._RegistApi(SLAM_API_ID_START_RELOC,   0)
        self._RegistApi(SLAM_API_ID_INIT_POSE,     0)
        self._RegistApi(SLAM_API_ID_NAV_TO_POSE,   0)
        self._RegistApi(SLAM_API_ID_NAV_PAUSE,     0)
        self._RegistApi(SLAM_API_ID_NAV_RESUME,    0)
        self._RegistApi(SLAM_API_ID_CLOSE,         0)

    # ── Mapping ──────────────────────────────────────────────────────────

    def StartMapping(self, slam_type: str = "indoor") -> int:
        """Start SLAM mapping. API 1801."""
        p = {"slam_type": slam_type}
        code, data = self._Call(SLAM_API_ID_START_MAPPING, json.dumps(p))
        return code

    def StopMapping(self, address: str) -> int:
        """Stop mapping and save .pcd to address. API 1802."""
        p = {"address": address}
        code, data = self._Call(SLAM_API_ID_STOP_MAPPING, json.dumps(p))
        return code

    # ── Localization ─────────────────────────────────────────────────────

    def StartReloc(self, address: str) -> int:
        """Load saved map and start relocalization. API 1803."""
        p = {"address": address}
        code, data = self._Call(SLAM_API_ID_START_RELOC, json.dumps(p))
        return code

    def InitPose(self, x: float, y: float, yaw: float) -> int:
        """Set initial pose for relocalization. API 1804."""
        p = {"x": x, "y": y, "yaw": yaw}
        code, data = self._Call(SLAM_API_ID_INIT_POSE, json.dumps(p))
        return code

    # ── Navigation ───────────────────────────────────────────────────────

    def NavToPose(self, x: float, y: float, yaw: float) -> int:
        """Navigate to pose. API 1102."""
        p = {"x": x, "y": y, "yaw": yaw}
        code, data = self._Call(SLAM_API_ID_NAV_TO_POSE, json.dumps(p))
        return code

    def PauseNav(self) -> int:
        """Pause navigation. API 1201."""
        code, data = self._Call(SLAM_API_ID_NAV_PAUSE, "{}")
        return code

    def ResumeNav(self) -> int:
        """Resume navigation. API 1202."""
        code, data = self._Call(SLAM_API_ID_NAV_RESUME, "{}")
        return code

    # ── General ──────────────────────────────────────────────────────────

    def Close(self) -> int:
        """Close SLAM system. API 1901."""
        code, data = self._Call(SLAM_API_ID_CLOSE, "{}")
        return code
