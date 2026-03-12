"""
G1 SLAM Backend
- SlamClient (unitree_sdk2py) for slam_operate API
- rclpy for subscribing to /global_map, /dog_odom, /slam_info
- FastAPI + WebSocket for web UI
"""

import sys
import json
import time
import threading
import asyncio
import subprocess
import os
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
import uvicorn

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from slam_client import SlamClient

# ── Config ────────────────────────────────────────────────────────────────────
NETWORK_INTERFACE  = "enp3s0"
ROS_DOMAIN_ID      = 0
DEV_PC_USER        = "unitree"
DEV_PC_IP          = "192.168.123.164"
DEV_PC_TMP_DIR     = "/tmp"          # temp landing spot on Dev PC
LOCAL_MAP_DIR      = Path.home() / "maps"  # ~/maps on laptop

# ── Shared state ─────────────────────────────────────────────────────────────
state = {
    "slam_status": "idle",       # idle | mapping | reloc | navigating
    "slam_info": "",
    "robot_x": 0.0,
    "robot_y": 0.0,
    "robot_yaw": 0.0,
    "map": None,                 # serialized OccupancyGrid for web
    "map_width": 0,
    "map_height": 0,
    "map_resolution": 0.05,
    "map_origin_x": 0.0,
    "map_origin_y": 0.0,
    "last_map_ts": 0,
    "lidar_points": [],
}
ws_clients: list[WebSocket] = []
ws_lock = threading.Lock()

# ── ROS2 Node ─────────────────────────────────────────────────────────────────
class SlamRosNode(Node):
    def __init__(self):
        super().__init__("g1_slam_backend")
        self.create_subscription(OccupancyGrid, "/global_map",                 self._on_map,   10)
        self.create_subscription(Odometry,      "/dog_odom",                   self._on_odom,  10)
        self.create_subscription(String,        "/slam_info",                  self._on_info,  10)
        self.create_subscription(PointCloud2,   "/utlidar/cloud_livox_mid360", self._on_lidar,  5)

    def _on_map(self, msg: OccupancyGrid):
        state["map_width"]    = msg.info.width
        state["map_height"]   = msg.info.height
        state["map_resolution"] = msg.info.resolution
        state["map_origin_x"] = msg.info.origin.position.x
        state["map_origin_y"] = msg.info.origin.position.y
        # Convert to list for JSON (int8 → int)
        state["map"] = list(msg.data)
        state["last_map_ts"] = time.time()
        asyncio.run_coroutine_threadsafe(_broadcast({"type": "map_update"}), loop)

    def _on_odom(self, msg: Odometry):
        state["robot_x"] = msg.pose.pose.position.x
        state["robot_y"] = msg.pose.pose.position.y
        # Convert quaternion to yaw
        q = msg.pose.pose.orientation
        import math
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        state["robot_yaw"] = math.atan2(siny, cosy)
        asyncio.run_coroutine_threadsafe(_broadcast({
            "type": "odom",
            "x": state["robot_x"],
            "y": state["robot_y"],
            "yaw": state["robot_yaw"],
        }), loop)

    def _on_info(self, msg: String):
        state["slam_info"] = msg.data
        # Try to parse status from slam_info JSON
        try:
            info = json.loads(msg.data)
            if "status" in info:
                state["slam_status"] = info["status"]
        except Exception:
            pass
        asyncio.run_coroutine_threadsafe(_broadcast({
            "type": "slam_info",
            "data": msg.data,
        }), loop)

    _last_lidar_ts: float = 0.0

    def _on_lidar(self, msg: PointCloud2):
        now = time.time()
        if now - self._last_lidar_ts < 0.2:   # cap at 5 Hz
            return
        self._last_lidar_ts = now
        try:
            pts_raw = list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))
        except Exception:
            return
        # Downsample to ~400 points for web streaming
        step = max(1, len(pts_raw) // 400)
        pts = [[round(float(p[0]), 3), round(float(p[1]), 3), round(float(p[2]), 3)]
               for p in pts_raw[::step]]
        state["lidar_points"] = pts
        asyncio.run_coroutine_threadsafe(_broadcast({
            "type": "lidar",
            "points": pts,
        }), loop)


def ros_spin():
    rclpy.init(args=None)
    node = SlamRosNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


# ── WebSocket broadcast ───────────────────────────────────────────────────────
async def _broadcast(msg: dict):
    dead = []
    txt = json.dumps(msg)
    with ws_lock:
        clients = list(ws_clients)
    for ws in clients:
        try:
            await ws.send_text(txt)
        except Exception:
            dead.append(ws)
    for ws in dead:
        with ws_lock:
            ws_clients.remove(ws)


# ── FastAPI ───────────────────────────────────────────────────────────────────
app = FastAPI(title="G1 SLAM API")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])

slam: Optional[SlamClient] = None


@app.on_event("startup")
def startup():
    global slam, loop
    loop = asyncio.get_event_loop()

    LOCAL_MAP_DIR.mkdir(parents=True, exist_ok=True)

    # Init SDK2 DDS
    ChannelFactoryInitialize(0, NETWORK_INTERFACE)
    slam = SlamClient()
    slam.SetTimeout(10.0)
    slam.Init()

    # Start ROS2 in background thread
    t = threading.Thread(target=ros_spin, daemon=True)
    t.start()


# ── SCP helpers ───────────────────────────────────────────────────────────────

def _scp_from_devpc(remote_path: str, local_path: Path) -> bool:
    """Download a file from the Dev PC to laptop. Returns True on success."""
    result = subprocess.run(
        ["scp", "-o", "StrictHostKeyChecking=no",
         f"{DEV_PC_USER}@{DEV_PC_IP}:{remote_path}", str(local_path)],
        capture_output=True, timeout=30,
    )
    return result.returncode == 0


def _scp_to_devpc(local_path: Path, remote_path: str) -> bool:
    """Upload a file from laptop to the Dev PC. Returns True on success."""
    result = subprocess.run(
        ["scp", "-o", "StrictHostKeyChecking=no",
         str(local_path), f"{DEV_PC_USER}@{DEV_PC_IP}:{remote_path}"],
        capture_output=True, timeout=30,
    )
    return result.returncode == 0


# ── SLAM control endpoints ────────────────────────────────────────────────────

@app.post("/slam/start_mapping")
def start_mapping(slam_type: str = "indoor"):
    code = slam.StartMapping(slam_type)
    if code == 0:
        state["slam_status"] = "mapping"
    return {"code": code, "ok": code == 0}


@app.post("/slam/stop_mapping")
def stop_mapping(filename: str = "map"):
    remote_path = f"{DEV_PC_TMP_DIR}/{filename}.pcd"
    local_path  = LOCAL_MAP_DIR / f"{filename}.pcd"
    code = slam.StopMapping(remote_path)
    if code != 0:
        return {"code": code, "ok": False, "slam_stopped": False, "message": "SLAM stop failed"}
    state["slam_status"] = "idle"
    ok_scp = _scp_from_devpc(remote_path, local_path)
    return {"code": code, "ok": True, "slam_stopped": True, "scp_ok": ok_scp,
            "local": str(local_path),
            "message": "" if ok_scp else "SLAM stopped but SCP failed — map is at /tmp on Dev PC"}


@app.post("/slam/start_reloc")
def start_reloc(filename: str = "map"):
    local_path  = LOCAL_MAP_DIR / f"{filename}.pcd"
    remote_path = f"{DEV_PC_TMP_DIR}/{filename}.pcd"
    if not local_path.exists():
        return {"code": -1, "ok": False, "message": f"Map not found: {local_path}"}
    ok_scp = _scp_to_devpc(local_path, remote_path)
    if not ok_scp:
        return {"code": -1, "ok": False, "message": "SCP to Dev PC failed"}
    code = slam.StartReloc(remote_path)
    if code == 0:
        state["slam_status"] = "reloc"
    return {"code": code, "ok": code == 0}


@app.get("/maps")
def list_maps():
    maps = sorted(LOCAL_MAP_DIR.glob("*.pcd"), key=os.path.getmtime, reverse=True)
    return {"maps": [p.name for p in maps]}


@app.post("/slam/init_pose")
def init_pose(x: float = 0.0, y: float = 0.0, yaw: float = 0.0):
    code = slam.InitPose(x, y, yaw)
    return {"code": code, "ok": code == 0}


@app.post("/slam/nav_to_pose")
def nav_to_pose(x: float, y: float, yaw: float = 0.0):
    code = slam.NavToPose(x, y, yaw)
    if code == 0:
        state["slam_status"] = "navigating"
    return {"code": code, "ok": code == 0}


@app.post("/slam/pause_nav")
def pause_nav():
    code = slam.PauseNav()
    return {"code": code, "ok": code == 0}


@app.post("/slam/resume_nav")
def resume_nav():
    code = slam.ResumeNav()
    return {"code": code, "ok": code == 0}


@app.post("/slam/close")
def close_slam():
    code = slam.Close()
    if code == 0:
        state["slam_status"] = "idle"
    return {"code": code, "ok": code == 0}


# ── State & Map endpoints ─────────────────────────────────────────────────────

@app.get("/state")
def get_state():
    return {
        "slam_status": state["slam_status"],
        "slam_info": state["slam_info"],
        "robot_x": state["robot_x"],
        "robot_y": state["robot_y"],
        "robot_yaw": state["robot_yaw"],
        "map_width": state["map_width"],
        "map_height": state["map_height"],
        "map_resolution": state["map_resolution"],
        "map_origin_x": state["map_origin_x"],
        "map_origin_y": state["map_origin_y"],
        "has_map": state["map"] is not None,
        "last_map_ts": state["last_map_ts"],
    }


@app.get("/map")
def get_map():
    """Returns full OccupancyGrid data as JSON."""
    if state["map"] is None:
        return {"ok": False, "message": "No map yet"}
    return {
        "ok": True,
        "width": state["map_width"],
        "height": state["map_height"],
        "resolution": state["map_resolution"],
        "origin_x": state["map_origin_x"],
        "origin_y": state["map_origin_y"],
        "data": state["map"],
    }


# ── WebSocket ─────────────────────────────────────────────────────────────────

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    with ws_lock:
        ws_clients.append(ws)
    # Send current state immediately on connect
    await ws.send_text(json.dumps({"type": "state", **{k: v for k, v in state.items() if k != "map"}}))
    try:
        while True:
            await ws.receive_text()  # keep alive / handle pings
    except WebSocketDisconnect:
        with ws_lock:
            if ws in ws_clients:
                ws_clients.remove(ws)


if __name__ == "__main__":
    uvicorn.run("backend:app", host="0.0.0.0", port=8000, reload=False)
