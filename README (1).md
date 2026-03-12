# G1 SLAM Control System

Full SLAM navigation stack for the Unitree G1 EDU robot using the built-in
`slam_operate` API — no FAST-LIO required.

---

## Network Layout

| Device | IP | Role |
|---|---|---|
| Dev PC (Orin) | 192.168.123.164 | Runs Unitree SLAM service |
| Motion PC | 192.168.123.161 | Robot motion controller |
| LiDAR (MID-360) | 192.168.123.120 | Point cloud source |
| Your Laptop | 192.168.123.99 | Runs this project |

---

## Architecture

```
Dev PC (Orin @ 192.168.123.164)
  └── Unitree SLAM service
        ├── /api/slam_operate/request|response   ← DDS (commands)
        ├── /global_map   nav_msgs/OccupancyGrid ← 2D map
        ├── /dog_odom     nav_msgs/Odometry      ← robot pose
        └── /slam_info    std_msgs/String        ← SLAM status

Laptop (192.168.123.99)
  └── backend.py
        ├── SlamClient (unitree_sdk2py) → sends commands via DDS
        └── rclpy node                 → subscribes map/odom/info
  └── index.html  →  browser UI on http://localhost:8000
```

---

## Dev PC Setup (Orin @ 192.168.123.164)

SSH in first: `ssh unitree@192.168.123.164`

### 1. Verify SLAM service is running

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep slam
```

You should see `/api/slam_operate/request`, `/api/slam_operate/response`,
`/global_map`, `/slam_info`, etc.

If the SLAM service is not running, start it:

```bash
# Check what launch files are available
find ~/ws_slam -name "*.launch.py" 2>/dev/null
# Typical start command (adjust path if needed):
source ~/ws_slam/install/setup.bash
ros2 launch unitree_slam slam.launch.py
```

### 2. Create maps directory

```bash
mkdir -p /home/unitree/maps
```

### 3. Verify LiDAR is publishing

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /utlidar/cloud_livox_mid360 --once --no-arr
```

---

## Laptop Setup (Ubuntu 22.04 + ROS2 Humble)

### 1. Install ROS2 Humble (if not already done)

```bash
sudo apt update && sudo apt install ros-humble-desktop -y
sudo apt install ros-humble-rmw-cyclonedds-cpp -y
```

### 2. Configure DDS for Unitree network

Add to `~/.bashrc`:

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
  <NetworkInterface name="enp3s0" priority="default" multicast="default"/>
</Interfaces></General><Discovery><Peers>
  <Peer address="192.168.123.164"/>
</Peers></Discovery></Domain></CycloneDDS>'
```

Then reload: `source ~/.bashrc`

> **Note:** Replace `enp3s0` with your actual ethernet interface.
> Check with: `ip link show` — look for the interface connected to 192.168.123.x

Verify it works:
```bash
ros2 topic list | grep slam   # should show /global_map, /dog_odom, etc.
```

### 3. Install Python dependencies

```bash
# unitree_sdk2py (already on your laptop at this path)
pip install -e /home/guruadp/unitree_sdk2_python --break-system-packages

# Web server
pip install -r requirements.txt --break-system-packages
```

### 4. Copy project to laptop

```bash
mkdir -p ~/slam_project
# Copy all files from this download into ~/slam_project/
cp slam_api.py slam_client.py backend.py index.html ~/slam_project/
```

---

## Running

### Terminal 1 — Start the backend

```bash
source ~/.bashrc   # loads ROS2 + DDS env vars
cd ~/slam_project
python3 backend.py
```

You should see:
```
INFO:     Started server process
INFO:     Uvicorn running on http://0.0.0.0:8000
```

### Terminal 2 — Open the UI

```bash
xdg-open ~/slam_project/index.html
```

Or manually open `index.html` in your browser (Chrome/Firefox).

The API docs are also available at: **http://localhost:8000/docs**

---

## Usage Workflow

### Step 1 — Build a map

1. Make sure the robot is standing and LiDAR is spinning
2. In the UI, click **Start Mapping**
3. Drive the robot around the area using the hand controller
4. Watch the map build live in the UI
5. Enter a filename (e.g. `lab_floor1`) and click **Stop & Save Map**
   - Saved to `/home/unitree/maps/lab_floor1.pcd` on the Dev PC

### Step 2 — Localize in a saved map

1. Enter the map filename and click **Load Map & Relocalize**
2. If the robot's estimated position looks wrong on the map:
   - Enter the approximate X/Y/Yaw and click **Set Init Pose**
   - The robot will refine from there

### Step 3 — Navigate

**Click-to-navigate (easiest):**
1. Click **NAV MODE** button on the map toolbar
2. Click anywhere on the map to place a waypoint
3. Coordinates auto-fill in the right panel
4. Click **Navigate** to send the robot

**Manual coordinate entry:**
1. Type X, Y, Yaw directly in the Navigate panel
2. Click **Navigate**

**During navigation:**
- Click **Pause** to stop the robot temporarily
- Click **Resume** to continue
- Click a new point on the map to send a new destination

### Step 4 — Shut down

Click **Close SLAM** when done. This cleanly shuts down the SLAM service.

---

## SLAM API Reference

All commands go to `/api/slam_operate/request` on the Dev PC via DDS.

| API ID | Function | Parameters |
|---|---|---|
| 1801 | Start mapping | `{"slam_type": "indoor"}` |
| 1802 | Stop & save map | `{"address": "/home/unitree/maps/name.pcd"}` |
| 1803 | Load map + relocalize | `{"address": "/home/unitree/maps/name.pcd"}` |
| 1804 | Set initial pose | `{"x": 0.0, "y": 0.0, "yaw": 0.0}` (yaw in radians) |
| 1102 | Navigate to pose | `{"x": 2.0, "y": 1.5, "yaw": 0.0}` (yaw in radians) |
| 1201 | Pause navigation | `{}` |
| 1202 | Resume navigation | `{}` |
| 1901 | Close SLAM | `{}` |

---

## HTTP API Endpoints

| Method | Endpoint | Description |
|---|---|---|
| POST | /slam/start_mapping | Start SLAM mapping |
| POST | /slam/stop_mapping?filename=X | Save map as X.pcd |
| POST | /slam/start_reloc?filename=X | Load X.pcd and relocalize |
| POST | /slam/init_pose?x=&y=&yaw= | Set initial pose (yaw radians) |
| POST | /slam/nav_to_pose?x=&y=&yaw= | Navigate to pose (yaw radians) |
| POST | /slam/pause_nav | Pause navigation |
| POST | /slam/resume_nav | Resume navigation |
| POST | /slam/close | Close SLAM system |
| GET | /state | Robot state + map metadata |
| GET | /map | Full OccupancyGrid data (JSON) |
| WS | /ws | Live updates (odom, map, slam_info) |

---

## Project Files

```
slam_project/
├── slam_api.py       — SLAM API ID constants
├── slam_client.py    — SlamClient class (unitree_sdk2py DDS)
├── backend.py        — FastAPI server (control + ROS2 bridge)
├── index.html        — Web UI (map, navigation, telemetry)
├── requirements.txt  — Python dependencies
└── README.md         — This file
```

---

## Troubleshooting

**`ModuleNotFoundError: No module named 'slam_client'`**
→ Run `python3 backend.py` from inside `~/slam_project/`, not from `~`.

**`ros2 topic list` shows nothing on laptop**
→ Check DDS env vars are set: `echo $RMW_IMPLEMENTATION`
→ Check ethernet interface name: `ip link show`
→ Ping the Orin: `ping 192.168.123.164`

**SlamClient commands return non-zero code**
→ Check SLAM service is running on the Orin (see Dev PC Setup above)
→ Try `ros2 topic echo /slam_info --once` to see current SLAM state

**Map not appearing in UI**
→ Check `/global_map` is publishing: `ros2 topic hz /global_map`
→ The map only publishes after `StartMapping` is called

**Robot not moving after NavToPose**
→ Must call `StartReloc` first (load a map) before navigation works
→ Mapping mode does not support navigation
