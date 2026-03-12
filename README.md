# G1 SLAM Control — Setup & Usage

## Architecture

```
Unitree G1 Dev PC (Orin @ 192.168.123.164)
  └── Unitree SLAM service (slam_operate)
        ├── /api/slam_operate/request|response  (DDS)
        ├── /global_map  (nav_msgs/OccupancyGrid)
        ├── /dog_odom    (nav_msgs/Odometry)
        └── /slam_info   (std_msgs/String)

Your Laptop (192.168.123.99)
  └── backend.py
        ├── SlamClient  (unitree_sdk2py DDS — sends commands)
        └── rclpy node  (subscribes map/odom/info via ROS2 DDS)
  └── index.html  (browser UI)
```

## Prerequisites

1. **ROS2 Humble** sourced on laptop
2. **unitree_sdk2py** installed:
   ```bash
   pip install -e /home/guruadp/unitree_sdk2_python --break-system-packages
   ```
3. **FastAPI + uvicorn**:
   ```bash
   pip install fastapi uvicorn websockets --break-system-packages
   ```
4. **DDS configured** in `~/.bashrc`:
   ```bash
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export ROS_DOMAIN_ID=0
   export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
     <NetworkInterface name="enp3s0" priority="default" multicast="default"/>
   </Interfaces></General><Discovery><Peers>
     <Peer address="192.168.123.164"/>
   </Peers></Discovery></Domain></CycloneDDS>'
   ```

## Running

### Terminal 1 — Start Backend
```bash
source /opt/ros/humble/setup.bash
cd ~/slam_project
python3 backend.py
```

### Terminal 2 — Open UI
```bash
# Just open index.html in browser
xdg-open index.html
# or navigate to: file:///path/to/slam_project/index.html
```
Backend API also available at: http://localhost:8000/docs

---

## Workflow

### 1. Build a Map
1. Click **Start Mapping** — robot enters mapping mode
2. Walk the robot around the area using the controller
3. Enter a filename (e.g. `lab_map`) and click **Stop & Save Map**
4. Map saved to `/home/unitree/maps/lab_map.pcd` on the Dev PC

### 2. Localize in Saved Map
1. Enter map filename and click **Load Map & Relocalize**
2. If pose estimate is wrong, set X/Y/Yaw and click **Set Init Pose**

### 3. Navigate
- **Click-to-navigate**: Enable **NAV MODE** on the map, click a point
  - Coordinates auto-fill in the Navigate panel
  - Click **Navigate** to send the command
- **Manual entry**: Type X/Y/Yaw directly and click **Navigate**
- Use **Pause** / **Resume** during navigation

---

## SLAM API Reference

| Endpoint | API ID | Description |
|---|---|---|
| POST /slam/start_mapping | 1801 | Start SLAM mapping |
| POST /slam/stop_mapping?filename=X | 1802 | Save map to .pcd |
| POST /slam/start_reloc?filename=X | 1803 | Load map, start reloc |
| POST /slam/init_pose?x=&y=&yaw= | 1804 | Set initial pose (rad) |
| POST /slam/nav_to_pose?x=&y=&yaw= | 1102 | Navigate to pose (rad) |
| POST /slam/pause_nav | 1201 | Pause navigation |
| POST /slam/resume_nav | 1202 | Resume navigation |
| POST /slam/close | 1901 | Close SLAM |
| GET /state | — | Current robot state |
| GET /map | — | Full OccupancyGrid data |
| WS /ws | — | Live updates |

## Files

```
slam_project/
├── slam_api.py       — API ID constants
├── slam_client.py    — SlamClient class (unitree_sdk2py)
├── backend.py        — FastAPI server
├── index.html        — Web UI
└── README.md
```
