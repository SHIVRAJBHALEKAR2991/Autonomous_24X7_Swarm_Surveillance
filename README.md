<div align="center">

# Autonomous 24×7 Swarm Surveillance

**Multi-drone area surveillance in simulation: coverage, obstacle avoidance, precision landing and automatic battery swap**

![ArduPilot](https://img.shields.io/badge/ArduPilot-SITL-1f6feb)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-f58113)
![Python](https://img.shields.io/badge/Python-3.10+-3776ab)
![MAVLink](https://img.shields.io/badge/MAVLink-2.0-555)

<br/>

<a href="docs/PROPOSAL.md"><img src="https://img.shields.io/badge/📄_READ_THE_FULL_PROPOSAL-24×7_Autonomous_Swarm_Surveillance-d73a49?style=for-the-badge" alt="Read the full proposal" height="40"/></a>

### 👉 [Read the full proposal](docs/PROPOSAL.md) 👈

</div>

---

## Demonstrations

| Swarm grid coverage | Lidar obstacle avoidance | Precision landing + battery swap |
|:---:|:---:|:---:|
| [![Swarm coverage](docs/media/swarm_coverage.gif)](https://drive.google.com/file/d/1LsJAqFZvNaNC_ggUXQv_HLS33xHqzIcM/view?usp=sharing) | [![Obstacle avoidance](docs/media/obstacle_avoidance.gif)](https://drive.google.com/file/d/1hQokfNJrzj8s8PTDzlIp6bmTQcB0Chry/view?usp=sharing) | [![Swap station](docs/media/swap_station.gif)](https://drive.google.com/file/d/1L2fZqcKb8gDhWbCyig6Lszc454Nv0EGf/view?usp=sharing) |
| [▶ Full video](https://drive.google.com/file/d/1LsJAqFZvNaNC_ggUXQv_HLS33xHqzIcM/view?usp=sharing) | [▶ Full video](https://drive.google.com/file/d/1hQokfNJrzj8s8PTDzlIp6bmTQcB0Chry/view?usp=sharing) | [▶ Full video](https://drive.google.com/file/d/1L2fZqcKb8gDhWbCyig6Lszc454Nv0EGf/view?usp=sharing) |

---

## System overview

```mermaid
flowchart LR
    subgraph SIM["Gazebo Harmonic"]
        W["World<br/>runway · fence · forest"]
        D["Iris drones × N<br/>lidar · landing camera · battery tray"]
        ST["Battery swap station<br/>clamps · gates · slide · conveyors"]
    end

    subgraph AP["ArduPilot SITL × N"]
        FC["ArduCopter"]
    end

    subgraph APP["Python applications"]
        GS["grid_server.py<br/>coverage + web UI"]
        GO["grid_server_obs.py<br/>coverage + avoidance"]
        FM["forest_mission.py<br/>obstacle course"]
        PL["precision_landing_demo.py<br/>land · swap · relaunch"]
    end

    D <-->|"JSON FDM<br/>UDP 9002 + 10·i"| FC
    FC <-->|"MAVLink<br/>UDP 14550 + 10·i"| APP
    D -->|"gz-transport<br/>lidar · camera"| APP
    APP -->|"gz-transport<br/>spawn · servo commands"| SIM
    GS --> UI["🌐 Browser dashboard"]
```

---

## Modules

### 1. Grid coverage

<table><tr><td width="55%">

```mermaid
flowchart TD
    A["Geofence<br/>area.txt"] --> B["1 m grid cells"]
    B --> C["N strips<br/>one per drone"]
    C --> D["Snake path"]
    D --> E["Patrol loop"]
    E --> F{"Battery<br/>toggle?"}
    F -- no --> E
    F -- yes --> G["Nearest podium<br/>land · swap · resume"]
    G --> E
```

</td><td>

![Web dashboard](docs/media/fig_web_dashboard.png)
<br/><sub>Live dashboard: zones, visited cells, drone status</sub>

</td></tr></table>

### 2. Lidar obstacle avoidance

<table><tr><td width="55%">

```mermaid
flowchart TD
    A["3D lidar<br/>point cloud"] --> B["72 sectors × 5°<br/>nearest range"]
    B --> C["OBSTACLE_DISTANCE<br/>→ ArduPilot PRX"]
    B --> D["choose_heading()<br/>free bearing nearest goal"]
    D --> E["Intermediate<br/>GUIDED target"]
    E --> F["Goal reached?"]
    F -- no --> A
```

</td><td>

![Lidar point cloud](docs/media/fig_lidar_cloud.png)
<br/><sub>Top-view lidar returns while passing the tree line</sub>

</td></tr></table>

### 3. Precision landing and battery swap

<table><tr><td width="55%">

```mermaid
flowchart TD
    A["GPS approach<br/>heading locked"] --> B["ArUco marker<br/>in view"]
    B --> C["Vision descent<br/>centre + square"]
    C --> D["LAND"]
    D --> E["Gates open → clamps close"]
    E --> F["Push fresh pack<br/>spent pack drops out"]
    F --> G["Release → take off"]
```

</td><td>

![Landing camera](docs/media/fig_landing_cam.png)
<br/><sub>Landing camera view of marker ID 10 after touchdown</sub>

</td></tr></table>

![Swap station](docs/media/fig_swap_station.png)

```mermaid
flowchart LR
    M["Magazine"] -->|"push slide"| T["Drone tray"]
    T -->|"spent pack"| C1["Catch belt"] --> C2["Transfer"] --> C3["Return<br/>⚡ charger"] --> C4["Cross"] --> C5["Lift"] --> M
```

---

## Quick start

```mermaid
flowchart LR
    A["1 · setup_sim.sh N"] --> B["2 · gz sim<br/>world"] --> C["3 · start_mavlink.sh N"] --> D["4 · Python app"] --> E["5 · Browser<br/>localhost:PORT"]
```

```bash
# 1. models + world for N drones
./setup_sim.sh 3

# 2. Gazebo
gz sim -v4 -r ~/ardupilot_gazebo/worlds/iris_runway_temp.sdf

# 3. ArduPilot SITL, one instance per drone
./start_mavlink.sh 3

# 4. application (pick one)
~/venv-ardupilot/bin/python grid_server.py 3 --port 50001        # coverage
~/venv-ardupilot/bin/python grid_server_obs.py 3 --port 50001    # coverage + avoidance
~/venv-ardupilot/bin/python forest_mission.py corners.waypoints 3 --alt 5
```

Battery swap station and precision landing: see [`models/battery_swap_sim/README.md`](models/battery_swap_sim/README.md).

### Port map

| Drone `i` | Gazebo FDM | MAVLink (GCS) | Lidar feed | Lidar topic |
|:---:|:---:|:---:|:---:|:---:|
| 1 | 9002 | 14550 | 5762 | `drone_lidar/scan` |
| 2 | 9012 | 14560 | 5772 | `drone2_lidar/scan` |
| *i* ≥ 2 | 9002 + 10(i−1) | 14550 + 10(i−1) | 5762 + 10(i−1) | `drone{i}_lidar/scan` |

---

## Repository structure

```
swarm/
├── setup_sim.sh               generate N drone models + world
├── start_mavlink.sh           launch N ArduPilot SITL instances
├── grid_server.py             grid coverage + web dashboard
├── grid_server_obs.py         grid coverage + per-drone lidar avoidance
├── forest_mission.py          lidar obstacle-course mission
├── waypoint_follower_obs.py   single drone, waypoints + avoidance
├── lidar_pointcloud_viewer.py live lidar viewer
├── swarm_common/              geo · gazebo · lidar · mavlink helpers
├── models/
│   ├── iris_with_gimbal/      drone with payload tray
│   └── battery_swap_sim/      swap station · conveyors · landing demo
├── docs/
│   ├── PROPOSAL.md            24×7 surveillance proposal
│   └── media/                 figures and previews
└── Videos_Readme/             demo recordings
```

---

## Requirements

| Component | Version |
|---|---|
| Ubuntu | 22.04 / 24.04 |
| Gazebo | Harmonic (gz-sim 8) |
| ArduPilot | ArduCopter SITL + `ardupilot_gazebo` plugin |
| Python packages | `pymavlink`, `flask`, `numpy`, `opencv-contrib-python`, `gz-transport13` bindings |

---

## Roadmap

```mermaid
flowchart LR
    A["✅ Swarm coverage"] --> B["✅ Lidar avoidance"] --> C["✅ Precision landing<br/>+ battery swap"] --> D["🔄 Auto swap trips<br/>to nearest station"] --> E["⏳ Detection<br/>+ alerts"] --> F["⏳ Hardware trials"]
```

---

<p align="left"><b>Developed by Shivraj Aniruddha Bhalekar</b></p>
