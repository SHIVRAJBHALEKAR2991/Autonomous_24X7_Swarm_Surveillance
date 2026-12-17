# Autonomous 24×7 Swarm Surveillance: Proposal

> A drone swarm keeps a fenced area under watch around the clock. Each drone patrols its own sector. When its battery runs low, the drone flies to the **nearest swap station**, lands, gets a fresh battery automatically, takes off and **resumes its sector where it left off**. No human is needed at any point.

---

## 1. The idea at a glance

```mermaid
flowchart TD
    A["🗺️ Geofenced area"] --> B["▦ Split into sectors"]
    B --> C["🚁 One drone per sector<br/>snake-pattern patrol"]
    C --> D{"🔋 Battery low?"}
    D -- no --> C
    D -- yes --> E["📍 Save resume point<br/>fly to nearest swap station"]
    E --> F["🎯 Precision landing"]
    F --> G["⚙️ Automatic battery swap<br/>~1 min"]
    G --> H["🛫 Take off<br/>back to resume point"]
    H --> C
```

---

## 2. System architecture

```mermaid
flowchart TB
    subgraph GCS["🖥️ Ground Control Station"]
        UI["Web dashboard<br/>map · cells · drone status"]
        FM["Fleet manager<br/>sectors · battery monitor ·<br/>station assignment"]
        AL["Alert & video console"]
    end

    subgraph AIR["🚁 Drone × N"]
        FC["Flight controller<br/>ArduPilot"]
        CC["Companion computer"]
        LI["360° lidar"]
        SC["Surveillance camera<br/>EO / thermal"]
        LC["Landing camera<br/>downward"]
        TR["Battery tray<br/>+ servo gates"]
    end

    subgraph DOCK["🔋 Swap Station × M"]
        PAD["Landing pad<br/>+ ArUco marker"]
        CL["Centering clamps"]
        MG["Magazine + push slide"]
        CV["Return conveyor<br/>+ charging tunnel"]
    end

    FM <-->|"MAVLink"| FC
    UI --- FM
    CC <-->|"MAVLink"| FC
    LI --> CC
    LC --> CC
    SC --> CC
    CC -->|"events + video"| AL
    FM <-->|"swap request / done"| DOCK
    LC -.->|"sees"| PAD
    MG --> TR
    TR --> CV
    CV --> MG
```

---

## 3. Area coverage

```mermaid
flowchart LR
    F["Geofence polygon<br/>area.txt"] --> G["1 m × 1 m grid cells<br/>inside polygon"]
    G --> S["Split into N strips<br/>by longitude"]
    S --> P["Snake path<br/>per strip"]
    P --> L["Loop forever<br/>cell → cell"]
```

```
   +------------------+------------------+------------------+------------------+
   |    Sector 1      |    Sector 2      |    Sector 3      |    Sector 4      |
   |    drone A       |    drone B       |    drone C       |    drone D       |
   |                  |                  |                  |                  |
   |  <--<--<--<--+   |  <--<--<--<--+   |  <--<--<--<--+   |  <--<--<--<--+   |
   |  +-->-->-->--^   |  +-->-->-->--^   |  +-->-->-->--^   |  +-->-->-->--^   |
   |  ^--<--<--<--+   |  ^--<--<--<--+   |  ^--<--<--<--+   |  ^--<--<--<--+   |
   |  S-->-->-->--^   |  S-->-->-->--^   |  S-->-->-->--^   |  S-->-->-->--^   |
   +------------------+------------------+------------------+------------------+
                 [ 🔋 Swap station 1 ]                 [ 🔋 Swap station 2 ]
              drones A, B swap here               drones C, D swap here
```

---

## 4. Drone life cycle

```mermaid
stateDiagram-v2
    [*] --> TakeOff: mission start
    TakeOff --> Transit
    Transit --> Patrol: at sector / resume point
    Patrol --> ToStation: battery low, resume point saved
    ToStation --> Approach: GPS → over nearest free pad
    Approach --> VisionDescent: marker in view
    VisionDescent --> Approach: marker lost
    VisionDescent --> Landed: centred + square
    Landed --> Swap
    Swap --> TakeOff: fresh pack, clamps open

    Patrol --> Avoid: obstacle on lidar
    Avoid --> Patrol: path clear
    Patrol --> Emergency: link loss / fault
    Emergency --> [*]: RTL or land
```

---

## 5. Battery swap trip

```mermaid
sequenceDiagram
    autonumber
    participant A as Drone A (Sector 1)
    participant FM as Fleet manager
    participant S as Nearest swap station

    A->>FM: battery 30 %, at cell 112
    FM->>FM: pick nearest free station
    FM->>S: book the pad
    FM->>A: go to station
    A->>S: precision landing
    S->>S: gates · clamps · push · release
    S->>FM: swap done
    FM->>A: take off, resume at cell 112
    A->>FM: back on Sector 1, patrolling
```

**One drone, one sector (example timing):**

```mermaid
gantt
    title Sector 1: patrol and swap trips
    dateFormat HH:mm
    axisFormat %H:%M

    section Drone A
    Patrol                  :active, a1, 00:00, 00:16
    To station              :a2, 00:16, 00:18
    Land + swap + take-off  :crit, a3, 00:18, 00:21
    Back to resume point    :a4, 00:21, 00:23
    Patrol                  :active, a5, 00:23, 00:39
    To station              :a6, 00:39, 00:41
    Land + swap + take-off  :crit, a7, 00:41, 00:44
    Back to resume point    :a8, 00:44, 00:46
    Patrol                  :active, a9, 00:46, 01:02
```

| Keep the trip short | How |
|---|---|
| Stations close to every sector | place stations along the sector boundaries |
| No waiting at the pad | fleet manager staggers the swap trips |
| Fast turnaround | swap ≈ 1 min instead of a 60 min charge |

---

## 6. Precision landing

```mermaid
flowchart TD
    A["Fly to the marker's GPS position<br/>heading locked to the pad"] --> B["Descend to 1.5 m"]
    B --> C{"ArUco marker<br/>in view?"}
    C -->|"lost for 4 s"| D["Climb back,<br/>hold over GPS point"] --> C
    C -- yes --> E["Pixel offset → metres<br/>marker size = range<br/>attitude removes tilt"]
    E --> F["Blend vision fix<br/>with GPS prior"]
    F --> G["Correct heading from<br/>marker rotation"]
    G --> H{"Centred and<br/>square?"}
    H -- no --> E
    H -- yes --> I["Step down"]
    I --> J{"≤ 12 cm<br/>≤ 2 cm off · ≤ 2°?"}
    J -- no --> E
    J -- yes --> K["LAND<br/>heading held"]
    K --> L["Clamps lock<br/>the landing legs"]
```

| Stage | Sensor | Accuracy target |
|---|---|---|
| Return to base | GPS | ~1–3 m |
| Vision descent | Downward camera + ArUco | ~2 cm, ~2° |
| Final alignment | Station clamps | mechanical centring |

---

## 7. Automatic battery swap

```mermaid
flowchart LR
    A["Drone landed<br/>+ disarmed"] --> B["Tray gates<br/>open"]
    B --> C["Clamps<br/>close"]
    C --> D["Push slide drives<br/>fresh pack in"]
    D --> E{"Spent pack on<br/>catch belt?"}
    E -- no --> D
    E -- yes --> F["Slide<br/>retracts"]
    F --> G["Clamps<br/>release"]
    G --> H["Gates<br/>close"]
    H --> I["✅ Ready<br/>to fly"]
```

**Battery loop inside the station:**

```mermaid
flowchart LR
    M["📦 Magazine<br/>4 charged packs"] -->|push slide| T["🚁 Drone tray"]
    T -->|spent pack drops| C1["Catch belt"]
    C1 --> C2["Transfer belt"]
    C2 --> C3["Return belt<br/>⚡ charging tunnel"]
    C3 -->|stop pin releases| C4["Cross belt"]
    C4 --> C5["Lift<br/>16° incline"]
    C5 --> M
```

---

## 8. Obstacle avoidance (on every drone)

```mermaid
flowchart LR
    L["360° lidar<br/>point cloud"] --> S["72 sectors × 5°<br/>nearest range"]
    S --> P["OBSTACLE_DISTANCE<br/>→ ArduPilot proximity"]
    S --> H["choose_heading()<br/>closest free bearing<br/>to the goal"]
    H --> T["Intermediate<br/>GUIDED target"]
    T --> FC["Flight controller"]
```

---

## 9. Surveillance data flow *(proposed)*

```mermaid
flowchart LR
    CAM["EO / thermal<br/>camera"] --> DET["On-board detection<br/>person · vehicle · fire"]
    DET -->|"geo-tagged event"| GCS["Ground station"]
    CAM -.->|"live video on demand"| GCS
    GCS --> OP["👤 Operator alert"]
    OP -->|"investigate"| FM["Fleet manager"]
    FM -->|"nearest drone<br/>orbits the event"| CAM
```

---

## 10. Failure handling

```mermaid
flowchart TD
    E{"Event"} --> L["Link lost"] --> L1["RTL to the<br/>nearest station"]
    E --> B["Battery critical"] --> B1["Land at nearest<br/>free pad / safe spot"]
    E --> M["Marker not found"] --> M1["Climb · retry ×3"] --> M2["GPS landing<br/>+ clamp centring"]
    E --> S["Station busy / fault"] --> S1["Divert to the<br/>next nearest station"]
    E --> W["Weather limit"] --> W1["Recall the fleet<br/>· hold at stations"]
```

---

## 11. Fleet sizing

```
  T_trip    = T_to_station + T_land + T_swap + T_takeoff + T_back
  T_cycle   = T_patrol + T_trip
  drones    = sectors                                  (one drone per sector)
  coverage  = T_patrol / T_cycle                       (share of time a sector is patrolled)
  swaps/h   = drones × 60 / T_cycle
  stations  ≥ swaps/h × T_station_busy / 60            (+1 for redundancy)
  packs     = drones + ceil( swaps/h × T_charge / 60 ) + buffer
```

**Example** (4 sectors, 20 min usable flight, station 2 min away):

| | ⚡ Charge on the pad | 🔋 Swap the battery |
|---|---|---|
| Time on the ground per cycle | ~60 min | **~3 min** |
| Time away from the sector | ~65 min | **~7 min** |
| Sector coverage | ~20 % | **~70 %** |
| Drones / stations | 4 / 4 | **4 / 2** |

```mermaid
pie showData
    title Where one 23-min drone cycle goes (example)
    "Patrol" : 16
    "To / from station" : 4
    "Land + swap + take-off" : 3
```

---

## 12. Status and roadmap

```mermaid
flowchart LR
    subgraph P1["✅ Phase 1: Simulation building blocks"]
        a1["Multi-drone SITL fleet"]
        a2["Grid coverage web UI"]
        a3["Lidar obstacle avoidance"]
        a4["Swap station model"]
        a5["Precision landing<br/>+ swap + re-launch"]
    end
    subgraph P2["🔄 Phase 2: Integration"]
        b1["Battery-triggered<br/>return to nearest station"]
        b2["Stations inside<br/>the patrol world"]
        b3["Resume from<br/>saved cell"]
    end
    subgraph P3["⏳ Phase 3: Surveillance"]
        c1["On-board detection"]
        c2["Alerts + video"]
        c3["Night / thermal"]
    end
    subgraph P4["⏳ Phase 4: Hardware"]
        d1["Station prototype"]
        d2["Field trials"]
        d3["24 h endurance run"]
    end
    P1 --> P2 --> P3 --> P4
```

| Component | State | Where |
|---|---|---|
| N-drone SITL fleet | ✅ sim | `setup_sim.sh`, `start_mavlink.sh` |
| Sector split + snake patrol + web UI | ✅ sim | `grid_server.py` |
| Per-drone lidar avoidance | ✅ sim | `grid_server_obs.py`, `forest_mission.py`, `swarm_common/lidar.py` |
| Swap station (clamps, gates, slide, conveyors) | ✅ sim | `models/battery_swap_sim/` |
| Precision landing → swap → take-off | ✅ sim | `models/battery_swap_sim/scripts/precision_landing_demo.py` |
| Battery-triggered trip to nearest station | 🔄 manual toggle today | `grid_server.py` → `/toggle_battery` |
| Detection, alerts, thermal | ⏳ planned | — |

---

## 13. Repository map

```
swarm/
├── setup_sim.sh              N drones → Gazebo world + models
├── start_mavlink.sh          N ArduPilot SITL instances
├── grid_server.py            sector split · patrol · web dashboard
├── grid_server_obs.py        same + per-drone lidar avoidance
├── forest_mission.py         obstacle-course mission
├── waypoint_follower_obs.py  single-drone waypoints + avoidance
├── swarm_common/             geo · gazebo · lidar · mavlink helpers
├── assets/aruco_markers/     fence podium markers
└── models/
    ├── iris_with_gimbal/     drone + payload tray
    └── battery_swap_sim/     swap station · conveyors · landing demo
```

---

## 14. Try it in simulation

| Demo | Commands |
|---|---|
| Patrol fleet | `./setup_sim.sh 3` → `gz sim -v4 -r ~/ardupilot_gazebo/worlds/iris_runway_temp.sdf` → `./start_mavlink.sh 3` → `python grid_server.py 3 --port 50001` |
| Patrol + avoidance | same, but `python grid_server_obs.py 3 --port 50001` |
| Land · swap · re-launch | see [`models/battery_swap_sim/README.md`](../models/battery_swap_sim/README.md), then `python scripts/precision_landing_demo.py` |

> Use the Python environment that has `pymavlink`, `flask`, `opencv` and the `gz.transport13` bindings.
