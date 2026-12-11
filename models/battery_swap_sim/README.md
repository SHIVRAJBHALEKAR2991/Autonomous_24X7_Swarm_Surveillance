# Battery swap station with return conveyor (Gazebo Harmonic, ArduPilot)

## What's inside

```
models/
  iris_with_gimbal/       your drone + payload tray + 2 servo gates (replaces your existing model.sdf)
  battery_swap_station/   deck, gravity magazine (4 packs), push slide, 2 centering clamps,
                          charging tunnel with a servo stop pin
  station_conveyors/      5-belt return loop (static model, one TrackController per belt)
  swap_battery/           dummy pack, 90 x 130 x 35 mm, 0.25 kg
worlds/battery_swap.sdf   all of the above + drone landed on the pad + 5 packs (1 in tray, 4 in magazine)
scripts/
  start_conveyors.sh      run the belts (default 0.15 m/s)
  swap_battery.sh         one full swap
  release_from_charger.sh lift the stop pin and let one charged pack go back to the magazine
glb/                      the same geometry as .glb (Y-up), for Blender / web viewers
viewer/                   3D viewer with the swap and return loop animated
tools/build.py            generator: every SDF and GLB comes from the dimensions in this one file
```

## Run

```bash
export GZ_SIM_RESOURCE_PATH=$PWD/models:$HOME/ardupilot_gazebo/models:$GZ_SIM_RESOURCE_PATH
gz sim -v4 -r worlds/battery_swap.sdf
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console   # second terminal

./scripts/start_conveyors.sh          # belts on
./scripts/swap_battery.sh             # drone landed + disarmed
# ...let the spent pack sit in the charger as long as you like...
./scripts/release_from_charger.sh     # it rides the cross belt and the lift back into the magazine
```

To view the animation: `cd viewer && python3 -m http.server`, then open http://localhost:8000. It loads three.js from a CDN.

## How a swap works

1. **Clamps** squeeze the landing legs. This centres the drone in x and squares its yaw.
2. **Tray gates** swing up and outwards.
3. **Push slide** moves the bottom magazine pack 472 mm into the tray. The fresh pack slides in and shoves the spent pack out the far (+y) end. Once the spent pack's centre passes the tray edge, it tips and **falls about 60 mm onto the catch belt**.
4. The slide retracts and the magazine stack drops one level. The gates close and the clamps open.
5. **Return loop**, with a small drop and a stop wall at every hand-off:
   - **catch** (+y)
   - **transfer** (+x)
   - **return** (−y, through the charging tunnel; the stop pin holds the pack here)
   - **cross** (−x, behind the station)
   - **lift** (+y, a 16.1° incline over the push-slide housing). It drops the pack into the top of the magazine against the raised front wall.

## Topics (all gz.msgs.Double)

| Topic | What | Values |
|---|---|---|
| `/swap_station/pusher_cmd` | push slide | 0 retracted, 0.472 m pack centred in the tray |
| `/swap_station/clamp_left_cmd` / `clamp_right_cmd` | centering clamps | 0 open, 0.181 / 0.184 m closed |
| `/swap_station/charger_pin_cmd` | charger stop pin | 0 down (hold), 0.06 m up (release) |
| `/drone/payload/gate_cmd` | both tray gates | 0 closed, 1.6 rad open |
| `/conveyor/{catch,transfer,return,cross,lift}/cmd_vel` | belt speeds | m/s, limited to ±0.3 |

Servos use `JointPositionController` with `use_velocity_commands`. Each joint moves at its `<limit><velocity>`, capped by `<effort>`. The belts use gz-sim's `TrackController`, set up the same way as the official `conveyor.sdf` example: a static model, with friction `mu2` 150 along the belt.

## Things to know

- **Landing accuracy:** the clamps fix x and yaw. Along y, the drone needs to land within about ±2 cm. Use precision landing (an ArUco/AprilTag on the pad, or an IR beacon).
- **Timing:** only release a pack from the charger while the push slide is retracted. Otherwise the pack lands on the slide instead of the stack.
- **Lift friction:** the 16° lift relies on friction. The battery collision has μ 0.8. If packs slip back, lower the lift speed or raise μ.
- **Tight clearances:** the lift belt clears the push-slide housing and the magazine back wall by 5 mm. If you change heights, change them in `tools/build.py` and regenerate.
- **The battery is a free body.** It stays in the tray during flight because it is trapped by the walls and gates (3–5 mm clearance).
- **The gates are not controlled by ArduPilot by default.** The drone's model.sdf has a commented `<control channel="11">` block for SERVO12, if you want ArduPilot to drive them.
