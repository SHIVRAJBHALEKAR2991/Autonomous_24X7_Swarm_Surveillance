#!/bin/bash
# Usage: ./setup_sim.sh <num_drones>
# Creates model copies and a temp SDF world with N drones

N=${1:-2}
MODEL_BASE="/home/shivraj/ardupilot_gazebo/models"
WORLD_OUT="/home/shivraj/ardupilot_gazebo/worlds/iris_runway_temp.sdf"

echo "=== Setting up simulation for $N drone(s) ==="

# ── create model copies for drones 3+ ────────────────────────────────────
for i in $(seq 2 $N); do
    MODEL_NAME="iris_with_gimbal${i}"
    MODEL_DIR="${MODEL_BASE}/${MODEL_NAME}"
    PORT=$((9002 + (i-1)*10))

    if [ -d "$MODEL_DIR" ]; then
        echo "[SKIP] $MODEL_NAME already exists"
        continue
    fi

    echo "[CREATE] $MODEL_NAME  port=$PORT"
    cp -r "${MODEL_BASE}/iris_with_gimbal" "$MODEL_DIR"

    # model name
    sed -i "s|<model name=\"iris_with_gimbal\">|<model name=\"${MODEL_NAME}\">|g" \
        "${MODEL_DIR}/model.sdf"
    # ardupilot port
    sed -i "s|<fdm_port_in>9002</fdm_port_in>|<fdm_port_in>${PORT}</fdm_port_in>|g" \
        "${MODEL_DIR}/model.sdf"
    # depth camera topic
    sed -i "s|<topic>drone_depth</topic>|<topic>drone${i}_depth</topic>|g" \
        "${MODEL_DIR}/model.sdf"
    # lidar topic
    sed -i "s|<topic>drone_lidar/scan</topic>|<topic>drone${i}_lidar/scan</topic>|g" \
        "${MODEL_DIR}/model.sdf"
    # gimbal topics
    sed -i "s|/gimbal/cmd_roll|/gimbal${i}/cmd_roll|g"   "${MODEL_DIR}/model.sdf"
    sed -i "s|/gimbal/cmd_pitch|/gimbal${i}/cmd_pitch|g" "${MODEL_DIR}/model.sdf"
    sed -i "s|/gimbal/cmd_yaw|/gimbal${i}/cmd_yaw|g"     "${MODEL_DIR}/model.sdf"
    # model.config name
    sed -i "s|<name>Iris with Gimbal</name>|<name>Iris with Gimbal ${i}</name>|g" \
        "${MODEL_DIR}/model.config"
done

# ── generate temp SDF ─────────────────────────────────────────────────────
cat > "$WORLD_OUT" << 'EOF'
<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="iris_runway">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <scene>
      <ambient>1.0 1.0 1.0</ambient>
      <background>0.8 0.8 0.8</background>
      <sky></sky>
    </scene>
    <spherical_coordinates>
      <latitude_deg>-35.363262</latitude_deg>
      <longitude_deg>149.165237</longitude_deg>
      <elevation>584</elevation>
      <heading_deg>0</heading_deg>
      <surface_model>EARTH_WGS84</surface_model>
    </spherical_coordinates>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.8 0.8 0.8 1</specular>
      <attenuation>
        <range>1000</range><constant>0.9</constant>
        <linear>0.01</linear><quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <include>
      <uri>model://runway</uri>
      <pose degrees="true">-29 545 0 0 0 363</pose>
    </include>
EOF

# add one <include> per drone
for i in $(seq 1 $N); do
    if [ $i -eq 1 ]; then
        URI="iris_with_gimbal"
    else
        URI="iris_with_gimbal${i}"
    fi
    X=$(( (i-1) * 1 ))
    cat >> "$WORLD_OUT" << EOF
    <include>
      <uri>model://${URI}</uri>
      <name>iris${i}</name>
      <pose degrees="true">${X} 0 0.195 0 0 90</pose>
    </include>
EOF
done

cat >> "$WORLD_OUT" << 'EOF'
  </world>
</sdf>
EOF

echo ""
echo "=== Done ==="
echo "World file : $WORLD_OUT"
echo "Launch with: gz sim -v4 -r iris_runway_temp.sdf"
