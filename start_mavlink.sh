#!/bin/bash
# Usage: ./start_mavlink.sh <num_drones>
# Drone 1 → current terminal (--console --map for fencing)
# Drone 2+ → new gnome-terminal windows (no console/map)
# Ctrl+C on this terminal kills ALL drone processes

N=${1:-2}

# track all child PIDs to kill on exit
BG_PIDS=()

cleanup(){
    echo ""
    echo "=== Shutting down all $N SITL instances ==="
    for pid in "${BG_PIDS[@]}"; do
        # kill the process group of each background child
        kill -- -$pid 2>/dev/null
        kill $pid 2>/dev/null
    done
    # also kill any sim_vehicle / arducopter processes we spawned
    pkill -f "sim_vehicle.py.*gazebo-iris" 2>/dev/null
    pkill -f "arducopter"                  2>/dev/null
    echo "All done."
    exit 0
}

trap cleanup INT TERM EXIT

echo "=== Starting $N SITL instance(s) ==="

# ── drones 2..N in background gnome-terminal windows ─────────────────────
for i in $(seq 2 $N); do
    IDX=$((i-1))
    BASE=$((14550 + IDX*10))
    P1=$BASE
    P2=$((BASE+1))
    P3=$((BASE+2))

    echo "[BG] Drone $i  instance=-I${IDX}  ports=${P1}/${P2}/${P3}"

    gnome-terminal --title="SITL Drone ${i}" -- bash -c "
        echo '=== SITL Drone ${i} (instance ${IDX}) ===';
        sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I${IDX} \
            --out 127.0.0.1:${P1} \
            --out 127.0.0.1:${P2} \
            --out udp:127.0.0.1:${P3};
        echo 'SITL Drone ${i} exited.';
        read" &

    BG_PIDS+=($!)
    sleep 3
done

# ── drone 1 in current terminal with console + map ────────────────────────
echo "[FG] Drone 1  instance=-I0  ports=14550/14551/14552  (console+map)"
echo "     Press Ctrl+C here to kill ALL drones"
echo ""

sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I0 --console --map \
    --out 127.0.0.1:14550 \
    --out 127.0.0.1:14551 \
    --out udp:127.0.0.1:14552

# drone 1 exited naturally — trigger cleanup
cleanup
