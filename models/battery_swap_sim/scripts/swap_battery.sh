#!/usr/bin/env bash
# One full battery swap; run it with the drone landed and disarmed on the pad.
# Every step waits on what the sim reports, not on fixed sleeps (the sim runs slower than real time).
# Env overrides: WORLD, DRONE, STATION, PUSH_TIMEOUT (s, default 120)
# No -e/pipefail: the readers cut pipes short on purpose, and SIGPIPE would kill the script.
set -u

WORLD=${WORLD:-battery_swap}
DRONE=${DRONE:-iris}
STATION=${STATION:-swap_station}
PUSH_TIMEOUT=${PUSH_TIMEOUT:-120}

PUSH_STROKE=0.472
CLAMP_L=0.181
CLAMP_R=0.184
GATE_OPEN=1.6

# discharge side: past the tray's +y edge, down on the catch belt
DIS_X=0.10
DIS_Y_MIN=0.07
DIS_Y_MAX=0.70
DIS_Z_MAX=0.21

pub()  { gz topic -t "$1" -m gz.msgs.Double -p "data: $2"; }
step() { echo "[swap] $1"; }

# position of joint $2 in model $1 (no position: line means 0)
jpos() {
    timeout 5 gz topic -e -n 1 -t "/world/${WORLD}/model/$1/joint_state" 2>/dev/null |
        awk -v j="$2" '$0 ~ "name: \"" j "\"" { f = 1; next }
                       f && /position:/ && !/\{/  { print $2; done = 1; exit }
                       f && /^joint \{/           { print 0;  done = 1; exit }
                       END { if (f && !done) print 0 }'
}

# "name x y z" for every battery (missing fields mean 0)
battery_poses() {
    timeout 5 gz topic -e -n 1 -t "/world/${WORLD}/pose/info" 2>/dev/null |
        awk '/name: "battery_[0-9]+"/ { gsub(/"/, "", $2); cur = $2; next }
             cur && /position \{/       { inpos = 1; x = y = z = 0; next }
             inpos && /^ *x:/           { x = $2 }
             inpos && /^ *y:/           { y = $2 }
             inpos && /^ *z:/           { z = $2 }
             inpos && /\}/              { print cur, x, y, z; inpos = 0; cur = "" }'
}

# batteries on the discharge side, one per line
discharged() {
    battery_poses | awk -v X=$DIS_X -v Y0=$DIS_Y_MIN -v Y1=$DIS_Y_MAX -v Z=$DIS_Z_MAX \
        '($2 < X && $2 > -X && $3 > Y0 && $3 < Y1 && $4 < Z) { print $1 }'
}

absdiff_le() { awk -v a="$1" -v b="$2" -v e="$3" 'BEGIN{d=a-b; if(d<0)d=-d; exit !(d<=e)}'; }

# stop early if this terminal can't see the world (usually a different GZ_PARTITION)
require_world() {
    if ! timeout 5 gz topic -l 2>/dev/null | grep -q "^/world/${WORLD}/model/${STATION}/joint_state$"; then
        echo "[swap] ERROR: can't see world '${WORLD}' (no /world/${WORLD}/model/${STATION}/joint_state topic)."
        echo "       Is Gazebo running? Use the same GZ_PARTITION here as in the Gazebo terminal"
        echo "       (this terminal: GZ_PARTITION='${GZ_PARTITION:-<unset>}')."
        exit 1
    fi
}

# wait_joint MODEL JOINT TARGET TOL TOPIC
# 0 at the target, 1 if it stalled short; re-sends the command if the joint never moved
wait_joint() {
    local model=$1 joint=$2 target=$3 tol=$4 topic=$5
    local pos prev="" first="" still=0 empty=0 resent=0
    while :; do
        pos=$(jpos "$model" "$joint")
        if [ -z "$pos" ]; then
            empty=$((empty + 1))
            if [ $empty -ge 10 ]; then
                echo "[swap] ERROR: no joint state for $model/$joint -- world gone or wrong GZ_PARTITION"; exit 1
            fi
            sleep 0.3; continue
        fi
        empty=0
        absdiff_le "$pos" "$target" "$tol" && return 0
        [ -z "$first" ] && first=$pos
        if [ -n "$prev" ] && absdiff_le "$pos" "$prev" 0.0005; then
            still=$((still + 1))
            if [ $still -ge 3 ] && absdiff_le "$pos" "$first" 0.001 && [ $resent -lt 5 ]; then
                echo "       $joint hasn't moved -- re-sending $target"
                pub "$topic" "$target"
                resent=$((resent + 1)); still=0
            elif [ $still -ge 6 ]; then
                # stopped = no movement for ~6 polls
                echo "       $joint stopped at $pos (target $target)"; return 1
            fi
        else
            still=0
        fi
        prev=$pos
        sleep 0.3
    done
}

require_world

step "1/6 tray gates open"
pub /drone/payload/gate_cmd $GATE_OPEN
wait_joint $DRONE gate_in_joint  $GATE_OPEN 0.02 /drone/payload/gate_cmd || echo "[swap] WARNING: entry gate did not fully open -- the fresh pack may hit it"
wait_joint $DRONE gate_out_joint $GATE_OPEN 0.02 /drone/payload/gate_cmd || echo "[swap] WARNING: exit gate did not fully open -- the spent pack may hit it"

step "2/6 clamps close (centre the drone)"
pub /swap_station/clamp_left_cmd  $CLAMP_L
pub /swap_station/clamp_right_cmd $CLAMP_R
# the pads stop against the legs, so a stall here is fine
wait_joint $STATION clamp_left_joint  $CLAMP_L 0.003 /swap_station/clamp_left_cmd  || true
wait_joint $STATION clamp_right_joint $CLAMP_R 0.003 /swap_station/clamp_right_cmd || true

step "3/6 push slide extends -- keeps pushing until the spent pack drops out the far side"
already=$(discharged | sort)          # packs already on the belt before this swap
pub /swap_station/pusher_cmd $PUSH_STROKE
start=$SECONDS
spent=""
stroke_done=0
p0=$(jpos $STATION pusher_joint)
resent=0
while :; do
    # re-send if the slide hasn't moved after ~3 s
    if [ $resent -lt 5 ] && [ $((SECONDS - start)) -ge $((3 * (resent + 1))) ]; then
        p=$(jpos $STATION pusher_joint)
        if [ -n "$p" ] && [ -n "$p0" ] && absdiff_le "$p" "$p0" 0.001; then
            echo "       pusher_joint hasn't moved -- re-sending $PUSH_STROKE"
            pub /swap_station/pusher_cmd $PUSH_STROKE
            resent=$((resent + 1))
        else
            resent=5   # it's moving, stop checking
        fi
    fi
    if [ -z "$spent" ]; then
        spent=$(comm -13 <(echo "$already") <(discharged | sort) | head -1)
        [ -n "$spent" ] && echo "       $spent dropped onto the catch belt"
    fi
    if [ $stroke_done -eq 0 ]; then
        p=$(jpos $STATION pusher_joint)
        if [ -n "$p" ] && awk -v p="$p" -v t=$PUSH_STROKE 'BEGIN{exit !(t-p <= 0.004)}'; then
            stroke_done=1
            echo "       push slide at full stroke ($p m) -- fresh pack centred in the tray"
        fi
    fi
    [ -n "$spent" ] && [ $stroke_done -eq 1 ] && break
    if [ $((SECONDS - start)) -ge $PUSH_TIMEOUT ]; then
        echo "[swap] ERROR: after ${PUSH_TIMEOUT}s: spent pack seen=${spent:-no}, full stroke=$([ $stroke_done -eq 1 ] && echo yes || echo no)."
        echo "       Leaving the push slide extended so you can inspect it. Retract by hand with:"
        echo "       gz topic -t /swap_station/pusher_cmd -m gz.msgs.Double -p 'data: 0.0'"
        exit 1
    fi
    sleep 0.3
done

step "4/6 push slide retracts (magazine drops one level)"
pub /swap_station/pusher_cmd 0.0
wait_joint $STATION pusher_joint 0.0 0.004 /swap_station/pusher_cmd || true

step "5/6 clamps release"
pub /swap_station/clamp_left_cmd  0.0
pub /swap_station/clamp_right_cmd 0.0
wait_joint $STATION clamp_left_joint  0.0 0.003 /swap_station/clamp_left_cmd  || true
wait_joint $STATION clamp_right_joint 0.0 0.003 /swap_station/clamp_right_cmd || true

step "6/6 tray gates close"
pub /drone/payload/gate_cmd 0.0
wait_joint $DRONE gate_in_joint  0.0 0.02 /drone/payload/gate_cmd || true
wait_joint $DRONE gate_out_joint 0.0 0.02 /drone/payload/gate_cmd || true
step "done"
