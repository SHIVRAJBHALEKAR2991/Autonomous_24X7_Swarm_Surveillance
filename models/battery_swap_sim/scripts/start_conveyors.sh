#!/usr/bin/env bash
# Run the 5 return belts (pass 0 to stop them). Speed in m/s.
V=${1:-0.8}
for b in catch transfer return cross; do
  gz topic -t /conveyor/$b/cmd_vel -m gz.msgs.Double -p "data: $V"
done
# the lift runs a bit slower so packs don't slide back on the incline
gz topic -t /conveyor/lift/cmd_vel -m gz.msgs.Double -p "data: $(python3 -c "print(round($V*0.8,3))")"
echo "conveyors at $V m/s"
