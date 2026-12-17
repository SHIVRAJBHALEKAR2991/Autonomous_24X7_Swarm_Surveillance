#!/usr/bin/env bash
# Lift the charger pin briefly so one charged pack rolls back to the magazine.
# Only do this with the push slide retracted.
gz topic -t /swap_station/charger_pin_cmd -m gz.msgs.Double -p "data: 0.06"
sleep ${1:-1.5}
gz topic -t /swap_station/charger_pin_cmd -m gz.msgs.Double -p "data: 0.0"
echo "released one pack"
