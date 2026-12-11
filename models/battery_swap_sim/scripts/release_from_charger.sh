#!/usr/bin/env bash
# Lift the charger stop pin long enough to let the front pack leave the charging tunnel, then drop it again.
# Only release when the push slide is retracted, so the pack can drop into the magazine.
gz topic -t /swap_station/charger_pin_cmd -m gz.msgs.Double -p "data: 0.06"
sleep ${1:-1.5}
gz topic -t /swap_station/charger_pin_cmd -m gz.msgs.Double -p "data: 0.0"
echo "released one pack"
