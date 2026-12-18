#!/bin/bash
# Видаляє перешкоду: ./scripts/remove_obstacle.sh НАЗВА
NAME="${1:?назва}"; WORLD="${WORLD:-maze}"
gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
    --timeout 5000 --req "name: \"$NAME\" type: MODEL"
