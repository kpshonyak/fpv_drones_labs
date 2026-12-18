#!/bin/bash
# Додає нерухому перешкоду-стовп у світ Gazebo під час симуляції.
# Використання: ./scripts/spawn_obstacle.sh НАЗВА X Y [РОЗМІР_М]
#   ./scripts/spawn_obstacle.sh static_obstacle -4.6 2.5     # статична (Т3)
#   ./scripts/spawn_obstacle.sh dynamic_obstacle -7.5 3.0    # динамічна (Т4)
# Координати - у системі світу Gazebo (старт дрона = (0; 0)).
NAME="${1:?назва}"; X="${2:?x}"; Y="${3:?y}"; S="${4:-0.4}"; WORLD="${WORLD:-maze}"
SDF="<?xml version=\\\"1.0\\\"?><sdf version=\\\"1.9\\\"><model name=\\\"$NAME\\\"><static>true</static><link name=\\\"link\\\"><collision name=\\\"collision\\\"><geometry><box><size>$S $S 3</size></box></geometry></collision><visual name=\\\"visual\\\"><geometry><box><size>$S $S 3</size></box></geometry><material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material></visual></link></model></sdf>"
gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
    --timeout 5000 --req "sdf: \"$SDF\" pose: {position: {x: $X, y: $Y, z: 1.5}} allow_renaming: false"
echo "Перешкоду $NAME (${S} м) додано в ($X; $Y)"
