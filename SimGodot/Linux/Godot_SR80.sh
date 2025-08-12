#!/bin/sh
echo -ne '\033c\033]0;RobotSimulation\a'
base_path="$(dirname "$(realpath "$0")")"
"$base_path/Godot_SR80.x86_64" "$@"
