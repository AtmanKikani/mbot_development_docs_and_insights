#!/usr/bin/env bash
# Refresh sources/ with copies of the detailed docs that live next to their code and data.
# Run before every commit of this repo. Never edit files in sources/: edit the originals, then re-run this.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p sources
H="$HOME"

copy() {  # copy <dest name> <source path>
    if [ -f "$2" ]; then cp "$2" "sources/$1"; echo "ok      $1"; else echo "MISSING $1  <- $2"; fi
}
copy_branch() {  # copy_branch <dest name> <repo> <branch> <path in repo>: a file that lives on another branch
    if git -C "$2" show "$3:$4" > "sources/$1" 2>/dev/null; then echo "ok      $1  ($3)"; else rm -f "sources/$1"; echo "MISSING $1  <- $2 $3:$4"; fi
}

rm -f sources/*.md
copy agent_prompt.md                   "$H/MBOT_AGENT_PROMPT.md"
copy cp1_odometry_and_rtr_README.md    "$H/mbot_firmware_ros/Checkpoint 1/README.md"
copy cp2_slam_README.md                "$H/mbot_ros_labs/Checkpoint 2/README.md"
copy cp3_planning_control_README.md    "$H/mbot_ros_labs/Checkpoint 3/README.md"
copy firmware_characterisation_strategy.md "$H/mbot_firmware_ros/characterisation_strategy.md"
copy firmware_MOTOR_MODEL.md           "$H/mbot_firmware_ros/MOTOR_MODEL.md"
copy firmware_TEAM_SETUP.md            "$H/mbot_firmware_ros/TEAM_SETUP.md"
copy firmware_README.md                "$H/mbot_firmware_ros/README.md"
copy mbot_slam_README.md               "$H/mbot_ros_labs/src/mbot_slam/README.md"
copy mbot_nav_README.md                "$H/mbot_ros_labs/src/mbot_nav/README.md"
copy_branch labs_scripts_README.md     "$H/mbot_ros_labs/src" characterisation-testing scripts/README.md
copy imu_cal_data_README.md            "$H/mbot_ros_labs/Competition/imu_cal/README.md"
copy wheel_model_README.md             "$H/mbot_wheel_model/README.md"
copy wheel_pid_bug_FINDINGS.md         "$H/mbot_wheel_model/results/FINDINGS.md"
copy wheel_pid_bug_REPORT.md           "$H/mbot_wheel_model/results/REPORT.md"
copy wheel_pid_fix_REPORT.md           "$H/mbot_wheel_model/results_fix/REPORT_FIX.md"
copy wheel_pid_fix_RESUME.md           "$H/mbot_wheel_model/results_fix/RESUME.md"
