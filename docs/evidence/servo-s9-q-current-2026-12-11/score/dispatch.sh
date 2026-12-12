#!/bin/bash
# Launch S9 cases as persistent user units, at most MAX concurrent servo-s9-*-mNR1vePr units.
R=/archive/datasets/bam_rig/servo_m2_review/can16-s9-recovery-mNR1vePr
PY=/home/bam/driver_moteus/.claude/worktrees/q-current-feedback/.venv/bin/python
TOOL=/home/bam/bam_ws/src/core/robot_thermal_performance/.claude/worktrees/s9-q-current/tools/servo_m4_s9_firmware.py
MAX=4
export XDG_RUNTIME_DIR=/run/user/1000 DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
active() { systemctl --user list-units --state=active --no-legend 'servo-s9-*-mNR1vePr.service' | wc -l; }
jobs=("q_a missing_current_channel --drop-current-channel")
for ci in q_a proxy; do
  jobs+=("$ci board_fault --fault board_fault" "$ci slipped_reference --fault slipped_reference" "$ci small_slip --fault small_slip"
         "$ci post_home_board_fault --fault post_home_board_fault" "$ci camera_absent --fault camera_absent"
         "$ci hot_start_2s --start-state $R/start/hot_start_2s.json" "$ci hot_start_300s --start-state $R/start/hot_start_300s.json"
         "$ci warm_start_1200s --start-state $R/start/warm_start_1200s.json")
done
for job in "${jobs[@]}"; do
  set -- $job; ci=$1; name=$2; shift 2
  unit=servo-s9-$ci-$name-mNR1vePr
  if [ -e "$R/$ci/run-$name.json" ]; then continue; fi
  while [ "$(active)" -ge $MAX ]; do sleep 15; done
  systemd-run --user --unit=$unit --collect --property=WorkingDirectory=$R \
    --property=StandardOutput=append:$R/$ci/$name.log --property=StandardError=append:$R/$ci/$name.log \
    env -u VIRTUAL_ENV $PY $TOOL run --current-input $ci --out $R/$ci/run-$name.json "$@"
  echo $unit >> $R/units
  echo "$(date -Is) launched $unit $*" >> $R/progress.txt
  sleep 5
done
while [ "$(active)" -gt 0 ]; do sleep 30; done
echo "$(date -Is) dispatch: all case units exited" >> $R/progress.txt
