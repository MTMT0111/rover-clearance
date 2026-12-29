#!/usr/bin/env bash
# Run from the repository root inside a dedicated ROS 2 Humble container.
set -eo pipefail
out=$(realpath -m "${1:?provide a fresh output folder}")
mkdir "$out"
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_DATABASE_URI="" ALSOFT_DRIVERS=null
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
export PYTHONUNBUFFERED=1
dpkg-query -W 'ros-humble-*' 'gazebo*' > "$out/packages.tsv"
printf '%s\n' "${GITHUB_SHA:-local}" > "$out/source.txt"
index=0
for route in direct guarded detour; do
  index=$((index+1))
  export ROS_DOMAIN_ID=$((80+index))
  export GAZEBO_MASTER_URI="http://127.0.0.1:$((11480+index))"
  python3 -m experiments.gazebo.trial "$out" "$route" || {
    tail -n 80 "$out/$route/server.log"
    exit 1
  }
done
status=0
python3 -m rover_clearance "$out"/{direct,guarded,detour}.csv --margin 0.10 \
  --svg "$out/clearance.svg" --json > "$out/report.json" || status=$?
cat "$out/report.json"
test "$status" -eq 1
python3 -m experiments.gazebo.verify "$out"
