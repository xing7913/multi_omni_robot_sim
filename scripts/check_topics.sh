#!/usr/bin/env bash
set -euo pipefail

all_topics="$(ros2 topic list)"
missing=0
for i in $(seq -w 1 12); do
  topic="/agent_${i}/odom"
  if grep -Fxq "${topic}" <<< "${all_topics}"; then
    printf '[OK] %s\n' "${topic}"
  else
    printf '[MISSING] %s\n' "${topic}"
    missing=$((missing + 1))
  fi
done
if [[ "${missing}" -ne 0 ]]; then
  printf '\n%d odometry topic(s) are missing.\n' "${missing}"
  exit 1
fi
echo 'All 12 odometry topics are visible.'
