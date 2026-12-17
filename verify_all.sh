#!/usr/bin/env bash
# Ground-truth-free map verification (map_verify.py) of every run, then the summary against ground truth
# (verify_summary.py). Writes /mnt/disk-1/datasets/verify/<label>.{json,md,png} and summary.md.
#
#   bash verify_all.sh            the runs not done yet (a <label>.json there: skipped), then the summary
#   FORCE=1 bash verify_all.sh    every run again
#   RESERVE_GB=8 bash verify_all.sh   leave more memory to the rest of the machine (default 6)
#
# Memory: a map_verify job holds the whole sequence's map; a Stata-sized one peaks at ~10 GB (measured 9.8 GB),
# a Freiburg one at well under 2 GB. Four Stata jobs at once (the old script) need ~40 GB and froze the machine
# (30 GB RAM, 8 GB swap; the kernel thrashed instead of killing). So:
#   - each job declares its expected peak; a job starts only while the running ones' peaks plus its own fit in the
#     memory available at the start minus RESERVE_GB (and at most MAX_JOBS at once)
#   - each job runs in its own systemd scope with a hard memory cap and no swap: one that grows past its cap is
#     killed (reported FAILED, exit 137) instead of taking the machine down
set -uo pipefail
cd "$(dirname "$0")"

P=../../.venv/bin/python
D=/mnt/disk-1/datasets/freiburg
Q=/mnt/disk-1/datasets/stata/seq/2012-01-27-07-37-01
M=/mnt/disk-1/datasets/stata/mapsim
V=/mnt/disk-1/datasets/verify
mkdir -p "$V"

RESERVE_GB=${RESERVE_GB:-6}
MAX_JOBS=${MAX_JOBS:-$(( $(nproc) / 2 ))}
avail_gb=$(awk '/MemAvailable/ {print int($2 / 1048576)}' /proc/meminfo)
BUDGET=$(( avail_gb - RESERVE_GB ))
if (( BUDGET < 4 )); then
  echo "only ${avail_gb} GB available (reserve ${RESERVE_GB} GB): close something first" >&2
  exit 1
fi
CAPPED=1
systemd-run --user --scope --quiet -p MemoryMax=64M true 2>/dev/null || { CAPPED=0; echo "warning: no systemd user scopes: jobs run without a memory cap" >&2; }
echo "$(date +%T) budget ${BUDGET} GB (available ${avail_gb} GB, reserve ${RESERVE_GB} GB), at most ${MAX_JOBS} jobs at once, caps $([ $CAPPED = 1 ] && echo on || echo OFF)"

declare -A JOB_GB=() JOB_LABEL=() JOB_T0=()
used=0
failed=0

reap() {  # wait for one job to end; give its memory back
  local pid rc
  wait -n -p pid
  rc=$?
  [ -n "${pid:-}" ] || return 0
  used=$(( used - JOB_GB[$pid] ))
  if (( rc == 0 )); then
    echo "$(date +%T) done   ${JOB_LABEL[$pid]} ($(( SECONDS - JOB_T0[$pid] )) s)"
  else
    failed=$(( failed + 1 ))
    echo "$(date +%T) FAILED ${JOB_LABEL[$pid]} (exit $rc$( (( rc == 137 )) && echo ': over its memory cap, killed'))"
  fi
  unset "JOB_GB[$pid]" "JOB_LABEL[$pid]" "JOB_T0[$pid]"
}

job() {  # job <expected peak GB> <label> <map_verify args...>
  local gb=$1 label=$2
  shift 2
  if [ -z "${FORCE:-}" ] && [ -f "$V/$label.json" ]; then
    echo "$(date +%T) skip   $label (done)"
    return
  fi
  if (( gb > BUDGET )); then
    echo "$(date +%T) FAILED $label: needs ~${gb} GB, the budget is ${BUDGET} GB"
    failed=$(( failed + 1 ))
    return
  fi
  while (( ${#JOB_GB[@]} > 0 )) && { (( used + gb > BUDGET )) || (( ${#JOB_GB[@]} >= MAX_JOBS )); }; do
    reap
  done
  local cap=$(( gb * 3 / 2 + 1 ))  # the scope's hard cap: 1.5x the expected peak
  if (( CAPPED )); then
    systemd-run --user --scope --quiet -p MemoryMax=${cap}G -p MemorySwapMax=0 \
      "$P" map_verify.py "$@" --out "$V" --label "$label" > "$V/$label.log" 2>&1 &
  else
    "$P" map_verify.py "$@" --out "$V" --label "$label" > "$V/$label.log" 2>&1 &
  fi
  JOB_GB[$!]=$gb; JOB_LABEL[$!]=$label; JOB_T0[$!]=$SECONDS
  used=$(( used + gb ))
  echo "$(date +%T) start  $label (~${gb} GB, cap ${cap} GB; ${used}/${BUDGET} GB in use)"
}

# Freiburg: small (<2 GB a job)
for n in intel fr079 aces mit-killian mit-csail; do
  for r in odom:odometry front:front_end lc_fixed:ours_slam cartocsm_global:cartographer; do
    f=${r%%:*}; l=${r#*:}
    [ -f "$D/$n/$f.tum" ] && job 2 "${n}_$l" "$D/$n" "$D/$n/$f.tum" --relations "$D/raw/$n.relations"
  done
done
# Stata (MIT, 2012-01-27): ~10 GB a job
for r in ct_slam_g:ours_slam k_kfmap:ours_kfmap_noloop carto_tuned_global:cartographer_tuned \
         carto_default_global:cartographer_default; do
  f=${r%%:*}; l=${r#*:}
  job 11 "stata_$l" "$Q" "$Q/runs/$f.tum" --gt "$Q/gt.tum"
done
# the simulated Stata recording: as large
for r in A_front:front_end A_slam:ours_slam; do
  f=${r%%:*}; l=${r#*:}
  job 11 "sim_$l" "$M/rec1" "$M/$f.tum" --gt "$M/rec1/gt.tum"
done
job 11 sim_ground_truth "$M/rec1" "$M/rec1/gt.tum" --gt "$M/rec1/gt.tum"

while (( ${#JOB_GB[@]} > 0 )); do reap; done
echo "$(date +%T) runs finished, ${failed} failed"
"$P" verify_summary.py "$V"/*.json --out "$V/summary.md" && echo "$(date +%T) summary: $V/summary.md"
exit $(( failed > 0 ))
