F=work/dev_build/b/ct_frontend
CFGS=("base:" "rescue3:--rescue 3" "tau06:--odom-tau 0.06" "tau06_rs1:--odom-tau 0.06 --rot-search 1" "tau10_rs1:--odom-tau 0.10 --rot-search 1" "tau06_rs1_resc:--odom-tau 0.06 --rot-search 1 --rescue 3")
for ds in intel fr079 aces mit-csail mit-killian; do
  I=/mnt/disk-1/datasets/freiburg/$ds/scans_odom_imu_bt.bin; echo "== $ds"
  for c in "${CFGS[@]}"; do n=${c%%:*}; a=${c#*:}; $F $I sw_${ds}_$n.tum $a > sw_${ds}_$n.json 2>/dev/null
    printf "%-16s %s  " $n "$(grep -o '"bad_fits": [0-9]*\|"rot_moved": [0-9]*\|"rescued": [0-9]*' sw_${ds}_$n.json | sed 's/"//g' | tr '\n' ' ')"
    /mnt/disk-1/dev/ir-sim/.venv/bin/python shortrel.py /mnt/disk-1/datasets/freiburg/raw/$ds.relations sw_${ds}_$n.tum | sed 's/^ *sw_[^ ]* *short relations://'
  done; done
