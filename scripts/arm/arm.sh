# arm.sh CORES SLOWER MEMORY cmd...: like a board with so many cores, each so many times slower than one here, and so much memory (cgroup v2: cpu.max per thread and in all, memory.max, no swap)
d=$(cd "$(dirname "$0")"; pwd); c=$1; s=$2; m=$3; shift 3
systemd-run --user --quiet --pipe --wait --collect --setenv=ARM_FIRST=${ARM_FIRST:-0} -p Delegate=yes -p MemoryMax=$m -p MemorySwapMax=0 /usr/bin/python3 -I $d/armrun.py $c $s "$@"
