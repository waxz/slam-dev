# A slow board, made of cgroups
`bash arm.sh CORES SLOWER MEMORY command...` runs a command as on a board with so many cores, each so many times slower than one here: `bash arm.sh 2 3 2G vslam REC.bag --json REC.json --speed 1`. Linux with cgroup v2 and systemd; no root.

- **Each thread** gets a cgroup of its own with 1/SLOWER of a core (`cpu.max`, dealt out every 4 ms); a new thread runs on its parent's time until it is found (2 ms).
- **All together** get CORES/SLOWER cores, and are pinned to CORES of them (`ARM_FIRST=n`: from core n on).
- **Memory:** `memory.max`, no swap. More ends the command. Files read count too, but give way.
- At the end: processor time and the peak of the memory, on standard error.

`cal.c` counts with 1 to 6 threads: check the slowness here first (`gcc -O1 cal.c -lpthread`). What it does not know: caches, memory bandwidth, vector units, heat. How it compares with real boards: cookbook chapter 33, section 11. Measure time with nothing else running.
