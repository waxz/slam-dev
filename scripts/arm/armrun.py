"""Inside a delegated service: runs a program like on slower cores. cgroup v2, threaded: every thread may use 1/SLOWER of a core, all together CORES/SLOWER."""
import os, sys, time, signal
cores, slower, cmd = int(sys.argv[1]), float(sys.argv[2]), sys.argv[3:]
B = "/sys/fs/cgroup" + open("/proc/self/cgroup").read().strip().split("::")[1]
first = int(os.environ.get("ARM_FIRST", 0))  # the first of the cores
P = 4000  # us, the period in which the time is dealt out
def put(p, s): 
    with open(p, "w") as f: f.write(s)
os.mkdir(B + "/prog"); put(B + "/prog/cgroup.type", "threaded"); put(B + "/cgroup.subtree_control", "+cpu"); put(B + "/prog/cgroup.subtree_control", "+cpu")
put(B + "/prog/cpu.max", f"{int(P * cores / slower)} {P}")
N = 48; leaf = [f"{B}/prog/t{i}" for i in range(N)]
for l in leaf: os.mkdir(l); put(l + "/cgroup.type", "threaded"); put(l + "/cpu.max", f"{int(P / slower)} {P}")
pid = os.fork()
if pid == 0:
    put(leaf[0] + "/cgroup.threads", str(os.getpid())); os.sched_setaffinity(0, range(first, first + cores)); os.execvp(cmd[0], cmd)
os.sched_setaffinity(0, {os.cpu_count() - 1})
where = {str(pid): 0}
while True:  # a new thread starts in its parent's group, on its parent's time, and gets its own within 2 ms
    r, st = os.waitpid(pid, os.WNOHANG)
    if r: break
    try: now = os.listdir(f"/proc/{pid}/task")
    except OSError: now = []
    for t in [t for t in where if t not in now]: del where[t]
    for t in now:
        if t not in where:
            free = next((i for i in range(N) if i not in where.values()), None)
            if free is None: continue
            try: put(leaf[free] + "/cgroup.threads", t); where[t] = free
            except OSError: pass
    time.sleep(.002)
u = dict(l.split() for l in open(B + "/prog/cpu.stat"))
print(f"arm: {cores} cores, {slower} x slower; processor time {int(u['usage_usec'])/1e6:.1f} s; memory peak {int(open(B+'/memory.peak').read())/1e6:.0f} MB; exit {os.waitstatus_to_exitcode(st)}", file=sys.stderr)
sys.exit(abs(os.waitstatus_to_exitcode(st)))
