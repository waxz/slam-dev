"""Download one KITTI odometry sequence's Velodyne scans by HTTP range requests from the benchmark zip (84 GB, about
2 GB read for sequence 06): python kitti_download.py 06 [step]  -> ./velo06/*.bin. Needs `pip install remotezip`.
KITTI is CC BY-NC-SA 3.0."""
import sys, os, time
from concurrent.futures import ThreadPoolExecutor
from remotezip import RemoteZip
seq=sys.argv[1]; step=int(sys.argv[2]) if len(sys.argv)>2 else 1
U="https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip"
names=sorted(n for n in RemoteZip(U).namelist() if f"sequences/{seq}/velodyne/" in n and n.endswith(".bin"))[::step]
os.makedirs(f"velo{seq}",exist_ok=True)
def get(chunk):
    z=RemoteZip(U)
    for n in chunk:
        out=f"velo{seq}/"+os.path.basename(n)
        if not os.path.exists(out): open(out,"wb").write(z.read(n))
chunks=[names[i::6] for i in range(6)]
t=time.time()
with ThreadPoolExecutor(6) as ex: list(ex.map(get,chunks))
print("done",len(names),time.time()-t)
