import cv2, sqlite3, numpy as np, json, os, struct, re
from pathlib import Path
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, CameraInfo
from rclpy.serialization import deserialize_message

cv2.setNumThreads(1)
import sys

n = sys.argv[1]
d = Path("stream") / n
f = Path("runs") / n
for k in ["imu", "depth", "rgb"]:
    (d / k).mkdir(parents=True, exist_ok=True)
leg = np.loadtxt(Path("data/features") / n / "legs.csv", delimiter=",", skiprows=1)
leg = leg[(leg[:, 1] == 1) & np.isfinite(leg[:, 9:12]).all(1)]
a = []
with open(Path("inputs") / (n + "_l1") / "leg_inputs.bin", "rb") as b:
    while z := b.read(13):
        t, k, n = struct.unpack("<qBI", z)
        v = b.read(n)
        if not k:
            a.append(
                [
                    t,
                    *struct.unpack_from("<3d", v, len(v) - 96),
                    *struct.unpack_from("<3d", v, len(v) - 192),
                ]
            )
a = np.array(a)
for k, x in [("imu", a), ("odom", np.c_[leg[:, 0], leg[:, 9:15]])]:
    assert min(np.diff(x[:, 0])) > 0
    np.savetxt(
        d / "imu" / (k + ".txt"),
        np.c_[x[:, 0] / 1e6, x[:, 1:]],
        delimiter=",",
        fmt="%.10f",
    )
R = Rotation.identity()
p = np.zeros(3)
out = []
for i in range(1, len(leg)):
    dt = (leg[i, 0] - leg[i - 1, 0]) * 1e-9
    R = R * Rotation.from_rotvec(leg[i, 12:15] * dt)
    p += R.apply(leg[i, 9:12]) * dt
    out.append([leg[i, 0] * 1e-9, *p, *R.as_quat()])
np.savetxt(d / "dead.txt", out)
db = sqlite3.connect("file:" + str(f / "raw/raw_0.db3") + "?mode=ro", uri=True)
times = {"rgb": set(), "depth": set()}
rat = {}
info = {}
for name, idx in db.execute("select name,id from topics where name like '/camera/%'"):
    k = "rgb" if "preview" in name else "depth"
    for (b,) in db.execute("select data from messages where topic_id=?", (idx,)):
        if "info" in name:
            m = deserialize_message(b, CameraInfo)
            info[k] = m.k.tolist()
            break
        s, ns = struct.unpack_from("<iI", b, 4)
        t = s * 10**9 + ns
        if t <= max(leg[0, 0], a[0, 0]) + 2e8 or t >= min(leg[-1, 0], a[-1, 0]) - 2e8:
            continue
        m = deserialize_message(b, Image)
        if k == "rgb":
            im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            assert m.encoding in ["bgr8", "rgb8"]
            if m.encoding == "rgb8":
                im = im[:, :, ::-1]
        else:
            assert m.encoding == "32FC1", m.encoding
            x = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
            ok = np.isfinite(x) & (x >= 0.2) & (x <= 8)
            rat[t] = ok.mean()
            im = np.where(ok, x * 1000, 0).round().astype("u2")
        assert cv2.imwrite(
            str(d / k / f"{t}.png"), im, [cv2.IMWRITE_PNG_COMPRESSION, 1]
        )
        times[k].add(t)
tt = sorted(times["rgb"] & times["depth"])
(d / "assoc.txt").write_text(
    "".join(f"{t/1e6:.6f} rgb/{t}.png depth/{t}.png\n" for t in tt)
)
assert np.allclose(info["rgb"], info["depth"])
tf = json.load(open(f / "tf.json"))


def T(k):
    z = tf[k]
    r = np.eye(4)
    r[:3, 3] = z[1:4]
    r[:3, :3] = Rotation.from_quat(z[4:]).as_matrix()
    return r


b = np.linalg.inv(T("imu")) @ T("camera_link") @ T("camera_depth_optical_frame")
y = (
    Path(os.environ["GEOFLOW_ROS"]) / "config/go2_op_icp_lidar_parking.yaml"
).read_text()
q = info["depth"]
for k, v in {
    "Camera1.fx": q[0],
    "Camera1.fy": q[4],
    "Camera1.cx": q[2],
    "Camera1.cy": q[5],
    "Camera.height": 360,
    "Camera.fps": 15,
    "Camera.RGB": 0,
    "IMU.Frequency": "500.0",
}.items():
    y = re.sub("(?m)^" + re.escape(k) + ": .*", k + ": " + str(v), y)
for k, m in [("IMU.T_b_c1", b), ("T_odom_w", b[:3, :3].T)]:
    y = re.sub(
        "(" + re.escape(k) + r": !!opencv-matrix.*?data: )\[.*?\]",
        lambda a: a[1] + str(m.flatten().tolist()),
        y,
        flags=re.S,
    )
for v in [0, 1]:
    (d / f"{v}.yaml").write_text(
        y.replace("UseICP: 0", "UseICP: 1").replace(
            "UseRobotOdom: 1", "UseRobotOdom: " + str(v)
        )
        + "\nUseViewer: 0\n"
    )
z = dict(
    rgb=len(times["rgb"]),
    depth=len(times["depth"]),
    pairs=len(tt),
    valid=np.mean([rat[t] for t in tt]),
    gap_ms=max(np.diff(tt)) / 1e6,
    imu=len(a),
    imu_gap_ms=max(np.diff(a[:, 0])) / 1e6,
    leg=len(leg),
    camera=info,
    extrinsic=b.tolist(),
)
print(z)
(d / "audit.json").write_text(json.dumps(z))
