"""Go2 simulation: reverse revisit retrieval and offline horizontal pose graph."""

import argparse, csv, struct
from pathlib import Path
from functools import lru_cache
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, Slerp
from scipy.sparse import csr_matrix
from scipy.sparse.linalg import spsolve

base = np.array(
    [
        [-0.9655122329340933, 0.0, 0.26035769252054225, 0.28945],
        [0.0, 1.0, 0.0, 0.0],
        [-0.26035769252054225, 0.0, -0.9655122329340933, -0.046825],
        [0.0, 0.0, 0.0, 1.0],
    ]
)
E = np.array(
    [
        [-0.004590950586711939, -0.9901801048540347, -0.13972216403979346, -0.050233],
        [0.9985683180969721, 0.002907037320509953, -0.053412201106124574, 0.032472],
        [0.053293876437113315, -0.13976733912209155, 0.9887491358524849, 0.161842],
        [0.0, 0.0, 0.0, 1.0],
    ]
)
bodyE = np.array(
    [
        [-0.9655122329340933, 0.0, 0.26035769252054225, 0.31501999999999997],
        [0.0, 1.0, 0.0, 0.0],
        [-0.26035769252054225, 0.0, -0.9655122329340933, -0.089145],
        [0.0, 0.0, 0.0, 1.0],
    ]
)


def mat(a):
    x = np.tile(np.eye(4), (len(a), 1, 1))
    x[:, :3, 3] = a[:, :3]
    x[:, :3, :3] = Rot.from_quat(a[:, 3:7]).as_matrix()
    return x


def dead(legs, t, x):
    a = np.loadtxt(legs, delimiter=",", skiprows=1, usecols=[0, 1, 9, 10, 11])
    a = a[(a[:, 1] == 1) & np.isfinite(a).all(1)]
    a[:, 0] *= 1e-9
    Rb = (x @ np.linalg.inv(base))[:, :3, :3]
    arm = Rb @ base[:3, 3]
    s = np.zeros((len(t), 3))
    for i in range(1, len(t)):
        b = a[(a[:, 0] > t[i - 1]) & (a[:, 0] <= t[i])]
        if len(b) < 30 * (t[i] - t[i - 1]):
            s[i] = s[i - 1] + x[i, :3, 3] - x[i - 1, :3, 3]
            continue
        r = Slerp(t[i - 1 : i + 1], Rot.from_matrix(Rb[i - 1 : i + 1]))(b[:, 0])
        s[i] = (
            s[i - 1]
            + r.apply(b[:, 2:]).mean(0) * (t[i] - t[i - 1])
            + arm[i]
            - arm[i - 1]
        )
    return s


def solve(z, edges):
    t, X, U, k = [z[w] for w in ("t", "X", "U", "k")]
    if not edges:
        return t, X
    eye = np.eye(len(k))
    d = np.zeros((len(k), 2))
    for _ in range(5):
        rows = list(np.diff(eye, axis=0) / 0.035)
        b = [np.zeros(2) for _ in rows]
        for i, j, r in edges:
            w = (
                np.sqrt(min(1, 0.22 / max(1e-8, np.linalg.norm(d[j] - d[i] - r))))
                / 0.14
            )
            rows.append((eye[j] - eye[i]) * w)
            b.append(r * w)
        C = csr_matrix(np.array(rows)[:, 1:])
        d[1:] = spsolve(C.T @ C, C.T @ b)
    y = X.copy()
    y[:, :3, 3] += np.stack([np.interp(t, k, r) for r in d.T], axis=1) @ U[:2, :3]
    return t, y


def read_cloud(file):
    times = []
    clouds = []
    with open(file, "rb") as f:
        while buf := f.read(20):
            _, e, num = struct.unpack("<qqI", buf)
            cloud = np.frombuffer(f.read(24 * num), "<f4").reshape(-1, 6)[:, :3]
            times.append(e * 1e-9)
            clouds.append(cloud[np.isfinite(cloud).all(axis=1)])
    return np.array(times), clouds


def retrieve(d, legs, file, phase=0):
    """Rebuild candidates from estimated poses, point clouds and body velocities only."""
    a = np.loadtxt(
        d / "scans.csv", delimiter=",", skiprows=1, usecols=[0, *range(21, 28)]
    )
    t = a[:, 0]
    X = mat(a[:, 1:]) @ E
    g = np.loadtxt(d / "tilt.csv", delimiter=",", skiprows=1, max_rows=1)[4:7]
    g /= np.linalg.norm(g)
    u = np.cross(g, [0, 1, 0])
    u /= np.linalg.norm(u)
    U = np.eye(4)
    U[:3, :3] = [u, np.cross(g, u), g]
    x = U @ X
    q, c = read_cloud(file)
    idx = q.searchsorted(t - 1e-6)
    assert max(abs(q[idx] - t)) < 1e-5
    ix = np.unique(t.searchsorted(np.arange(t[0], t[-1], 1.0)))
    ix = np.unique(np.r_[ix, len(t) - 1])
    k = t[ix]
    a = x[ix]
    p = a[:, :2, 3]
    h = (a @ np.linalg.inv(base))[:, :2, 0]
    s = dead(legs, k, a)[:, :2] + p[0]

    @lru_cache(None)
    def cloud(i):
        blocks = []
        for w in range(max(0, ix[i] - 7), ix[i] + 1, 3):
            z = c[idx[w]]
            z = z[np.linalg.norm(z, axis=1) < 12]
            blocks.append(z @ x[w, :3, :3].T + x[w, :3, 3])
        z = np.vstack(blocks)
        return z[np.unique(np.floor(z / 0.14), axis=0, return_index=True)[1]]

    rows = []
    for j in range(phase, len(k), 2):
        idxs = np.where(((k[j] - k) >= 29.999999) & (h @ h[j] < -0.8))[0]
        if not len(idxs):
            continue
        ds = np.linalg.norm(s[idxs] - s[j], axis=1)
        i = idxs[ds.argmin()]
        if ds.min() > 1.1:
            continue
        shift = s[j] - s[i] - p[j] + p[i]
        init = shift.copy()
        z = cloud(j)
        b = cloud(i)
        tree = cKDTree(b)
        for _ in range(6):
            dist, v = tree.query(z + np.r_[shift, 0], distance_upper_bound=0.38)
            ok = np.isfinite(dist)
            if sum(ok) < 100:
                break
            shift += np.median(b[v[ok], :2] - z[ok, :2] - shift, axis=0)
        good = (
            sum(ok) >= 100
            and ok.mean() >= 0.36
            and np.median(dist[ok]) < 0.19
            and np.linalg.norm(shift - init) < 0.3
        )
        rows.append(
            dict(i=i, j=j, dx=shift[0], dy=shift[1], icp=int(good), sep=ds.min())
        )
    return dict(t=t, X=X, k=k, U=U, x=a), rows


def confirm(k, rows, phase=0, mode="guard"):
    """A prior match can be confirmed later. Edges retain their measurement times."""
    past = []
    chosen = {}
    for r in rows:
        i, j = int(r["i"]), int(r["j"])
        if j % 2 != phase or not int(r["icp"]) or float(r["sep"]) > 1.1:
            continue
        s = np.array([r["dx"], r["dy"]], float)
        if mode == "guard" and np.linalg.norm(s) > 2.5:
            continue
        if mode == "gate":
            chosen[j] = (i, j, s)
        for w, l, v in past[-3:]:
            if (
                0 < k[j] - k[l] < 4
                and np.linalg.norm(v - s) < 0.24
                and -1.15 <= k[w] - k[i] < 5
            ):
                chosen[j] = (i, j, s)
                chosen[l] = (w, l, v)
        past.append((i, j, s))
    return [chosen[j] for j in sorted(chosen)]


def export(d, legs, file, out, phase):
    z, rows = retrieve(d, legs, file, phase)
    edges = confirm(z["k"], rows, phase)
    t, x = solve(z, edges)
    out.mkdir(parents=True, exist_ok=True)
    np.savez(out / "poses.npz", **z, final=x)
    np.savetxt(
        out / "trajectory.txt",
        np.c_[t, x[:, :3, 3], Rot.from_matrix(x[:, :3, :3]).as_quat()],
    )
    with (out / "edges.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(["history_s", "query_s", "dx_m", "dy_m"])
        for i, j, r in edges:
            w.writerow([z["k"][i], z["k"][j], *r])
    return len(rows), len(edges)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ["estimate", "legs", "cloud", "output"]:
        parser.add_argument(name, type=Path)
    parser.add_argument("--phase", choices=[0, 1], type=int, default=0)
    args = parser.parse_args()
    print(
        "Candidates and edges",
        export(args.estimate, args.legs, args.cloud, args.output, args.phase),
    )
