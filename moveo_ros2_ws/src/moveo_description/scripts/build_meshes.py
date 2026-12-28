#!/usr/bin/env python3
"""Buat mesh per link dan inertials.yaml dari STL resmi BCN3D Moveo.

    python3 -m venv --system-site-packages ~/.venvs/moveo
    ~/.venvs/moveo/bin/pip install trimesh networkx scipy shapely fast_simplification python-fcl pyyaml
    ~/.venvs/moveo/bin/python scripts/build_meshes.py /path/ke/BCN3D-Moveo

Hasilnya sudah ada di repo. Jalankan lagi hanya bila part, massa, atau fill berubah.
Di akhir, model collision diuji pada seluruh rentang joint. Script gagal bila ada tabrakan.
"""
import argparse
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import trimesh
import yaml
from trimesh.collision import CollisionManager
from trimesh.transformations import rotation_matrix, translation_matrix

PKG = Path(__file__).resolve().parent.parent
PLA = 1240.0  # kg/m3
MAX_FACES = 15000  # per part visual lengan; part kecil di MT dan alas memakai SMALL
SMALL = 3000

ap = argparse.ArgumentParser()
ap.add_argument("moveo_repo", type=Path)
ap.add_argument("--fill", type=float, default=0.5, help="fraksi padat part cetak [EST]")
args = ap.parse_args()

J = yaml.safe_load((PKG / "config/joints.yaml").read_text())

# ---------------------------------------------------------------- penempatan part
# (file STL, matriks rotasi STL->link, translasi mm). Dihitung dari transformasi di
# "BCN3D Moveo assembly.SLDASM" (lihat docs/phase01_verify.py) lalu dirapikan.
c, s = np.cos(np.radians(67.5)), np.sin(np.radians(67.5))
A1, A2, A3, A4 = (f"Articulation {i}/" for i in (1, 2, 3, 4))
MT = "Machine - tool/"
YUP = [[0, 0, -1], [-1, 0, 0], [0, 1, 0]]
PARTS = {
    "base_link": [
        (A1 + "1M2.STL", [[c, 0, -s], [-s, 0, -c], [0, 1, 0]], [80 * (s - c), 80 * (s + c), 0]),
        (A1 + "1M3.STL", YUP, [37.65, -102.76, 0]),
        ("Electronics box/Box.STL", YUP, [-83.77, 143.25, 0]),
        ("Base/Potes.STL", [[-1, 0, 0], [0, 0, 1], [0, 1, 0]], [370.16, -289.92, -80]),
        ("Base/Potes.STL", [[0, 0, 1], [1, 0, 0], [0, 1, 0]], [-209.69, -289.92, -80]),
        ("Base/Potes.STL", [[1, 0, 0], [0, 0, -1], [0, 1, 0]], [-209.69, 289.92, -80]),
        ("Base/Potes.STL", YUP, [370.16, 289.92, -80])],
    "link_1": [
        (A1 + "1M1.STL", [[0, 0, -1], [1, 0, 0], [0, -1, 0]], [80, -80, 91.5]),
        (A2 + "2M1.STL", [[0, 0, 1], [1, 0, 0], [0, 1, 0]], [-80, -80, 91.5]),
        ("Cover/Tapa 2M1.STL", [[1, 0, 0], [0, -1, 0], [0, 0, -1]], [-31.5, -72, 263]),
        ("Cover/Tapa 2M1.STL", [[.5, 0, -.866025], [0, 1, 0], [.866025, 0, .5]], [11.53, 72, 188.47]),
        (A2 + "T2M1BI.stl", [[-.9911, 0, .1332], [0, 1, 0], [-.1332, 0, -.9911]], [44.636, 25.15, 123.081]),
        (A2 + "T2M1BD.stl", [[-.9911, 0, .1332], [0, 1, 0], [-.1332, 0, -.9911]], [44.636, -47.15, 123.081])],
    "link_2": [
        (A2 + "2M2H.STL", [[-1, 0, 0], [0, 1, 0], [0, 0, -1]], [60, 0, 78.52]),
        (A2 + "2M2M.STL", [[1, 0, 0], [0, -1, 0], [0, 0, -1]], [-60, 0, 78.52]),
        (A3 + "3M1.STL", [[0, 0, 1], [1, 0, 0], [0, 1, 0]], [-56.32, -69.86, 78.52]),
        ("Cover/Tapa 3M1.STL", [[-.5, 0, .866025], [0, -1, 0], [.866025, 0, .5]], [71.38, -53.8, 54.49]),
        ("Cover/Tapa 3M1.STL", [[.5, 0, .866025], [0, 1, 0], [-.866025, 0, .5]], [-108.62, 53.8, 366.26]),
        (A3 + "T3M1C.stl", [[0, -.978, -.2085], [-1, 0, 0], [0, .2085, -.978]], [1.622, -15.75, 131.576])],
    "link_3": [  # digeser 1 mm ke tengah, koreksi salah posisi di CAD
        (A3 + "3M2C.STL", [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], [-47.5, 0, 127.5]),
        (A3 + "3M2.STL", [[0, 0, -1], [0, -1, 0], [-1, 0, 0]], [47.5, 0, 127.5])],
    "link_4": [
        (A4 + "4M1.STL", [[-1, 0, 0], [0, 0, 1], [0, 1, 0]], [40.68, -45.81, -95.25]),
        ("Cover/Tapa 4M1.STL", [[-1, 0, 0], [0, 1, 0], [0, 0, -1]], [19.25, -45.4, 35]),
        ("Cover/Tapa 4M1.STL", [[-.5, 0, -.866025], [0, -1, 0], [-.866025, 0, .5]], [39.94, 45.4, -.83]),
        (A4 + "T4M1E.stl", [[.9993, 0, .0372], [0, -1, 0], [.0372, 0, -.9993]], [-19.187, -2.248, -52.449])],
    "link_5": [
        (A4 + "4M2.STL", [[-1, 0, 0], [0, 1, 0], [0, 0, -1]], [35, 0, 41]),
        (A4 + "4M2C.STL", [[1, 0, 0], [0, -1, 0], [0, 0, -1]], [-35, 0, 41])],
    "link_6": [],
    "gripper_base": [
        (MT + "Bottom Plate.STL", [[0, 1, 0], [-1, 0, 0], [0, 0, 1]], [4, 30, 0]),
        (MT + "Top Plate.STL", [[0, -1, 0], [1, 0, 0], [0, 0, 1]], [-4, -30, 0])],
    # frame gear/pivot = poros tetap, frame jari = poros di ujung gear arm
    "left_gear": [(MT + "Idol Gear.STL", [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], [3.13, 44, 15])],
    "right_gear": [(MT + "Servo Gear.STL", [[0, -1, 0], [1, 0, 0], [0, 0, 1]], [3.13, -44, -15])],
    "left_pivot": [(MT + "Pivot Arm.STL", [[0, -1, 0], [1, 0, 0], [0, 0, 1]], [3, -4, -4])],
    "right_pivot": [(MT + "Pivot Arm.STL", [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], [3, 4, 4])],
    "left_finger": [(MT + "Gripper Left.STL", [[0, -1, 0], [0, 0, -1], [1, 0, 0]], [9.57, 7.31, -7])],
    "right_finger": [(MT + "Gripper Right.STL", [[0, 1, 0], [0, 0, 1], [1, 0, 0]], [-9.57, -7.31, -7])],
}


def box(lo, hi):
    return trimesh.creation.box(bounds=[lo, hi])


def disc(r, z0, z1):
    return trimesh.creation.cylinder(radius=r, segment=[[0, 0, z0], [0, 0, z1]], sections=48)


# (massa kg, bentuk mm, ikut mesh collision?). Bodi motor [CAD], kecuali NEMA 23 memakai 112 mm [BOM].
BODIES = {
    "base_link": [(3.15, box([-194.77, -275, -16], [355.23, 275, 0]), True),     # papan 650 kg/m3 [EST]
                  (0.36, box([-21.2, -161.6, 3], [21.2, -119.2, 50]), False)],   # NEMA 17 panjang [EST]
    "link_1": [(1.5, box([-28.2, 57.25, 101.5], [28.2, 169.25, 157.9]), True),   # NEMA 23, volume x 4,2 g/cm3 [EST]
               (1.5, box([-28.2, -169.25, 101.5], [28.2, -57.25, 157.9]), True),
               (0.053, box([-4, -67, 227.5], [4, 67, 235.5]), False)],           # poros J2
    "link_2": [(0.52, box([-21, 18, 87], [21, 58.8, 129]), True),                # NEMA 17 + planetary, penjual
               (0.069, box([-4, -57, 217], [4, 57, 225]), False)],               # poros + 2 bearing J3
    "link_3": [(0.52, box([-21, -21, 45], [21, 21, 92]), False),                 # motor J4 + planetary [EST]
               (0.062, box([-10, -10, 92], [10, 10, 127]), False)],              # kopling, poros, bearing J4
    "link_4": [(0.18, box([-17.6, 4, -75.1], [17.6, 40, -39.6]), True),          # NEMA 14, motor setara
               (0.067, box([-4, -40, -4], [4, 40, 4]), False)],                  # poros + bearing J5
    "link_5": [(0.015, disc(20, 41, 46), True),                                  # spacer J6 [EST]
               (0.057, box([-14.25, -35.25, 46], [14.25, 11.25, 80]), True),     # smart servo J6
               (0.012, disc(11, 73, 80), False)],                                # bearing J6 [EST]
    "link_6": [(0.025, disc(20, 39, 45), True)],                                 # flange keluaran J6 [EST]
    "gripper_base": [(0.055, box([8.8, -16.5, 14], [51, 23.7, 58]), True)],      # servo gripper [BOM]
}

# Collision: tiap link dipotong per daerah (mm), lalu tiap potongan dijadikan convex hull,
# supaya celah garpu tidak ikut tertutup. None = tanpa batas.
N = None
CUTS = {
    "base_link": None,  # satu hull per part
    "link_1": [((N, N), (N, N), (N, 163)), ((N, N), (47.6, N), (163, N)), ((N, N), (N, -47.6), (163, N))],
    "link_2": [((N, N), (N, N), (N, 78.4)), ((N, N), (N, N), (78.4, 165)),
               ((N, N), (39.4, N), (165, N)), ((N, N), (N, -39.4), (165, N))],
    "link_3": [((N, N), (N, N), (N, 48)), ((N, N), (N, N), (48, N))],
    "link_4": [((N, N), (N, N), (N, -40)), ((N, N), (24.4, N), (-40, N)), ((N, N), (N, -24.4), (-40, N))],
    "link_5": [((N, N), (N, N), (N, 25)), ((N, N), (N, N), (25, N))],
    "gripper_base": [((3.9, N), (N, N), (N, 7)), ((3.9, N), (N, N), (7, N)),
                     ((N, -3.9), (N, N), (N, 7)), ((N, -3.9), (N, N), (7, N))],
    "left_finger": [((N, N), (N, N), (N, 35)), ((N, N), (N, N), (35, N))],
    "right_finger": [((N, N), (N, N), (N, 35)), ((N, N), (N, N), (35, N))],
}
k = np.arange(200) + 0.5  # arah merata pada bola, membatasi jumlah segitiga hull
phi, th = np.arccos(1 - 2 * k / 200), np.pi * (1 + 5 ** .5) * k
DIRS = np.vstack([np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)],
                  np.eye(3), -np.eye(3)])


def hull(mesh, region):
    m = mesh
    for ax, (lo, hi) in enumerate(region):
        for lim, sign in ((lo, 1), (hi, -1)):
            if lim is not None:
                m = m.slice_plane(np.eye(3)[ax] * lim, np.eye(3)[ax] * sign)
    if len(m.vertices) < 4:
        return None
    return trimesh.convex.convex_hull(m.vertices[np.unique((m.vertices @ DIRS.T).argmax(0))])


def inertial(items):
    """[(massa kg, mesh meter)] -> massa, COM, inersia di COM; bodi homogen."""
    out = []
    for mass, m in items:
        m = m.copy()
        m.density = mass / m.volume
        out.append((mass, m.center_mass, m.moment_inertia))
    M = sum(o[0] for o in out)
    com = sum(o[0] * o[1] for o in out) / M
    I = sum(i + m * ((d := x - com) @ d * np.eye(3) - np.outer(d, d)) for m, x, i in out)
    ev = np.linalg.eigvalsh(I)
    assert ev[0] > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-6), f"inersia tidak fisik: {ev}"
    return {"mass": round(float(M), 5), "xyz": [round(float(v), 5) for v in com],
            **{n: float(f"{I[a, b]:.4e}") for n, a, b in
               (("ixx", 0, 0), ("ixy", 0, 1), ("ixz", 0, 2), ("iyy", 1, 1), ("iyz", 1, 2), ("izz", 2, 2))}}


def build(link):
    printed, visual = [], []
    for f, R, t in PARTS[link]:
        m = trimesh.load(args.moveo_repo / "STL files" / f)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, t
        assert np.linalg.det(T[:3, :3]) > 0.99, f"{f}: rotasi tidak valid"
        m.apply_transform(T)
        printed.append(m)
        limit = MAX_FACES if f.startswith("Articulation") else SMALL
        visual.append(m.simplify_quadric_decimation(face_count=limit) if len(m.faces) > limit else m)
    bodies = BODIES.get(link, [])
    if visual:
        trimesh.util.concatenate(visual).apply_scale(1e-3).export(PKG / f"meshes/visual/{link}.stl")
    if bodies:
        trimesh.util.concatenate([b for _, b, _ in bodies]).apply_scale(1e-3).export(
            PKG / f"meshes/visual/{link}_hardware.stl")

    regions = CUTS.get(link, [((N, N),) * 3])
    if regions is None:
        pieces = [hull(m, ((N, N),) * 3) for m in printed]
    else:
        joined = trimesh.util.concatenate(printed) if printed else None
        pieces = [hull(joined, r) for r in regions] if joined is not None else []
    pieces = [p for p in pieces if p is not None] + [b for _, b, col in bodies if col]
    pieces = [p.copy().apply_scale(1e-3) for p in pieces]
    trimesh.util.concatenate(pieces).export(PKG / f"meshes/collision/{link}.stl")

    items = [(m.volume * 1e-9 * PLA * args.fill, m.copy().apply_scale(1e-3)) for m in printed]
    items += [(mass, b.copy().apply_scale(1e-3)) for mass, b, _ in bodies]
    return link, inertial(items), pieces, sum(len(v.faces) for v in visual)


# ---------------------------------------------------------------- uji tabrakan model
CHAIN = ["base_link"] + [f"link_{i}" for i in range(1, 7)]
JN = [f"joint_{i}" for i in range(1, 7)]
TOOL = ["gripper_base", "left_gear", "right_gear", "left_pivot", "right_pivot", "left_finger", "right_finger"]


def poses(q, g=0.0):
    T, out = np.eye(4), {"base_link": np.eye(4)}
    for n, link, a in zip(JN, CHAIN[1:], q):
        T = T @ translation_matrix(J[n]["xyz"]) @ rotation_matrix(a, J[n]["axis"])
        out[link] = T
    B = out["gripper_base"] = T @ translation_matrix(J["tool0"]["xyz"])
    for side, sg in (("left", 1), ("right", -1)):
        G = B @ translation_matrix([0, sg * .014, .024]) @ rotation_matrix(sg * g, [1, 0, 0])
        out[f"{side}_gear"] = G
        out[f"{side}_pivot"] = B @ translation_matrix([0, sg * .007, .044]) @ rotation_matrix(sg * g, [1, 0, 0])
        out[f"{side}_finger"] = G @ translation_matrix([0, sg * .04, 0]) @ rotation_matrix(-sg * g, [1, 0, 0])
    return out


managers = {}


def hits(q, pairs, g=0.0):
    P = poses(q, g)
    for link in {x for p in pairs for x in p}:
        for name in managers[link]._objs:
            managers[link].set_transform(name, P[link])
    return [p for p in pairs if managers[p[0]].in_collision_other(managers[p[1]])]


# base_link-link_1: 1M1 memang menumpu pada rol di atas 1M2. link_5-link_6-gripper_base: saling menempel.
ARM_PAIRS = [(a, b) for x, a in enumerate(CHAIN + TOOL) for y, b in enumerate(CHAIN + TOOL)
             if x < y and not {a, b} <= set(TOOL) and (a, b) not in
             (("base_link", "link_1"), ("link_5", "link_6"), ("link_6", "gripper_base"))]
GRIP_PAIRS = [("left_finger", "right_finger"), ("gripper_base", "left_finger"),
              ("gripper_base", "right_finger"), ("left_pivot", "right_pivot")]


def sweep(joint):
    """Satu joint sepanjang rentangnya, joint lain di pose nol."""
    out = []
    for a in np.linspace(J[joint]["lower"], J[joint]["upper"], 41):
        q = np.zeros(6)
        if joint == "gripper_joint":
            h = hits(q, GRIP_PAIRS, a)
        else:
            q[JN.index(joint)] = a
            h = hits(q, ARM_PAIRS)
        out += [(joint, round(float(np.degrees(a))), x) for x in h]
    return out


if __name__ == "__main__":
    with Pool(6) as pool:
        built = pool.map(build, PARTS, chunksize=1)
    for link, inert, pieces, nvis in built:
        print(f"{link:13s} {inert['mass']:.3f} kg  visual {nvis:6d}  collision "
              f"{sum(len(p.faces) for p in pieces):5d} segitiga / {len(pieces)} bagian")
        managers[link] = CollisionManager()
        for i, p in enumerate(pieces):
            managers[link].add_object(str(i), p)
    (PKG / "config/inertials.yaml").write_text(
        f"# DIBUAT OLEH scripts/build_meshes.py, jangan diedit. fill={args.fill}, PLA {PLA:.0f} kg/m3 [EST].\n"
        "# kg, m, kg·m2. Inersia di COM, sejajar frame link.\n" + yaml.safe_dump({b[0]: b[1] for b in built}, sort_keys=False))
    with Pool(6) as pool:  # fork: managers ikut tersalin
        fails = sum(pool.map(sweep, JN + ["gripper_joint"], chunksize=1), [])
    for key in sorted({(f[0], f[2]) for f in fails}):
        deg = [f[1] for f in fails if (f[0], f[2]) == key]
        print("TABRAKAN", *key, f"{min(deg)}..{max(deg)} derajat, {len(deg)} titik")
    assert not fails, f"{len(fails)} tabrakan di dalam rentang joint"
    print("Model collision bebas tabrakan di seluruh rentang tiap joint")
