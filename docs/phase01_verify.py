#!/usr/bin/env python3
"""Verifikasi angka PHASE 01 langsung dari file CAD/STL resmi BCN3D Moveo.

    git clone --depth 1 https://github.com/BCN3D/BCN3D-Moveo.git
    python3 docs/phase01_verify.py ./BCN3D-Moveo        # butuh: numpy, olefile

Gagal (AssertionError) bila sumbu, jarak link, atau jumlah gigi tidak sesuai dokumen.
"""
import sys, zlib
import xml.etree.ElementTree as ET
import numpy as np
import olefile

REPO = sys.argv[1] if len(sys.argv) > 1 else "BCN3D-Moveo"
np.set_printoptions(precision=3, suppress=True)


def component_poses():
    """Ratakan component tree SolidWorks -> {path: (origin_mm, R)}; baris R = sumbu lokal di dunia."""
    raw = olefile.OleFileIO(f"{REPO}/CAD files/BCN3D Moveo assembly.SLDASM") \
        .openstream("swXmlContents/COMPINSTANCETREE__ZLB").read()
    for off in range(64):  # header biner pendek sebelum data zlib
        for wbits in (15, -15):
            try:
                xml = zlib.decompressobj(wbits).decompress(raw[off:])
            except zlib.error:
                continue
            if b"<swSolidWorks" in xml[:200]:
                break
        else:
            continue
        break
    else:
        raise RuntimeError("component tree tidak bisa didekompresi")
    root = ET.fromstring(xml.decode("utf8").replace('xmlns="http://www.solidworks.com/sw2003/schema"', ""))
    models = {m.get("id"): m for m in root.iter("swModel")}
    poses = {}

    def walk(mid, T, path):
        for r in models[mid].findall("swReference"):
            W = np.array(r.get("swTransform").split(), float).reshape(4, 4) @ T  # konvensi vektor baris
            name = f"{path}/{r.get('swName')}-{r.get('swReferenceNumber')}"
            poses[name] = (W[3, :3] * 1000, W[:3, :3])
            walk(r.get("swModelRef"), W, name)

    walk(next(i for i, m in models.items() if m.get("swName") == "BCN3D Moveo assembly"), np.eye(4), "")
    return poses


def axis(poses, comp, row):
    p, R = poses[comp]
    return p, R[row] / np.linalg.norm(R[row])


def relation(a, b):
    """Sudut [deg], jarak terpendek [mm], dan titik kaki pada sumbu a."""
    (p, d), (q, e) = a, b
    c = np.cross(d, e)
    s = np.linalg.norm(c)
    if s < 1e-6:
        w = q - p
        return 0.0, np.linalg.norm(w - (w @ d) * d), None
    n = c / s
    t = np.linalg.solve(np.array([d, -e, n]).T, q - p)
    return np.degrees(np.arctan2(s, abs(d @ e))), abs((q - p) @ n), p + t[0] * d


def tooth_count(stl, height, center, r_thr):
    """360 / jarak sudut antar-gigi pada irisan y=height (tahan terhadap sektor tanpa gigi)."""
    b = np.fromfile(f"{REPO}/STL files/{stl}", np.uint8)
    n = int(b[80:84].view("<u4")[0])
    t = b[84:84 + 50 * n].reshape(n, 50)[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(float)
    d = t[:, :, 1] - height
    segs = []
    for tri, h in zip(t, d):
        if h.min() < 0 < h.max():
            q = [tri[i] + (tri[j] - tri[i]) * h[i] / (h[i] - h[j])
                 for i, j in ((0, 1), (1, 2), (2, 0)) if h[i] * h[j] < 0]
            if len(q) == 2:
                segs.append(q)
    s = np.array(segs)[:, :, [0, 2]] - np.array(center)
    pts = (s[:, :1] + (s[:, 1:] - s[:, :1]) * np.linspace(0, 1, 60)[None, :, None]).reshape(-1, 2)
    N = 7200
    prof = np.zeros(N)
    np.maximum.at(prof, ((np.arctan2(pts[:, 1], pts[:, 0]) / (2 * np.pi) % 1) * N).astype(int), np.hypot(*pts.T))
    rises = np.where(np.diff(((prof > r_thr) & (prof < r_thr + 3)).astype(int)) == 1)[0] / N * 360
    gap = np.diff(rises)
    med = np.median(gap)
    good = gap[abs(gap - med) < 0.1 * med]
    return 360 / good.mean(), len(good)


def near(name, got, want, tol=0.02):
    print(f"  {name:34s} {got:9.3f}  (dokumen {want})")
    assert abs(got - want) <= tol, f"{name}: {got} != {want}"


P = component_poses()
J = {"J1": axis(P, "/Rotary Plate-1/8mm Bearing-1", 0),
     "J2": axis(P, "/2M1 assembly-2/Smooth bar 8mm x 140mm-1", 1),
     "J3": axis(P, "/3M1-1/Smooth bar 8mm x 121mm-1", 1),
     "J4": axis(P, "/3M2-1/Smooth bar 8mm x 50mm-1", 1),
     "J5": axis(P, "/4M-1/Barra llisa 8mm x 80mm-1", 1)}

print("Relasi sumbu:")
ang12, d12, shoulder = relation(J["J1"], J["J2"])
ang23, d23, _ = relation(J["J2"], J["J3"])
ang34, d34, elbow = relation(J["J3"], J["J4"])
ang45, d45, wrist = relation(J["J4"], J["J5"])
for n, got, want in (("J1-J2 sudut", ang12, 90), ("J1-J2 jarak", d12, 0), ("J2-J3 sudut", ang23, 0),
                     ("J2-J3 jarak (L2)", d23, 221.12), ("J3-J4 sudut", ang34, 90), ("J3-J4 jarak", d34, 0),
                     ("J4-J5 sudut", ang45, 90), ("J4-J5 jarak", d45, 0)):
    near(n, got, want)
wood_top = P["/Base assembly-1/Base fusta-1"][0][1] + 16
near("tinggi J2 di atas papan", shoulder[1] - wood_top, 231.50)
near("elbow-wrist center (L3)", np.linalg.norm(wrist - elbow), 223.00)
near("offset lateral forearm (artefak)", (elbow - shoulder) @ J["J2"][1], 1.0)

print("Gripper terhadap wrist center:")
o, R = P["/4M-1/Gripper B Assembly-1/Top Plate C-1"]
near("arah tool tegak lurus J5", abs(R[2] @ J["J5"][1]), 0, 1e-3)
near("ujung pelat gripper", (o - wrist) @ R[2], 90.0)
near("flange 4M2 (90 - 49 pelat)", (o - wrist) @ R[2] - 49, 41.0)

print("FK rantai usulan (bagian 7) pada sudut pose CAD:")


def rot(ax, deg):
    c, s_ = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]] if ax == "y" else [[c, -s_, 0], [s_, c, 0], [0, 0, 1]])


def fk(q2, q3, q4, q5, lateral=0.0):
    """Titik elbow, wrist center, dan arah tool; J1 = 0; mm."""
    R2 = rot("y", q2)
    R3 = R2 @ rot("y", q3)
    e = np.array([0, 0, 231.5]) + R2 @ [0, 0, 221.12]
    return e, e + R3 @ [0, lateral, 223.0], R3 @ rot("z", q4) @ rot("y", q5) @ [0, 0, 1]


Y = -J["J2"][1]  # frame ROS: Z = atas CAD, Y = sumbu J2, X = depan
Z = np.array([0, 1.0, 0])
to_ros = np.array([np.cross(Y, Z), Y, Z])
base = np.array([shoulder[0], wood_top, shoulder[2]])
mid_elbow = elbow - ((elbow - shoulder) @ Y) * Y  # buang komponen sepanjang sumbu J3
cad_elbow, cad_wrist, cad_tool = to_ros @ (mid_elbow - base), to_ros @ (wrist - base), to_ros @ R[2]
Q = (42.488, 26.782, 8.171, 52.768)
e, w_off, tool = fk(*Q, lateral=-1.0)
near("selisih elbow", np.linalg.norm(e - cad_elbow), 0, 0.01)
near("selisih wrist, lateral 1 mm", np.linalg.norm(w_off - cad_wrist), 0, 0.01)
near("selisih arah tool", np.linalg.norm(tool - cad_tool), 0, 1e-3)
near("selisih wrist, model usulan", np.linalg.norm(fk(*Q)[1] - cad_wrist), 1.0, 0.01)

print("Gigi roda (T5):")
for n, f, h, c, r, want in (("J1 1M1", "Articulation 1/1M1.STL", 12.76, (80, 80), 74.5, 101),
                            ("J2 2M2H", "Articulation 2/2M2H.STL", 41.0, (60, 78.52), 56.0, 77),
                            ("J3 3M2C", "Articulation 3/3M2C.STL", 24.0, (127.5, 47.5), 43.5, 61),
                            ("J5 4M2C", "Articulation 4/4M2C.STL", 14.8, (35, 41), 31.0, 45)):
    got, k = tooth_count(f, h, c, r)
    near(f"{n} ({k} jarak gigi)", got, want, 0.2)
print("SEMUA CEK LULUS")
