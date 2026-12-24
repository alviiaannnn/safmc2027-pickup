"""Dari piksel ke milimeter: model lensa FPV, posisi clip dari 4 sudutnya, dan gerak drone dari lantai.

Model lensa: fisheye ekuidistan (sudut sebanding jarak piksel dari pusat). Tinggi, tunduk, dan sudut pandang ada di config.json.
Kerangka kamera: x maju, y kiri, dari titik lantai di bawah kamera, mm. Gambar 1280x720.
"""
import math
import cv2, numpy as np

LEBAR, TINGGI = 21., 51.                     # muka binder clip Joyko No. 260, mm
SUDUT = np.array([(LEBAR / 2, TINGGI / 2), (-LEBAR / 2, TINGGI / 2), (-LEBAR / 2, -TINGGI / 2), (LEBAR / 2, -TINGGI / 2)])   # (kiri, atas): kiri-atas, kanan-atas, kanan-bawah, kiri-bawah
SKALA = np.array([50., 50., .3, 14., .15, .06]); BOBOT = np.array([0., 0., .15, 1., 1., 1.])      # langkah & prior: x, y, yaw, beda tinggi, condong, guling


class Kamera:
    def __init__(s, cfg):
        k = cfg["kamera"]; s.f = 1280 / math.radians(k["fov_deg"]); s.c = np.array(k["pusat_px"], float); s.h = k["tinggi_mm"]; p = math.radians(k["tunduk_deg"]); s.cp, s.sp = math.cos(p), math.sin(p)
        s.z0 = cfg["clip"]["tinggi_pusat_mm"]; s.horizon = s.c[1] - s.f * p

    def piksel(s, X):                        # titik 3D (x maju, y kiri, tinggi) -> piksel
        X = np.asarray(X, float); f, l, d = X[..., 0], X[..., 1], s.h - X[..., 2]; x, y, z = -l, d * s.cp - f * s.sp, f * s.cp + d * s.sp; r = np.hypot(x, y) + 1e-9; t = s.f * np.arctan2(r, z) / r
        return np.stack([s.c[0] + t * x, s.c[1] + t * y], -1)

    def sinar(s, u):                         # piksel -> arah (maju, kiri, turun)
        d = np.asarray(u, float) - s.c; r = np.hypot(d[..., 0], d[..., 1]) + 1e-9; t = r / s.f; q = np.sin(t) / r; x, y, z = q * d[..., 0], q * d[..., 1], np.cos(t)
        return np.stack([z * s.cp - y * s.sp, -x, z * s.sp + y * s.cp], -1)

    def datar(s, u, z=0.):                   # piksel -> titik di bidang setinggi z mm dari lantai (jauh sekali bila di atas horizon)
        v = s.sinar(u); k = (s.h - z) / np.maximum(v[..., 2], .02); return v[..., :2] * k[..., None]

    # ------------------------------------------------------------ posisi clip
    def muka(s, p):                          # pose (..., 6) -> 4 sudut 3D (..., 4, 3)
        p = np.asarray(p, float)[..., None, :]; w, a, b = p[..., 2], p[..., 4], p[..., 5]; l, t = SUDUT[:, 0], SUDUT[:, 1]; y, z = l * np.cos(b) - t * np.sin(b), l * np.sin(b) + t * np.cos(b); x, z, c, n = z * np.sin(a), z * np.cos(a), np.cos(w), np.sin(w)
        return np.stack([p[..., 0] + c * x - n * y, p[..., 1] + n * x + c * y, z + s.z0 + p[..., 3]], -1)

    def kasar(s, q):
        """Posisi cepat tanpa sudut, dari tinggi kotak (clip = 51 mm): (x, y, tinggi sisi bawah clip dari lantai)."""
        a, b = s.sinar((q[0] + q[1]) / 2), s.sinar((q[2] + q[3]) / 2); n = math.hypot(b[0], b[1]); b = b / n; r = TINGGI / max(b[2] - a[2] / math.hypot(a[0], a[1]), 1e-3); return float(r * b[0]), float(r * b[1]), float(s.h - r * b[2])

    def pose(s, q, n=10):
        """4 sudut -> (pose 6 angka: x, y, yaw, beda tinggi, condong, guling; sisa terbesar px). Kuadrat terkecil dari 3 tebakan yaw sekaligus."""
        q = np.asarray(q, float); x, y, _ = s.kasar(q); P = np.array([[x, y, math.atan2(y, x) + o, 0., 0., 0.] for o in (0., .5, -.5)]); E = np.vstack([np.zeros(6), np.eye(6)]) * SKALA * 1e-3; lam = np.full(3, 1e-2); cb = np.full(3, np.inf); Pb = P.copy(); A, B = np.zeros((3, 6, 6)), np.zeros((3, 6))
        for _ in range(n):
            Z = P[:, None] + E; r = np.concatenate([(s.piksel(s.muka(Z)) - q).reshape(3, 7, 8), BOBOT * Z / SKALA], -1); c = (r[:, 0] ** 2).sum(1); ok = c < cb; J = (r[ok, 1:] - r[ok, :1]) / 1e-3
            A[ok], B[ok] = J @ J.transpose(0, 2, 1), -(J @ r[ok, 0, :, None])[..., 0]; Pb[ok], cb[ok] = P[ok], c[ok]; lam = np.where(ok, lam * .2, lam * 8); P = Pb + np.linalg.solve(A + (lam[:, None] * (np.einsum("nii->ni", A) + 1e-6))[..., None] * np.eye(6), B[..., None])[..., 0] * SKALA
        p = Pb[cb.argmin()]; return p, float(np.abs(s.piksel(s.muka(p)) - q).max())


def rapikan(g, q):
    """Geser tiap sisi kotak ke tepi gelap-terang terdekat (ketelitian di bawah 1 piksel). g: gambar abu-abu float32."""
    q = np.asarray(q, float); c = q.mean(0); L = []; s = .10 * max(np.linalg.norm(q[0] - q[3]), np.linalg.norm(q[1] - q[2])) + 1.5; s = min(s, .3 * min(np.linalg.norm(q[1] - q[0]), np.linalg.norm(q[2] - q[3])) + 1.5, 12.); S = np.linspace(-s, s, 25); n_ok = 0
    for i in range(4):
        a, b = q[i], q[(i + 1) % 4]; l = np.linalg.norm(b - a); d = (b - a) / max(l, 1e-6); n = np.array([d[1], -d[0]]); n = n if n @ (a - c) > 0 else -n; M = (a + np.linspace(.12, .88, 24)[:, None] * (b - a))[:, None] + S[None, :, None] * n
        v = cv2.GaussianBlur(cv2.remap(g, M[..., 0].astype(np.float32), M[..., 1].astype(np.float32), 1, borderMode=cv2.BORDER_REPLICATE), (3, 3), .8); gr = np.gradient(v, axis=1) / (S[1] - S[0]) * np.exp(-.5 * (S / s) ** 2); j = gr.argmax(1); k = gr[np.arange(24), j] > 4
        if k.sum() < 10: L.append((a, d)); continue
        P = (M[np.arange(24), j])[k]; n_ok += 1
        for _ in range(3): m = P.mean(0); u = np.linalg.svd(P - m)[2][0]; e = np.abs((P - m) @ [u[1], -u[0]]); P = P[e <= max(.6, 1.5 * np.median(e))]
        L.append((P.mean(0), np.linalg.svd(P - P.mean(0))[2][0]))
    X = q.copy()
    for i in range(4):
        (p, u), (r, w) = L[i - 1], L[i]; A = np.array([u, -w]).T
        if abs(np.linalg.det(A)) > .2: x = p + np.linalg.solve(A, r - p)[0] * u; X[i] = x if np.linalg.norm(x - q[i]) < 1.6 * s else q[i]
    return X, n_ok


class Odometri:
    """Gerak kamera dari tekstur lantai di antara dua gambar. Hasil (putar, tx, ty): titik lantai p_baru = R(putar) p_lama + t, mm."""

    def __init__(s, kam, abaikan=()):
        s.k = kam; s.lama = None; m = np.zeros((360, 640), np.uint8); y0 = int((kam.c[1] + kam.f * (math.atan(kam.h / 800.) - math.asin(kam.sp))) / 2); m[max(y0, 0):] = 255      # hanya lantai sampai 0,8 m
        for a in abaikan: cv2.fillPoly(m, [np.round(np.array(a) / 2).astype(int)], 0)
        s.m = m

    def __call__(s, g, payload=()):          # g: abu-abu uint8 640x360. payload: clip (x, y, yaw atau None) di gambar sebelumnya
        p, s.lama = s.lama, g
        if p is None: return None
        m = s.m.copy() if payload else s.m
        for x, y, w in payload:              # badan payload lebih tinggi dari lantai, jadi titik di sana bergerak lebih cepat dan merusak hitungan
            l, w = (60., w) if w is not None else (75., math.atan2(y, x)); c, n = math.cos(w), math.sin(w); q = np.stack(np.meshgrid(np.linspace(-10, 135, 6), np.linspace(-l, l, 5), (0., 60., 115.)), -1).reshape(-1, 3)
            cv2.fillConvexPoly(m, cv2.convexHull(np.round(s.k.piksel(np.c_[x + c * q[:, 0] - n * q[:, 1], y + n * q[:, 0] + c * q[:, 1], q[:, 2]]) / 2).astype(np.int32)), 0)
        a = cv2.goodFeaturesToTrack(p, 220, .004, 6, mask=m)
        if a is None or len(a) < 12: return None
        lk = dict(winSize=(17, 17), maxLevel=4); b, ok, _ = cv2.calcOpticalFlowPyrLK(p, g, a, None, **lk); c, ok2, _ = cv2.calcOpticalFlowPyrLK(g, p, b, None, **lk); k = (ok[:, 0] == 1) & (ok2[:, 0] == 1) & (np.abs(c - a).max((1, 2)) < .4)
        A, B = s.k.datar(a[k, 0] * 2.), s.k.datar(b[k, 0] * 2.); k = (np.hypot(*A.T) < 900) & (np.hypot(*B.T) < 900); A, B = A[k], B[k]
        if len(A) < 12: return None
        M, inl = cv2.estimateAffinePartial2D(A, B, ransacReprojThreshold=1.6, maxIters=500, confidence=.995)
        if M is None or (inl := inl[:, 0] == 1).sum() < 10 or inl.mean() < .3 or abs(math.hypot(M[0, 0], M[1, 0]) - 1) > .04: return None
        A, B = A[inl], B[inl]; ca, cb = A.mean(0), B.mean(0); C = (A - ca).T @ (B - cb); w = math.atan2(C[0, 1] - C[1, 0], C[0, 0] + C[1, 1]); c, n = math.cos(w), math.sin(w); return w, cb[0] - c * ca[0] + n * ca[1], cb[1] - n * ca[0] - c * ca[1]


_u, _v = np.meshgrid(np.linspace(-.6, 1.6, 23), np.linspace(.75, 1.6, 14)); _m = ~((_u > -.12) & (_u < 1.12) & (_v < 1.07)); _u, _v = _u[_m, None] - .5, _v[_m, None] - .5


def hijau(im, q):
    """Payload dengan clip q (4 sudut) hijau atau bukan, dari kain di bawah dan di samping bagian bawah clip. None bila di luar gambar.
    Batasnya diukur dari 1.734 clip beanbag di rekaman tim: 99% benar per gambar. ponytail: yang bukan hijau dianggap merah; lantai hijau akan mengacaukan."""
    q = np.asarray(q, float); ex, ey = (q[1] - q[0] + q[2] - q[3]) / 2, (q[3] - q[0] + q[2] - q[1]) / 2; ex = ex * max(1., .41 * np.linalg.norm(ey) / (np.linalg.norm(ex) + 1e-6))
    P = np.round(q.mean(0) + _u * ex + _v * ey).astype(int); P = P[(P >= 0).all(1) & (P[:, 0] < im.shape[1]) & (P[:, 1] < im.shape[0])]
    if len(P) < 30: return None
    H, S, V = cv2.cvtColor(im[P[:, 1], P[:, 0]][None], cv2.COLOR_BGR2HSV)[0].T; return bool(((H > 42) & (H < 85) & (S > 60) & (V > 20) & (V < 165)).mean() > .008)
