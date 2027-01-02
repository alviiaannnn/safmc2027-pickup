"""Pengenal bentuk payload di belakang clip: beanbag, bola, atau kubus. Dipakai untuk memperingatkan pilot yang mendarat di tempat yang salah.

  py -3.11 bentuk.py latih [menit]     latih dari dataset/ dan gambar buatan, lalu simpan bentuk.onnx
  py -3.11 bentuk.py uji               ukur pada rekaman yang tidak dipakai latihan

Bola dan kubus di rekaman tim sama-sama merah dan berbungkus plastik, dan buku aturan tidak memuat foto bola dan kubus lomba. Supaya yang dipelajari bentuknya, bukan warna atau bungkusnya, separuh contoh latihan
digambar lewat model kamera yang sama dengan warna, bungkus, tatakan, cahaya, dan latar acak. Gambar dari simulator pilot tidak ikut dilatihkan.
"""
import json, math, os, sys, time
import cv2, numpy as np

DIR = os.path.dirname(os.path.abspath(__file__))
NAMA, N, SISI = ("beanbag", "bola", "kubus"), 64, 3.3            # potongan gambar yang dilihat: N x N piksel, sisinya 3,3 kali tinggi clip


def potong(im, q, n=N, sisi=SISI):
    """Kotak di sekitar clip, ditegakkan menurut clipnya. q: 4 sudut clip."""
    q = np.asarray(q, float); v = ((q[2] + q[3]) - (q[0] + q[1])) / 2 * sisi / n; k = max(1, int(np.hypot(*v) + .5)); v = v / k; u = np.array([v[1], -v[0]]); m = k * n
    y = cv2.warpAffine(im, np.c_[u, v, q.mean(0) - (m - 1) / 2 * (u + v)], (m, m), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE); return y if k == 1 else cv2.resize(y, (n, n), interpolation=cv2.INTER_AREA)


class Bentuk:
    def __init__(s, onnx=os.path.join(DIR, "bentuk.onnx")): s.net = cv2.dnn.readNetFromONNX(onnx)

    def __call__(s, im, q):
        """Peluang [beanbag, bola, kubus] untuk satu clip di satu gambar 1280x720."""
        s.net.setInput(potong(im, q).astype(np.float32).transpose(2, 0, 1)[None] / 255.); o = s.net.forward()[0]; o = np.exp(o - o.max()); return o / o.sum()


# ---------------------------------------------------------------- latihan (hanya di sini PyTorch dipakai)
M, LEBIH = 96, 1.35                                              # potongan latihan disimpan dengan ruang lebih, supaya bisa digeser dan diputar
REKAMAN = dict(C=1, D=2, E=0, F=0, G=0, H=0)                     # huruf pertama nama frame di label.json -> isi rekamannya


def _frame(data, k, d): im = cv2.imread(os.path.join(data, d.get("file", k + ".jpg"))); return im if im.shape[:2] == (720, 1280) else cv2.resize(im, (1280, 720), interpolation=cv2.INTER_AREA)
def _label(data):
    with open(os.path.join(data, "label.json"), encoding="utf-8") as f: return json.load(f)


def asli(data, uji, n=M, sisi=SISI * LEBIH):
    """Potongan dari rekaman tim: (gambar, jenis)."""
    X, Y = [], []
    for k, d in _label(data).items():
        C = [np.array(c["q"], float) for c in d["clip"] if c.get("depan", 1)]; C = [q for q in C if np.linalg.norm(q[0] - q[3]) >= 22]
        if k[0] in REKAMAN and C and bool(d.get("uji")) == uji: im = _frame(data, k, d); X += [potong(im, q, n, sisi) for q in C]; Y += [REKAMAN[k[0]]] * len(C)
    return np.array(X), np.array(Y)


def latar(data, seed):
    """Potongan rekaman yang tidak ada payload di tengahnya."""
    r = np.random.default_rng(seed); L = _label(data); B = []
    for k in r.choice(list(L), 260, replace=False):
        im = _frame(data, k, L[k]); C = [np.mean(c["q"], 0) for c in L[k]["clip"]]
        for _ in range(4):
            s = int(r.uniform(120, 330)); x, y = r.integers(0, 1280 - s), r.integers(170, 720 - s)
            if all(math.dist((x + s / 2, y + s / 2), q) > .55 * s for q in C): B.append(cv2.resize(im[y:y + s, x:x + s], (2 * M, 2 * M), interpolation=cv2.INTER_AREA))
    return B


def gambar(r, y, B, kam):
    """Satu potongan buatan, y: nomor di NAMA. Kerangka payload: x dari muka clip ke dalam, y ke kiri, z ke atas, mm."""
    n = 2 * M; o = B[r.integers(len(B))].astype(np.float32); o = (o[:, ::-1] if r.random() < .5 else o).copy()
    d, b, v = r.uniform(260, 1500), r.uniform(-.95, .95), np.clip(r.normal(0, .55), -1.15, 1.15); x0, y0 = d * math.cos(b), d * math.sin(b); c, m = math.cos(b + v), math.sin(b + v); mx, my = r.normal(0, .05, 2)          # letak payload di depan kamera, dan drone yang sedikit miring

    def px(X): X = np.asarray(X, float).reshape(-1, 3); X = np.c_[x0 + c * X[:, 0] - m * X[:, 1], y0 + m * X[:, 0] + c * X[:, 1], X[:, 2]]; X[:, 2] += mx * (X[:, 0] - x0) + my * (X[:, 1] - y0); return kam.piksel(X)
    muka = [(0, 10.5, 90.5), (0, -10.5, 90.5), (0, -10.5, 39.5), (0, 10.5, 39.5)]; q = px(muka) + r.normal(0, .8, (4, 2)); vv = ((q[2] + q[3]) - (q[0] + q[1])) / 2 * SISI * LEBIH / n; T = np.linalg.inv(np.c_[[vv[1], -vv[0]], vv]); ct = q.mean(0); ke = lambda X: (px(X) - ct) @ T.T + n / 2
    kamera = np.array([-(x0 * c + y0 * m), x0 * m - y0 * c, kam.h]); cahaya = r.normal(0, 1, 3) + [0, 0, 1.6]; cahaya /= np.linalg.norm(cahaya); redup = r.uniform(.35, .8); terang = lambda k: redup + (1 - redup) * max(0., float(np.dot(k, cahaya))) * 1.3
    u, t = np.meshgrid(np.arange(n) + .5, np.arange(n) + .5); serat = cv2.resize(r.normal(0, 1, (int(r.integers(6, 50)),) * 2).astype(np.float32), (n, n), interpolation=cv2.INTER_CUBIC)[..., None] * r.uniform(0, 16)
    warna = lambda: r.uniform(20, 240, 3) if r.random() < .6 else np.full(3, r.uniform(15, 245)) + r.normal(0, 6, 3)

    def isi(p, W, lunak=.6):                                     # isi garis luar titik-titik p dengan warna W
        K = np.zeros((n, n), np.uint8); cv2.fillConvexPoly(K, cv2.convexHull(np.round(p * 8).astype(np.int32)), 255, cv2.LINE_AA, 3); K = cv2.GaussianBlur(K.astype(np.float32) / 255, (0, 0), lunak)[..., None]; o[:] = o * (1 - K) + np.clip(W, 0, 255) * K

    def balok(a, b, W, putar=0., lunak=.6):                      # sisi yang menghadap kamera saja
        A = np.array([[(b if s >> i & 1 else a)[i] for i in range(3)] for s in range(8)], float); g = (np.array(a) + b) / 2; e, h = math.cos(putar), math.sin(putar); R = np.array([[e, -h, 0], [h, e, 0], [0, 0, 1]]); A = (A - g) @ R.T + g
        S = [(A[f].mean(0), A[f], R[:, i] * (2 * j - 1)) for i in range(3) for j in (0, 1) for f in [[s for s in range(8) if (s >> i & 1) == j]]]
        for z, f, k in sorted(S, key=lambda s: -np.linalg.norm(kamera - s[0])):
            if np.dot(kamera - z, k) > 0: isi(ke(f), W * terang(k) + serat, lunak)

    def mangkuk(R, z1, W, x):
        a = np.linspace(0, 2 * np.pi, 28); p = np.concatenate([np.c_[x + R * np.cos(a), R * np.sin(a), np.full(28, z)] for z in (3, z1)]); isi(ke(p), W * terang((-1, 0, .3)) + serat * .3); isi(ke(p[28:]), W * terang((0, 0, 1)) * r.uniform(.5, 1.))
    if r.random() < .6:                                          # silang lakban di bawahnya
        W, a, pj, lb = np.full(3, r.uniform(5, 60)), r.uniform(.4, 1.1), r.uniform(70, 240), r.uniform(12, 36)
        for z in (a, a + np.pi / 2): isi(ke([(45 + s * pj * math.cos(z) - h * lb * math.sin(z), s * pj * math.sin(z) + h * lb * math.cos(z), 0) for s, h in ((-1, -1), (1, -1), (1, 1), (-1, 1))]), W)
    W1 = warna() if r.random() < .5 else np.array([225, 225, 220.]) * r.uniform(.6, 1.05) if r.random() < .6 else np.array([190, 130, 40.]); W2 = warna(); bertatakan = r.random(); bulat = y == 1 if r.random() < .75 else r.random() < .5          # tatakan bola dan kubus kadang tertukar, supaya bukan tatakannya yang dikenali
    if y == 0:
        tb, dl, tg, x1 = r.uniform(11, 20), r.uniform(80, 118), r.uniform(92, 128), r.uniform(3, 12); W2 = np.array([(40, 120, 30.), (45, 30, 190.)][r.integers(2)]) * r.uniform(.5, 1.3) + r.normal(0, 14, 3) if r.random() < .7 else W2
        if bertatakan < .75: balok((x1, -tb - 3, 1), (x1 + dl, tb + 3, r.uniform(45, 75)), W1 if r.random() < .5 else W2 * .8)
        a = np.linspace(0, np.pi, 14); A = [np.r_[np.c_[x1 + dl / 2 - dl / 2 * np.cos(a), np.full(14, s * tb), tg - dl / 2 * r.uniform(.5, 1.) * (1 - np.sin(a))], [[x1 + dl, s * tb, 6], [x1, s * tb, 6]]] for s in (-1, 1)]; s = int(kamera[1] > 0)
        isi(ke(np.r_[A[0], A[1]]), W2 * terang((-1, 0, .4)) + serat, .8); isi(ke(A[s]), W2 * terang((0, 2 * s - 1, 0)) + serat, .8)
    else:
        if y == 1: R = r.uniform(40, 51); x = r.uniform(.72, 1.05) * R + 3; z0 = r.uniform(0, 9)
        else: R = r.uniform(28, 41); x = r.uniform(3, 14) + R; z0 = r.uniform(1, 12); putar = r.normal(0, .1)
        if bertatakan < .85:
            if bulat: balok((x - 50, -50, 0), (x + 50, 50, r.uniform(3, 7)), W1); mangkuk(r.uniform(36, 50), r.uniform(9, 24), W1, x)
            else: balok((x - R - 6, -R - 7, 0), (x + R + 6, R + 7, r.uniform(6, 22)), W1, putar if y == 2 else 0.)
        if y == 1:
            a, h = np.meshgrid(np.linspace(0, 2 * np.pi, 20), np.linspace(0, np.pi, 9)); L = np.c_[(np.sin(h) * np.cos(a)).ravel(), (np.sin(h) * np.sin(a)).ravel(), np.cos(h).ravel()] * [R, R, R * r.uniform(.92, 1.12)] + [x, 0, z0 + R]; p = ke(L); g, e = (p.max(0) + p.min(0)) / 2, np.ptp(p, 0) / 2
            nx, ny = (u - g[0]) / e[0], (t - g[1]) / e[1]; nz = np.sqrt(np.clip(1 - nx ** 2 - ny ** 2, 0, 1)); s = r.normal(0, 1, 3) + [0, -1.2, .8]; s /= np.linalg.norm(s); W = W2
            if r.random() < .4: a = r.uniform(0, 6.3); W = np.array([W2, warna(), warna()])[np.floor((nx * math.cos(a) + ny * math.sin(a)) * r.uniform(1, 3) + nz * r.uniform(-1, 1)).astype(int) % 3]          # bola belang
            isi(p, W * (redup + (1 - redup) * 1.4 * np.clip(nx * s[0] + ny * s[1] + nz * s[2], 0, 1))[..., None] + serat)
        else: h = 2 * R * r.uniform(.85, 1.1); balok((x - R, -R, z0), (x + R, R, z0 + h), W2, putar, r.uniform(.6, 2.2)); L = np.array([(i, j, k) for i in (x - R, x + R) for j in (-R, R) for k in (z0, z0 + h)], float)
        if r.random() < .55:                                     # bungkus plastik: kabut di atas payload, kerutan, dan ujungnya diikat
            ikat = np.array([[x + r.normal(0, 14), r.normal(0, 14), L[:, 2].max() + r.uniform(8, 38)]]); p = ke(np.r_[(L - L.mean(0)) * r.uniform(1., 1.08) + L.mean(0), ikat + r.normal(0, 5, (3, 3))]); K, G = np.zeros((n, n), np.uint8), np.zeros((n, n), np.float32); cv2.fillConvexPoly(K, cv2.convexHull(np.round(p * 8).astype(np.int32)), 255, cv2.LINE_AA, 3); g = p.mean(0)
            for _ in range(r.integers(4, 22)): cv2.line(G, *[tuple(int(k) for k in np.round(z)) for z in (p[r.integers(len(p))] * r.uniform(.5, 1.) + g * r.uniform(0, .4), ke(ikat)[0] + r.normal(0, 6, 2))], float(r.uniform(-1, 1)), int(r.integers(1, 4)), cv2.LINE_AA)
            K = (K.astype(np.float32) / 255)[..., None] * np.clip(r.uniform(.12, .6) + .35 * cv2.GaussianBlur(G, (0, 0), .8)[..., None], 0, .9); o[:] = o * (1 - K) + (np.full(3, r.uniform(150, 245)) + serat) * K
            if r.random() < .5: a, h = r.normal(0, .5), r.uniform(5, 16); isi(np.array([(-h, -4), (h, -4), (h, 5), (-h, 5)]) @ [[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]] + ke(ikat - [[0, 0, r.uniform(8, 25)]])[0], warna())
    g, tb, s = r.uniform(8, 45), r.uniform(6, 20), 1 if kamera[1] > 0 else -1; isi(ke([(0, s * 10.5, 39.5), (0, s * 10.5, 90.5), (tb, s * r.uniform(2, 10.5), 90), (tb, s * r.uniform(2, 10.5), 40)]), np.full(3, g * r.uniform(.6, 1.6)))          # clip: sisi, punggung, lalu mukanya
    if r.random() < .5: isi(ke([(1, -8, 90), (1, 8, 90), (tb, 5, 92), (tb, -5, 92)]), np.full(3, r.uniform(60, 230)))
    isi(ke(muka), np.full(3, g) + r.normal(0, 3, 3)); return cv2.resize(np.clip(o + r.normal(0, r.uniform(0, 9), o.shape), 0, 255).astype(np.uint8), (M, M), interpolation=cv2.INTER_AREA)


def buatan(a):
    from kamera import Kamera; from kendali import baca_config
    data, seed, n = a; cv2.setNumThreads(1); B, r, kam = latar(data, seed), np.random.default_rng(100 + seed), Kamera(baca_config()); return [gambar(r, i % 3, B, kam) for i in range(n)]


def contoh(r, X, I):
    """Satu contoh acak: latar ditukar, digeser, diputar, dikaburkan, dan warnanya diacak."""
    y = r.integers(3); x = X[r.choice(I[r.integers(2)][y])].astype(np.float32); h = M / (SISI * LEBIH)
    if r.random() < .7:                                          # latar di luar payload ditukar dengan potongan lain, supaya yang dipelajari payloadnya
        b = X[r.integers(len(X))].astype(np.float32); b = b[:, ::-1] if r.random() < .5 else b; m = np.zeros((M, M), np.float32); a = r.uniform(1.15, 1.6); cv2.rectangle(m, (int(M / 2 - a * h), int(M / 2 - r.uniform(1., 1.3) * h)), (int(M / 2 + a * h), int(M / 2 + r.uniform(1.35, 1.7) * h)), 1., -1); m = cv2.GaussianBlur(m, (0, 0), r.uniform(.5, 2.5))[..., None]; x = x * m + b * (1 - m)
    s, a, f = N / M * LEBIH * np.exp(r.normal(0, .09)), np.radians(r.normal(0, 5)), r.choice((-1, 1)); R = s * np.array([[f * np.cos(a), -np.sin(a)], [f * np.sin(a), np.cos(a)]]); x = cv2.warpAffine(x, np.c_[R, N / 2 + r.normal(0, 1.3, 2) - R @ [M / 2, M / 2]], (N, N), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_REPLICATE)
    if r.random() < .35: k = r.integers(2, 4); x = cv2.resize(cv2.resize(x, (N // k, N // k), interpolation=cv2.INTER_AREA), (N, N))
    if r.random() < .2: x = cv2.GaussianBlur(x, (int(r.integers(1, 4)) * 2 + 1, 1) if r.random() < .5 else (3, 3), 0)
    g = x.mean(2, keepdims=True); c = r.random(); W = np.linalg.qr(r.normal(size=(3, 3)))[0].astype(np.float32) if c < .5 else np.eye(3, dtype=np.float32)
    x = g * r.uniform(.6, 1.35) + (x - g) @ W.T * (0 if c > .85 else r.uniform(.3, 1.4)) + r.normal(0, 14); x = 255 * np.clip(x / 255, 0, 1) ** np.exp(r.normal(0, .3)) + r.normal(0, r.uniform(0, 8), x.shape); return np.clip(x, 0, 255).transpose(2, 0, 1).astype(np.float32) / 255, y


def buat_net():
    import torch.nn as nn
    c = lambda a, b, s: nn.Sequential(nn.Conv2d(a, b, 3, s, 1, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True))
    return nn.Sequential(c(3, 16, 2), c(16, 24, 1), c(24, 48, 2), c(48, 48, 1), c(48, 80, 2), c(80, 80, 1), c(80, 96, 2), nn.AvgPool2d(2), nn.Flatten(), nn.Dropout(.2), nn.Linear(384, 3))


def latih(data, keluar, menit=7.):
    import torch, torch.nn.functional as F, queue, threading; from multiprocessing import Pool; from detector import ekspor
    X, Y = asli(data, False)
    with Pool(3) as p: Z = np.concatenate(p.map(buatan, [(data, i, 2400) for i in (1, 2, 3)]))
    I = [[np.flatnonzero(Y == y) for y in range(3)], [len(X) + np.arange(y, len(Z), 3) for y in range(3)]]; X = np.concatenate([X, Z]); print(f"{len(Y)} potongan dari rekaman, {len(Z)} buatan", flush=True)
    torch.manual_seed(0); net = buat_net(); opt = torch.optim.AdamW(net.parameters(), 3e-3, weight_decay=1e-2); qu = queue.Queue(8); it = 0; av = 0.

    def isi(seed):
        r = np.random.default_rng(seed)
        while True: x, y = zip(*[contoh(r, X, I) for _ in range(64)]); qu.put((torch.from_numpy(np.stack(x)), torch.tensor([int(k) for k in y])))
    for s in (1, 2): threading.Thread(target=isi, args=(s,), daemon=True).start()
    t0 = time.time()
    while (f := (time.time() - t0) / (60 * menit)) < 1:
        for g in opt.param_groups: g["lr"] = 3e-3 * min(1, (it + 1) / 50) * (.5 + .5 * np.cos(np.pi * f)) + 1e-6
        x, y = qu.get(); l = F.cross_entropy(net(x), y, label_smoothing=.05); opt.zero_grad(); l.backward(); opt.step(); it += 1; av = .97 * av + .03 * l.item()
        if it % 500 == 0: print(f"  langkah {it} | {100 * f:.0f}% | rugi {av:.3f}", flush=True)
    ekspor(net.eval(), keluar, N, N)


def uji(data, onnx):
    B = Bentuk(onnx); L = _label(data); H = np.zeros((3, 3), int); yakin = 0; T = []
    for k, d in L.items():
        if k[0] in REKAMAN and d.get("uji"):
            im = _frame(data, k, d)
            for c in d["clip"]:
                if c.get("depan", 1) and np.linalg.norm(np.subtract(c["q"][0], c["q"][3])) >= 22: t = time.perf_counter(); p = B(im, c["q"]); T.append(time.perf_counter() - t); j, y = int(p.argmax()), REKAMAN[k[0]]; H[y, j] += 1; yakin += j != y and p[j] > .8
    print("rekaman uji:", ", ".join(f"{NAMA[y]} benar {H[y, y]} dari {H[y].sum()}" for y in range(3)), f"| yakin tetapi salah: {yakin} | {1e3 * np.median(T):.1f} ms"); return H


if __name__ == "__main__":
    a = sys.argv[1:] or ["uji"]; data = os.environ.get("CLIP_DATA", os.path.join(DIR, "dataset")); keluar = os.environ.get("BENTUK_ONNX", os.path.join(DIR, "bentuk.onnx"))
    if a[0] == "latih": latih(data, keluar, float(a[1]) if len(a) > 1 else 7.)
    if a[0] in ("latih", "uji"): uji(data, keluar)
