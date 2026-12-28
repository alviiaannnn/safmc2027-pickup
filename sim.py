"""Lingkungan latihan pickup: drone beroda, mat 2x2 m dengan susunan payload resmi, kamera, dan kontak dengan bay.

  py -3.11 sim.py latih            cari angka pengendali terbaik (kendali.py), simpan ke config.json
  py -3.11 sim.py uji [jumlah]     nilai angka di config.json pada episode baru, untuk beberapa kondisi
  py -3.11 sim.py mata [jumlah]    uji lewat gambar tiruan dan program misi yang sebenarnya (pickup.py); lambat, beberapa menit
  py -3.11 sim.py cek              cek cepat: kalibrasi otomatis dan satu pickup tanpa gangguan
  py -3.11 sim.py pasang v17       isi config.json dengan ukuran drone dari DESAIN di kontak.py (v17 atau rekaman)
  python3 sim.py perbarui          di Jetson, dijalankan oleh jalankan.bat menu 4

Yang diacak tiap episode: posisi mendarat, arah payload, kecepatan dan selisih roda, latensi, selip, kesalahan kamera, noise deteksi,
kuat magnet, tenaga roda, dan gesekan. Kecepatan roda, noise deteksi, dan tatakan yang diam diambil dari enam rekaman FPV tim (23 Desember 2026).
Hasil sentuhan (menempel atau tidak, dan di mana drone tertahan) dibaca dari kontak.json, buatan kontak.py.
"""
import copy, json, math, os, random, sys, time
import numpy as np
from multiprocessing import Pool
from kendali import KalibrasiBay, Kendali, Roda, baca_config, hitung_kalibrasi, jepit, lingkar, simpan_config, urutan_kalibrasi
from kontak import DESAIN

DIR = os.path.dirname(os.path.abspath(__file__)); DT = .01
_K = {}


def kontak():
    if not _K:
        _K.update(json.load(open(os.path.join(DIR, "kontak.json"))))
        bay = lambda U: {n: {k: v for k, v in d.items() if k not in ("kamera", "laju")} for n, d in U.items()}      # hanya ukuran yang dipakai kontak.py
        if bay(_K.get("ukuran", {})) != bay(json.loads(json.dumps(DESAIN))): sys.exit("Ukuran drone di kontak.py sudah berubah. Jalankan dulu: py -3.11 kontak.py")
    return _K


def awal(cfg, ds):
    """Config dengan angka awal desain ds; di drone asli diperbaiki oleh kalibrasi roda dan bay."""
    D = DESAIN[ds]; return {**cfg, "desain": ds, "bay": dict(kiri_mm=D["bidik"], kanan_mm=-D["bidik"]), "roda": {**cfg["roda"], "poros_ke_dinding_mm": D["dinding"], "poros_ke_kamera_mm": D["kamera"], "maju_mm_s": round(280 * D["laju"], 1), "putar_deg_s": round(60 * D["laju"] * 232 / D["roda"], 1)}}


def pasang(ds): simpan_config(awal(baca_config(), ds)); print(f"config.json memakai ukuran drone {ds}")


def perbarui():
    """Di Jetson sesudah program dikirim: angka pengemudi mengikuti programnya, hasil kalibrasi tetap."""
    with open(os.path.join(DIR, "config.bawaan.json"), encoding="utf-8") as f: b = json.load(f)
    c = baca_config() if os.path.exists(os.path.join(DIR, "config.json")) else b; sudah = "belok_deg_per_m" in c["roda"]
    simpan_config({**c, "kendali": b["kendali"], "roda": c["roda"] if sudah else awal(b, c["desain"])["roda"]}); print("Hasil kalibrasi di Jetson tidak diubah." if sudah else "Roda belum dikalibrasi: kalibrasi dulu lewat halaman web.")


# garis luar mekanisme dilihat dari atas, tiap 5-10 mm: tiga batang penuntun, tiga dinding bay, dan bagian belakang
_l = lambda x0, x1, y0, y1, n: np.c_[np.linspace(x0, x1, n), np.linspace(y0, y1, n)]
GARIS = np.vstack([_l(105, 220, y, y, 24) for y in (-98.5, 0, 98.5)] + [_l(22, 115, y, y, 20) for y in (-98, 0, 98)] + [_l(-16, 22, y, y, 8) for y in (-100, 100)] + [_l(-16, -16, -100, 100, 24)])
_BATANG = np.arange(len(GARIS)) < 72                            # titik GARIS milik batang penuntun (tebal 7 mm), sisanya panel bay (3 mm)


def susunan(jenis, r):
    """Payload resmi di mat 2x2 m (x, y, arah hadap clip menjauhi pusat). Lingkaran 1,5 m; kubus 3x2 berjarak 0,75 m dari tengah."""
    if jenis == "kubus": P = [(x, y) for x in (-750., 0., 750.) for y in (-750., 750.)]
    else: n = 12 if jenis == "beanbag" else 6; P = [(750 * math.cos(2 * math.pi * i / n), 750 * math.sin(2 * math.pi * i / n)) for i in range(n)]
    return [[x + r.gauss(0, 15), y + r.gauss(0, 15), math.atan2(y, x) + r.gauss(0, math.radians(r.miring))] for x, y in P]


class Dunia:
    """Drone dan payload. Clip = [x, y, arah] titik tengah muka clip; arah menunjuk dari muka clip ke payload. kosong: tatakan yang payload-nya sudah diambil."""

    def __init__(s, cfg, seed, jenis=None, **e):
        s.e = dict(ubah={}, laju=1., mendarat=150., miring=8., vmaks=(210, 340), putar=(.35, .8), latensi=(.15, .40), selisih=.08, mati=.12, geser=3., kamera=1., nyala_mati=False, tingkat=None, buta=.03, tahan=1., sudut=1., fps=25., licin=.1, tabel=None); s.e.update(e); e = s.e; B = s.B = {**DESAIN[cfg["desain"]], **e["ubah"]}; s.K = kontak()[cfg["desain"]]; s.b = B["roda"] / 2; s.bay = dict(kiri=B["bidik"], kanan=-B["bidik"])
        r = s.r = random.Random(seed); r.miring = e["miring"]; s.jenis = jenis or r.choice(["beanbag", "bola", "kubus"]); s.clip = susunan(s.jenis, r); s.cfg = cfg
        s.x, s.y, s.a = r.uniform(-1, 1) * e["mendarat"], r.uniform(-1, 1) * e["mendarat"], r.uniform(-math.pi, math.pi); s.v = s.w = 0.; s.t = 0.; s.isi = {"kiri": None, "kanan": None}
        s.vm = r.uniform(*e["vmaks"]) * B["laju"] * e["laju"]; s.wm = s.vm / s.b * r.uniform(*e["putar"]); s.gl, s.gr = 1 + r.uniform(-1, 1) * e["selisih"], 1 + r.uniform(-1, 1) * e["selisih"]; s.tau = r.uniform(.05, .18); s.mati = r.uniform(0, 1) * e["mati"]
        s.L = r.uniform(*e["latensi"]); s.selip = 0.; s.antre = []; s.jejak = []; k, d = cfg["kamera"], e["kamera"]
        s.kam = (B["kamera"] + d * r.gauss(0, 4), k["geser_kiri_mm"] + d * r.gauss(0, 2), math.radians(k["arah_deg"] + d * r.gauss(0, .5)))     # posisi kamera sebenarnya, sedikit beda dari config
        s.sk, s.so, s.sy = 1 + d * r.gauss(0, .04), 1 + d * r.gauss(.04, .05), math.radians(d * r.gauss(0, 3)); s.kond = r.choice(list(s.K["bola"])); s.dind = B["dinding"]; s.sentuh = []; s.kena = None; s.kosong = []; s.tabrak = set(); s.licin = 1e4 if r.random() < e["licin"] else r.uniform(0, 10)       # tatakan bergeser paling jauh sekian mm sebelum menahan drone

    def badan(s, c): dx, dy = c[0] - s.x, c[1] - s.y; n, m = math.cos(s.a), math.sin(s.a); return n * dx + m * dy, -m * dx + n * dy, lingkar(c[2] - s.a)

    def maju(s, u):
        """Satu langkah DT dengan perintah u = (maju, putar kiri)."""
        r, e = s.r, s.e; s.antre.append((s.t + s.L * .3, u))      # sebagian latensi ada di radio, sisanya di video
        while len(s.antre) > 1 and s.antre[1][0] <= s.t: s.antre.pop(0)
        v, w = s.antre[0][1] if s.antre[0][0] <= s.t else (0., 0.)
        if e["tingkat"]: v, w = (min(e["tingkat"], key=lambda z: abs(z - q)) for q in (v, w))       # radio hanya mengirim beberapa tingkat nilai
        l, k = jepit(v - w * s.wm * s.b / s.vm, -1, 1), jepit(v + w * s.wm * s.b / s.vm, -1, 1)
        if e["nyala_mati"]: l, k = (0. if abs(q) < .3 else math.copysign(1, q) for q in (l, k))
        l, k = (0. if abs(q) < s.mati else q for q in (l, k)); l, k = l * s.gl * s.vm, k * s.gr * s.vm
        s.selip += -.15 * s.selip * DT + math.radians(e["geser"]) * .5 * math.sqrt(DT) * r.gauss(0, 1); g = DT / s.tau; s.v += g * ((l + k) / 2 - s.v); s.w += g * ((k - l) / (2 * s.b) - s.w); a = s.w + s.selip * (abs(s.v) > 8); p = s.x, s.y, s.a
        s.x += s.v * math.cos(s.a) * DT; s.y += s.v * math.sin(s.a) * DT; s.a = lingkar(s.a + a * DT); s._kontak(p); s.t += DT; s.jejak.append((s.t, s.x, s.y, s.a))

    def _letak(s, c, z, geser):
        """Paskan clip c di z = (x, y, sudut) kerangka badan: dengan menggeser payload, atau (biasanya) dronenya."""
        if geser: m, q = math.cos(s.a), math.sin(s.a); c[:] = s.x + m * z[0] - q * z[1], s.y + q * z[0] + m * z[1], lingkar(s.a + z[2])
        else: s.a = lingkar(c[2] - z[2]); m, q = math.cos(s.a), math.sin(s.a); s.x, s.y = c[0] - m * z[0] + q * z[1], c[1] - q * z[0] - m * z[1]

    def _kontak(s, p):
        """Tatakan diam di lantai. Payload di mulut bay menahan drone di letak akhir hitungan kontak.py; saat drone mundur, yang menempel di magnet terbawa dan tatakannya tinggal.
        Rangka yang mengenai payload atau tatakan lain juga membuat drone tertahan (kembali ke pose p) sampai bergerak menjauh."""
        if s.kena:
            i, n, ok, k, z0, z1 = s.kena; c = s.clip[i]
            if s.v < -5:
                if ok and k >= 1: s.isi[n] = i; s.kosong.append(c); s.clip[i] = None       # di hitungan kontak, bola perlu didorong sekitar 0,25 s sesudah mentok supaya duduk di magnet
                s.kena = None; return
            k = s.kena[3] = min(1., k + DT / .25 * (s.v > 0)); g = s.licin > 0; s.licin -= s.v * DT; s._letak(c, [u + k * (w - u) for u, w in zip(z0, z1)], g)
            if not g: s.v = s.w = 0.
            return
        for i, c in enumerate(s.clip + s.kosong):
            if c is None: continue
            X, Y, A = z = s.badan(c); D = X - s.dind
            if math.hypot(X + 62 * math.cos(A) - 102, Y + 62 * math.sin(A)) > 230: continue
            if s.jenis == "kubus" and i < len(s.clip) and s.v > 5 and s._ujung(z): s.tabrak.add(i); s.kosong.append(c); s.clip[i] = None; continue      # kubusnya jatuh dari tatakan
            n = "kiri" if Y > 0 else "kanan"; y = Y - s.bay[n]; g = 1 if n == "kiri" else -1
            if D < 180 and abs(y) < 27 and abs(A) < .74:                            # di mulut bay; bay kanan = cermin bay kiri
                if i >= len(s.clip): continue                                       # tatakan kosong yang baru ditinggalkan
                K = s.K[s.e["tabel"] or s.jenis][s.kond]; T = lambda q, e=1.: hasil(K[q], g * y / e, g * A / e); dx = T("dx") if s.isi[n] is None else 110.
                if s.v > 0 and D <= dx: ok = s.isi[n] is None and T("ikut", s.e["tahan"]) > .5; s.kena = [i, n, ok, 0., z, (s.dind + dx, s.bay[n] + g * T("dy"), g * math.radians(T("da"))) if s.isi[n] is None else z]; s.sentuh.append((i, n, round(y, 1), round(math.degrees(A), 1), ok)); return
            elif s._tusuk(c) > 3 and s._tusuk(c) > (d := s._tusuk(c, p) + 1e-6):    # putarannya batal; geraknya juga batal kalau masih menekan. Jadi drone masih bisa bergeser lepas
                s.a, s.w = p[2], 0.; s.tabrak.add(i)
                if s._tusuk(c) > d: s.x, s.y, s.v = p[0], p[1], 0.
                return

    def _tusuk(s, q, p=None):
        """Seberapa dalam (mm) rangka bay masuk ke payload atau tatakan q bila drone di pose p. Negatif: jaraknya."""
        X, Y, a = p or (s.x, s.y, s.a); c, n = math.cos(a), math.sin(a); x, y = X + c * GARIS[:, 0] - n * GARIS[:, 1] - q[0], Y + n * GARIS[:, 0] + c * GARIS[:, 1] - q[1]; m, k = math.cos(q[2]), math.sin(q[2]); u, v = m * x + k * y, np.abs(-k * x + m * y)
        if s.jenis == "bola": return float((np.where(_BATANG, 40.5, 47) - np.hypot(u - 74, v)).max())           # batang penuntun lewat di atas tatakan bola, jadi yang kena bolanya
        a, b, h = np.where(_BATANG, *([[22.5], [90.5], [32.5]], [[23.5], [90.5], [33.5]]) if s.jenis == "kubus" else ([[8.5], [119.5], [19.]], [[10.5], [119.5], [20.]])); return float(np.minimum(np.minimum(u - a, b - u), h - v).max())

    def _ujung(s, z):
        """Apakah ujung batang penuntun baru saja menabrak muka depan kubus z = (x, y, sudut) kerangka badan. Kubus menonjol 5 cm di atas tatakannya, jadi terdorong jatuh. Di simulator pilot (3D) batasnya sama: meleset sekitar 15 mm bila lurus."""
        X, Y, A = z; c, n = math.cos(A), math.sin(A); x = s.dind + 194.5 - X
        return any(0 < c * x + n * (y - Y) - 22.5 < 6 and abs(-n * x + c * (y - Y)) < 31.5 for y in (-98.5, 0., 98.5))

    def taruh(s, jarak=None):
        """Drone diletakkan atau diputar sampai ada payload di pojok pandangan, 35-58 derajat ke samping. jarak=(a, b): sekaligus dekat, a sampai b mm dari kamera, dan clip miring sampai 60 derajat. Hasil: nomor payload itu."""
        r = s.r; q = lambda: math.radians(r.uniform(35, 58)) * r.choice((-1, 1))
        for _ in range(400):
            i = r.randrange(len(s.clip)); c = s.clip[i]; b = q()
            if jarak: d = r.uniform(*jarak); s.a = lingkar(c[2] - b - math.radians(r.uniform(-60, 60))); x, y = c[0] - d * math.cos(s.a + b), c[1] - d * math.sin(s.a + b); s.x, s.y = x - s.B["kamera"] * math.cos(s.a), y - s.B["kamera"] * math.sin(s.a)
            else:
                for _ in range(4): s.a = lingkar(math.atan2(c[1] - s.y - s.B["kamera"] * math.sin(s.a), c[0] - s.x - s.B["kamera"] * math.cos(s.a)) - b)
            if all(s._tusuk(q) < -12 for q in s.clip) and abs(s.x) < 900 and abs(s.y) < 900 and (jarak or abs(lingkar(c[2] - s.a - b)) < math.radians(60)): break
        s.jejak = []; return i

    # ------------------------------------------------------------ yang dilihat kamera
    def lalu(s, t):
        i = max(0, min(len(s.jejak) - 1, int(round(t / DT)) - 1)); return s.jejak[i][1:] if s.jejak else (s.x, s.y, s.a)

    def _kamera(s, p): c, n = math.cos(p[2]), math.sin(p[2]); return p[0] + c * s.kam[0] - n * s.kam[1], p[1] + n * s.kam[0] + c * s.kam[1], lingkar(p[2] + s.kam[2])

    def lihat(s):
        """Gambar yang tiba sekarang (diambil L detik lalu): daftar clip terlihat + odometri lantai sejak gambar sebelumnya, dengan noise seperti hasil ukur di rekaman."""
        r = s.r; p = s._kamera(s.lalu(s.t - s.L * .7)); out = []
        for c in s.clip:
            if c is None: continue
            dx, dy = c[0] - p[0], c[1] - p[1]; n, m = math.cos(p[2]), math.sin(p[2]); x, y, a = n * dx + m * dy, -m * dx + n * dy, lingkar(c[2] - p[2]); d = math.hypot(x, y); b = math.atan2(y, x)
            if x < 75 or abs(b) > math.radians(62) or d > 1700 or abs(lingkar(a - b)) > math.radians(75) or r.random() < .04 + .10 * (d > 1000): continue
            q = s.sk * (1 + r.gauss(0, .015 + d / 3e4)); b += r.gauss(0, .009); ya = a + s.sy + (r.gauss(0, math.radians(2 + d / 100) * s.e["sudut"]) if r.random() > .04 else math.radians(r.uniform(-45, 45))); out.append((q * d * math.cos(b), q * d * math.sin(b), ya))
        o, s.p0 = getattr(s, "p0", None), p
        if o is None or r.random() < s.e["buta"]: return out, None
        c, n = math.cos(p[2]), math.sin(p[2]); dx, dy = (o[0] - p[0]) * s.so, (o[1] - p[1]) * s.so; return out, (lingkar(o[2] - p[2]) + r.gauss(0, .0012), c * dx + n * dy + r.gauss(0, .35), -n * dx + c * dy + r.gauss(0, .35))


def hasil(T, y, a):
    """Nilai tabel kontak terdekat. Baris: meleset -25..25 mm tiap 2,5; kolom: sudut -40..40 derajat tiap 5."""
    return T[int(jepit(round((y + 25) / 2.5), 0, 20))][int(jepit(round((math.degrees(a) + 40) / 5), 0, 16))]


class KameraSim:
    """Pengganti kamera, detektor, dan radio untuk `pickup.py --sim`. Dunia berjalan menurut jam; gambarnya digambar dari posisi drone.
    Bila 3 detik diam dan tidak ada clip di depan, "pilot" memutar drone pelan-pelan sampai ada payload terlihat."""
    esp = 2

    def __init__(s, cfg, jenis="kubus", seed=1, fps=25.):
        import cv2, numpy as np; from kamera import Kamera
        s.cv, s.np, s.k, s.cfg, s.jenis, s.seed, s.u, s.dt, s.det = cv2, np, Kamera(cfg), cfg, jenis, seed, (0., 0.), 1 / fps, []; s.D = Dunia(cfg, seed, jenis); s.t = s.tn = s.gerak = time.perf_counter(); r = np.random.default_rng(0)
        n = 7800; s.bintik = np.c_[r.uniform(-1400, 1400, (n, 2)), np.zeros(n)]; s.warna = r.uniform(.55, 1.25, (n, 1)) * np.where(np.abs(s.bintik).max(1, keepdims=True) < 1000, (62, 48, 158), (58, 60, 64)); t = np.linspace(-1000, 1000, 60); o = np.full(60, 1000.); s.tepi = np.c_[np.r_[t, o, -t, -o], np.r_[-o, t, o, -t], np.zeros(240)]; s.derau = r.integers(0, 8, (360, 1280, 3), np.uint8)       # derau halus, supaya gambar diam tidak dikira membeku. bintik: serapat tekstur lantai di rekaman (150-180 titik terbaca per gambar)

    def __call__(s, *a):                                         # radio(maju, kiri) atau detektor(gambar)
        if len(a) == 1: return s.det
        s.u = a
        if any(a): s.gerak = time.perf_counter()

    def lepas(s, isi):                                           # pilot menandai bay kosong: payload sudah dijatuhkan. Mat diisi lagi bila habis
        for n in isi: s.D.isi[n] = s.D.isi[n] if isi[n] else None
        if not any(s.D.clip): s.seed += 1; s.D = Dunia(s.cfg, s.seed, s.jenis)

    def status(s): return s.esp

    def ambil(s):
        s.tn = max(s.tn + s.dt, time.perf_counter() - s.dt); time.sleep(max(0, s.tn - time.perf_counter())); now = time.perf_counter()
        cari = now - s.gerak > 3 and not any(d["depan"] > .5 for d in s.det)
        while s.t < now: s.D.maju((0., .5) if cari else s.u); s.t += DT
        D, k, np, cv = s.D, s.k, s.np, s.cv; p = D._kamera(D.lalu(D.t - D.L * .7)); c, n = math.cos(p[2]), math.sin(p[2]); s.det = []
        def ke(X): X = np.asarray(X, float); d = X[..., :2] - p[:2]; return np.stack([c * d[..., 0] + n * d[..., 1], c * d[..., 1] - n * d[..., 0], X[..., 2]], -1)         # dunia -> kerangka kamera
        px = lambda X: np.round(k.piksel(X)).astype(np.int32); im = np.full((720, 1280, 3), (58, 60, 64), np.uint8); im[:int(k.horizon)] = (96, 92, 88); im[:200] += s.derau[(i := int(now * 997) % 160):i + 200]
        A = ke(s.tepi); A = A[A[:, 0] > -150]
        if len(A) > 2: cv.fillPoly(im, [cv.convexHull(np.r_[px(A), [[-400, 1400], [1680, 1400]]].astype(np.int32))], (62, 48, 158))
        B = ke(s.bintik); m = (B[:, 0] > 5) & (np.abs(B[:, 1]) < 3 * B[:, 0]) & (np.hypot(B[:, 0], B[:, 1]) < 900)
        for q, d, g in zip(px(B[m]).tolist(), np.hypot(B[m, 0], B[m, 1]).tolist(), s.warna[m].tolist()): cv.circle(im, q, max(1, int(1500 / (d + 150))), g, -1)
        a, b, h, z0 = dict(kubus=(25, 32, 62, 0), bola=(14, 33, 80, 0), beanbag=(6, 58, 62, 0))[D.jenis]
        for i, q in sorted(((i, q) for i, q in enumerate(D.clip + D.kosong) if q), key=lambda j: -math.hypot(j[1][0] - p[0], j[1][1] - p[1])):
            cc, cn = math.cos(q[2]), math.sin(q[2]); w = lambda x, y, z: ke([q[0] + cc * x - cn * y, q[1] + cn * x + cc * y, z])     # x: ke belakang clip
            if w(40, 0, 0)[0] < 40: continue
            if i >= len(D.clip): cv.fillPoly(im, [cv.convexHull(px([w(x, y, z) for x in (25, 89) for y in (-32, 32) for z in (0, 20)]))], (120, 120, 120)); continue       # tatakan kosong
            dalam = dict(kubus=64, bola=100, beanbag=114)[D.jenis]; warna = (235, 235, 235) if D.jenis == "bola" else [(60, 150, 60), (60, 60, 200)][i % 2]
            cv.fillPoly(im, [cv.convexHull(px([w(x, y, z) for x in (a, a + dalam) for y in (-b, b) for z in (z0, h)]))], tuple(int(.75 * v) for v in warna) if D.jenis != "bola" else (120, 120, 120))
            if D.jenis == "bola": t = w(74, 0, 95); d = math.dist(t, (0, 0, k.h)); cv.circle(im, tuple(int(v) for v in px(t)), int(k.f * math.asin(min(.95, 45 / d))), warna, -1)
            r = ke([q[0], q[1], 0.]); f = lingkar(q[2] - p[2]); Q = k.piksel(k.muka((r[0], r[1], f, 0., 0., 0.)))
            if r[0] < 45 or abs(math.atan2(r[1], r[0])) > 1.08 or Q.max(0)[1] > 719: continue
            muka = abs(lingkar(f - math.atan2(r[1], r[0]))) < math.radians(70)
            if muka: cv.fillPoly(im, [np.round(Q).astype(np.int32)], (16, 16, 18))
            if D.r.random() > .03: s.det.append(dict(q=Q + np.array([[D.r.gauss(0, 1.2) for _ in "xy"] for _ in range(4)]), skor=.9, depan=.95 if muka else .1))
        s.det.reverse(); cv.fillPoly(im, [np.array(a, np.int32) for a in s.cfg["kamera"]["stik_px"][:1]], (70, 190, 90)); return now, im


def episode(cfg, seed, jumlah=1, rekam=None, kalibrasi=True, pojok=False, **e):
    """Ambil `jumlah` payload. kalibrasi: roda sudah dikalibrasi, dengan sisa kesalahan seperti hasil kalibrasi otomatis. pojok: True, atau (a, b) mm, lihat Dunia.taruh.
    Hasil per payload: (berhasil, detik, sentuhan, mundur-ulang, alasan, payload yang tersenggol)."""
    D = Dunia(cfg, seed, **e); q = random.Random(seed + 10 ** 6)
    if kalibrasi: cfg = {**cfg, "roda": {**cfg["roda"], "maju_mm_s": D.vm * (1 + q.gauss(0, .03)), "putar_deg_s": math.degrees(D.vm / D.b if D.e["nyala_mati"] else D.wm) * (1 + q.gauss(0, .03)), "latensi_s": D.L + .06 + q.gauss(0, .03), "belok_deg_per_m": 1000 * math.degrees((D.gr - D.gl) / (D.gr + D.gl) / D.b) + q.gauss(0, 4)}}
    K = Kendali(cfg); R = Roda(cfg); H = []; n = max(1, round(1 / D.e["fps"] / DT)); u = (0., 0.); i = D.taruh(None if pojok is True else pojok) if pojok else None; ke = lambda c: abs(math.atan2(c[1], c[0]))
    for _ in range(100): D.maju(u)
    for _ in range(jumlah):
        L, o = D.lihat(); K.step(D.t, L, o); C = [c for c in L if math.hypot(c[0], c[1]) < 1100]
        if pojok and not H:                                        # pilot memilih payload di pojok itu
            for _ in range(20):
                p = D._kamera(D.lalu(D.t - D.L * .7)); c, m = math.cos(p[2]), math.sin(p[2]); x, y = D.clip[i][0] - p[0], D.clip[i][1] - p[1]; C = [z for z in L if math.hypot(z[0] - c * x - m * y, z[1] + m * x - c * y) < 100]
                if C: break
                [D.maju(u) for _ in range(n)]; L, o = D.lihat(); K.step(D.t, L, o)
        elif not C:                                                # pilot memutar drone sampai ada payload di depan
            for i in range(900):
                D.maju((0., .6))
                if i % n == 0:
                    L, o = D.lihat(); K.step(D.t, L, o); C = [c for c in L if math.hypot(c[0], c[1]) < 1100 and ke(c) < .6]
                    if C: break
            for _ in range(60): D.maju(u)
            for _ in range(20):                                    # pilih dari gambar sesudah drone diam, bukan dari yang terlihat selagi berputar
                L, o = D.lihat(); K.step(D.t, L, o); C = [c for c in L if math.hypot(c[0], c[1]) < 1200]
                if C: break
                [D.maju(u) for _ in range(n)]
        if not C: H.append((False, 60., 0, 0, "tidak ada payload terlihat", 0)); continue
        z = min(C, key=ke); K.pilih(D.t, z); p = D._kamera(D.lalu(D.t - D.L * .7)); c, m = math.cos(p[2]), math.sin(p[2]); x, y = p[0] + c * z[0] - m * z[1], p[1] + m * z[0] + c * z[1]; j = min((k for k, q in enumerate(D.clip) if q), key=lambda k: math.hypot(D.clip[k][0] - x, D.clip[k][1] - y)); t0 = D.t; a0 = len(D.sentuh); isi = sum(v is not None for v in D.isi.values()); u = (0., 0.); nt = 0; D.tabrak.clear(); S = D.tabrak
        while K.langkah != "SIAGA" and D.t - t0 < 61:
            L, o = D.lihat(); u = R(K.step(D.t, L, o)); nt = max(nt, K.tolak)
            if rekam is not None: rekam.append((D.t, D.x, D.y, D.a, K.langkah, copy.deepcopy(D.clip), u, K.rute is not None))
            for _ in range(n): D.maju(u)
            if K.rute and D.clip[j] and D._tusuk(D.clip[j]) > 3: S.add(j)          # target boleh menyentuh batang penuntun hanya saat drone sudah maju lurus kepadanya
        u = (0., 0.); ada = sum(v is not None for v in D.isi.values()) > isi; H.append((ada, D.t - t0, len(D.sentuh) - a0, nt, K.pesan if ada == K.pesan.startswith("Berhasil") else "SALAH BACA: " + K.pesan, len(S)))
        for _ in range(30): D.maju(u)
    return H


def _satu(a): cfg, seed, e = a; return episode(cfg, seed, **e)
def nilai(pool, cfg, seeds, **e): return [h for H in pool.imap_unordered(_satu, [(cfg, s, e) for s in seeds], 16) for h in H]
def ringkas(H):
    T = sorted(h[1] for h in H if h[0]) or [60.]; n = len(H); return dict(sekali=100 * sum(h[0] and h[2] == 1 and h[3] == 0 for h in H) / n, senggol=100 * sum(h[5] > 0 for h in H) / n, berhasil=100 * sum(h[0] for h in H) / n, median=T[len(T) // 2], p90=T[int(.9 * len(T))], rata=sum(h[1] if h[0] else 60. for h in H) / n, salah_baca=100 * sum(h[4].startswith("SALAH") for h in H) / n)
def teks(h): return f"sekali jalan {h['sekali']:3.0f}% | berhasil {h['berhasil']:3.0f}% | menyenggol {h['senggol']:2.0f}% | median {h['median']:4.1f} s | p90 {h['p90']:4.1f} s | salah baca {h['salah_baca']:.1f}%"


# batas pencarian. v0: bagian tenaga roda yang boleh dipakai maju, sisanya untuk berbelok; gy, ga: meleset dan miring saat menyentuh; diam_s: lama tertahan sebelum mundur
BATAS = dict(maju_mm_s=(100, 250), mundur_mm_s=(100, 250), diam_s=(.05, .6), v0=(.5, .85), kw=(1.5, 7.), ki=(0., 2.), ang=(8, 60), lam=(0., .8), d0=(100, 330), gy=(4., 12.), ga=(6., 18.), kb=(.3, 1.3), lebih_mm=(20, 120), baca_sudut_mm=(250, 900), lurus_mm=(230, 420), kp=(1.5, 7.), jeda=(.05, .8), ruang_mm=(2., 30.), belok=(10., 70.))
LATIHAN = [dict(pojok=True), dict(pojok=(230., 480.)), {}, dict(pojok=(250., 600.)), dict(jumlah=2)]           # bergantian tiap episode
def harga(h): return h[1] + 6 * (h[3] + max(0, h[2] - 1)) + 6 * (h[5] > 0) if h[0] else 60.                    # detik, ditambah 6 tiap mundur-ulang, sentuhan ulang, atau senggolan; gagal 60


def latih(menit=4.):
    cfg = baca_config(); r = random.Random(7); t0 = time.time(); beri = lambda q: {**cfg, "kendali": {**cfg["kendali"], **q}}
    with Pool() as P:
        def skor(Q, seeds):
            H = P.map(_satu, [(beri(q), s, LATIHAN[s % len(LATIHAN)]) for q in Q for s in seeds], 12); n = len(seeds); return [sum(map(harga, x)) / len(x) for i in range(len(Q)) for x in [[h for z in H[i * n:(i + 1) * n] for h in z]]]
        awal_ = {k: jepit(cfg["kendali"][k], *BATAS[k]) for k in BATAS}; dekat = lambda: {k: jepit(r.gauss(awal_[k], .2 * (b - a)), a, b) for k, (a, b) in BATAS.items()}; acak = lambda: {k: r.uniform(a, b) for k, (a, b) in BATAS.items()}
        Q = [awal_] + [acak() for _ in range(20)] + [dekat() for _ in range(35)]; S = skor(Q, range(1000, 1035)); elite = [q for _, q in sorted(zip(S, Q), key=lambda z: z[0])[:12]]; print(f"ronde 0: terbaik {min(S):.1f}, angka awal {S[0]:.1f} ({time.time()-t0:.0f} s)", flush=True); g = 0
        while time.time() - t0 < menit * 60 * .8:                  # persempit di sekitar yang terbaik
            g += 1; mu = {k: sum(q[k] for q in elite) / len(elite) for k in BATAS}; sd = {k: max((sum((q[k] - mu[k]) ** 2 for q in elite) / len(elite)) ** .5, .03 * (b - a)) for k, (a, b) in BATAS.items()}
            Q = elite[:4] + [{k: jepit(r.gauss(mu[k], sd[k] * 1.1), *BATAS[k]) for k in BATAS} for _ in range(28)]; S = skor(Q, range(2000 + 100 * g, 2060 + 100 * g)); elite = [q for _, q in sorted(zip(S, Q), key=lambda z: z[0])[:8]]; print(f"ronde {g}: terbaik {min(S):.1f} ({time.time()-t0:.0f} s)", flush=True)
        Q = elite[:4] + [mu, awal_]; S = skor(Q, range(9000, 9300)); best = Q[S.index(min(S))]
    cfg["kendali"].update({k: round(v, 3) for k, v in best.items()}); simpan_config(cfg); print("angka terbaik:", {k: cfg["kendali"][k] for k in BATAS}, "| nilai pemilihan", [round(v, 2) for v in S], "(terakhir = angka awal)")


KONDISI = [("dasar", {}), ("beanbag", dict(jenis="beanbag")), ("bola", dict(jenis="bola")), ("kubus", dict(jenis="kubus")), ("payload di pojok pandangan", dict(pojok=True)), ("payload di pojok, drone sudah dekat", dict(pojok=(230., 480.))), ("dua payload berturut-turut", dict(jumlah=2)),
           ("payload lebih miring (sd 15 derajat)", dict(miring=15.)), ("mendarat meleset 25 cm", dict(mendarat=250.)), ("beanbag, sudut terbaca 3x lebih goyang", dict(jenis="beanbag", sudut=3.)), ("batas menempel 3/4 hitungan", dict(tahan=.75)), ("batas menempel separuh hitungan", dict(tahan=.5)), ("tatakan licin, ikut terdorong", dict(licin=1.)), ("bola di tatakan sekarang (lebar 94,4 mm)", dict(jenis="bola", tabel="bola_asli")), ("lantai polos, 80% gerak lantai tidak terbaca", dict(buta=.8)),
           ("roda hanya nyala/mati", dict(nyala_mati=True)), ("ELRS mode Hybrid (7 tingkat nilai)", dict(tingkat=(-1., -.6, -.2, 0., .2, .6, 1.))), ("latensi 400-600 ms", dict(latensi=(.4, .6))), ("roda separuh lebih lambat", dict(laju=.5)), ("roda 1,5x lebih cepat", dict(laju=1.5)), ("roda seret, perintah kecil tidak bergerak", dict(mati=.5)), ("roda belum dikalibrasi", dict(kalibrasi=False)), ("drone di rekaman", dict(desain="rekaman"))]


def uji(n=400):
    cfg = baca_config()
    with Pool() as P:
        for nm, e in KONDISI: e = dict(e); c = copy.deepcopy(awal(cfg, e.pop("desain", cfg["desain"]))); c["roda"]["nyala_mati"] = bool(e.get("nyala_mati")); t = time.time(); print(f"{nm:44s}| {teks(ringkas(nilai(P, c, range(50000, 50000 + n), **e)))}   ({time.time()-t:.0f} s)", flush=True)


class Jam:                                                       # jam buatan untuk `mata`: tidak menunggu waktu sebenarnya
    def __init__(s): s.t = 1000.
    def perf_counter(s): return s.t
    def sleep(s, d): s.t += max(d, 0.)


def _mata(a):
    """Satu episode lewat pickup.py: kalibrasi roda, lalu dua kali mengambil kotak yang disarankan, atau (pojok) kotak yang paling ke samping."""
    global time; import queue; import cv2, pickup
    cfg, jenis, seed, pojok = a; cv2.setNumThreads(1); time = pickup.time = Jam(); S = KameraSim(cfg, jenis, seed); P = queue.Queue(); H, A, M = [], [], [None]; sisi = lambda k: abs(k["x"] + k["w"] / 2 - 640)
    def pilot():
        P.put(("kalibrasi", {"jenis": "roda"}))
        for _ in range(330): yield
        while True:
            t0 = time.perf_counter()
            while not (k := [k for k in M[0]["kotak"] if (k["depan"] and sisi(k) > 260 and k["jarak"] < 1000 if pojok else k["saran"])]):
                if time.perf_counter() - t0 > 10: A.append(None)     # dari sini tidak ada payload seperti itu: misi selesai, tidak dihitung gagal
                yield
            A.append(1); D = S.D; a0, isi, t0 = len(D.sentuh), sum(v is not None for v in D.isi.values()), time.perf_counter(); D.tabrak.clear(); P.put(("pilih", {"id": max(k, key=sisi)["id"]})); yield; yield; ulang = 0; lama = ""
            while M[0]["langkah"] != "SIAGA":
                p = M[0]["pesan"][:6]; ulang += p != lama and p in ("Belum ", "Tertin"); lama = p; yield
            p = M[0]["pesan"]; ada = sum(v is not None for v in D.isi.values()) > isi; H.append((ada, time.perf_counter() - t0, len(D.sentuh) - a0, ulang, ("" if ada == p.startswith("Berhasil") else "SALAH BACA: ") + p, len(D.tabrak))); yield
    q = pilot()
    def siar(d, im=None): M[0] = d; next(q)
    siar.n = 1; pickup.jalan(cfg, S, S, S, siar, P, simpan=lambda c: None, terus=lambda: len(H) < 2 and None not in A and time.perf_counter() < 1200); return H + [(False, 60., 0, 0, "tidak selesai", 0)] * (A.count(1) - len(H))


def mata(n=4):
    """Seperti uji, tetapi posisi clip dan gerak lantai dibaca dari gambar. Menangkap kesalahan baca yang tidak terlihat di uji."""
    cfg = baca_config(); J = [(j, p) for p in (False, True) for j in ("kubus", "bola", "beanbag")]; t = time.time()
    with Pool() as P:
        R = P.imap(_mata, [(cfg, j, s, p) for j, p in J for s in range(n)], 1)
        for j, p in J: Q = [next(R) for _ in range(n)]; print(f"{j + (' di pojok' if p else ''):17s}| {teks(ringkas([h for H in Q for h in H]))}   ({sum(map(len, Q))} pickup, {time.time()-t:.0f} s)", *(f"\n   episode {s}: {h[4]}, {h[2]} sentuhan, {h[3]} ulang, {h[1]:.0f} s" for s, H in enumerate(Q) for h in H if h[2] != 1 or h[3] or not h[4].startswith("Berhasil")), flush=True)


def cek():
    cfg = baca_config(); e = dict(kamera=0.)
    D = Dunia(cfg, 5, "kubus", **e); D.clip = []; log = []; t0 = D.t; ta = None                     # kalibrasi otomatis harus menemukan lagi angka roda yang sebenarnya
    while (u := urutan_kalibrasi(D.t - t0)) is not None:
        o = D.lihat()[1]; log.append((D.t - t0, *u, D.t - ta if ta else 0., o)); ta = D.t
        for _ in range(4): D.maju(u)
    k = hitung_kalibrasi(log); print("kalibrasi:", k, f"| sebenarnya: maju {D.vm:.0f} mm/s, putar {math.degrees(D.wm):.0f} deg/s, latensi {D.L:.2f} s")
    assert abs(k["maju_mm_s"] / D.vm - 1) < .15 and abs(k["putar_deg_s"] / math.degrees(D.wm) - 1) < .15 and abs(k["latensi_s"] - D.L) < .12 and abs(k["poros_ke_kamera_mm"] - D.B["kamera"]) < 15 and abs(k["arah_deg"]) < 1.5
    belok = 1000 * math.degrees((D.gr - D.gl) / (D.gr + D.gl) / D.b); print(f"menyerong {k['belok_deg_per_m']:.1f} derajat tiap meter, sebenarnya {belok:.1f}"); assert abs(k["belok_deg_per_m"] - belok) < 10
    D = Dunia(cfg, 3, "bola", kamera=0., geser=0., selisih=0.); b = D.bay["kiri"]; D.clip = [[D.x + D.dind * math.cos(D.a) - b * math.sin(D.a), D.y + D.dind * math.sin(D.a) + b * math.cos(D.a), D.a]]; k = KalibrasiBay(Kendali(cfg), "kiri"); u = (0., 0.)
    for _ in range(60): D.maju(u)
    while u is not None:                                          # kalibrasi bay: payload mulai dari dinding bay kiri
        for _ in range(4): D.maju(u)
        L, o = D.lihat(); u = k.step(D.t, L, o)
    h = k.hasil(); print("kalibrasi bay kiri:", h, "| sebenarnya:", (D.dind, b, 0.)); assert abs(h[0] - D.dind) < 8 and abs(h[1] - b) < 6 and abs(h[2]) < 6
    H = [episode(cfg, s, miring=0., mendarat=40., geser=0., selisih=0., **e)[0] for s in range(12)]; print("pickup tanpa gangguan:", ringkas(H)); assert sum(h[0] for h in H) >= 11, H
    H = [h for s in range(12) for h in episode(cfg, s, pojok=(230., 480.) if s % 2 else True)]; print("payload di pojok:", ringkas(H)); assert sum(h[0] for h in H) >= 11 and sum(h[0] and h[3] == 0 for h in H) >= 9, H
    global DIR; import kendali, tempfile; asal = DIR, kendali.CONFIG                  # menu 4: config lama di Jetson mendapat angka pengemudi yang baru, kalibrasinya tetap
    with tempfile.TemporaryDirectory() as DIR:
        kendali.CONFIG = os.path.join(DIR, "config.json"); simpan_config(cfg); os.rename(kendali.CONFIG, os.path.join(DIR, "config.bawaan.json"))
        lama = {**cfg, "kendali": {}, "roda": {**cfg["roda"], "maju_mm_s": 99., "belok_deg_per_m": 1.}}; simpan_config(lama); perbarui(); c = baca_config(); assert c["kendali"] == cfg["kendali"] and c["roda"] == lama["roda"], c
    DIR, kendali.CONFIG = asal
    print("cek lulus")


if __name__ == "__main__":
    kontak(); a = sys.argv[1:] or ["cek"]; f, j = {"latih": (latih, float), "uji": (uji, int), "mata": (mata, int), "cek": (cek, str), "pasang": (pasang, str), "perbarui": (perbarui, str)}[a[0]]; f(*map(j, a[1:2]))
