"""Lingkungan latihan pickup: drone beroda, mat 2x2 m dengan susunan payload resmi, kamera, dan kontak dengan bay.

  py -3.11 sim.py latih            cari angka pengendali terbaik (kendali.py), simpan ke config.json
  py -3.11 sim.py uji [jumlah]     nilai angka di config.json pada episode baru, untuk beberapa kondisi
  py -3.11 sim.py mata [jumlah]    uji lewat gambar tiruan dan program misi yang sebenarnya (pickup.py); lambat, beberapa menit
  py -3.11 sim.py oto [jumlah] [gambar per detik]     trainer: sekali tekan, dua payload diambil sendiri. Lewat pickup.py, tetapi letak clip langsung dari simulasi
  py -3.11 sim.py oto_gambar [jumlah]     sama, clip dan lantainya dibaca dari gambar tiruan; lambat
  py -3.11 sim.py misi [jumlah] [gambar per detik]    satu ronda penuh dari kombinasi meja saji yang acak, pilot hanya menekan T dan kadang salah tempat
  py -3.11 sim.py cek              cek cepat: kalibrasi otomatis, pickup tanpa gangguan, tahap misi, dan trainer
  py -3.11 sim.py pasang v17       isi config.json dengan ukuran drone dari DESAIN di kontak.py (v17, rekaman, atau tiga)
  tambahkan `tiga` di belakang uji, mata, oto, atau misi untuk drone 3 payload, apa pun yang dipakai config.json
  python3 sim.py perbarui          di Jetson, dijalankan oleh jalankan.bat menu 4

Yang diacak tiap episode: posisi mendarat, arah payload, kecepatan dan selisih roda, latensi, selip, kesalahan kamera, noise deteksi,
kuat magnet, tenaga roda, dan gesekan. Kecepatan roda, noise deteksi, dan tatakan yang diam diambil dari enam rekaman FPV tim (23 Desember 2026).
Hasil sentuhan (menempel atau tidak, dan di mana drone tertahan) dibaca dari kontak.json, buatan kontak.py.
"""
import copy, json, math, os, random, sys, time
import numpy as np
from multiprocessing import Pool
from bentuk import NAMA
from kendali import SISI, WARNA, KalibrasiBay, Kendali, Misi, Roda, baca_config, hitung_kalibrasi, jepit, lingkar, rusuk, simpan_config, urutan_kalibrasi
from kontak import DESAIN, SISTEM

DIR = os.path.dirname(os.path.abspath(__file__)); DT = .01
_K = {}


def kontak():
    if not _K:
        _K.update(json.load(open(os.path.join(DIR, "kontak.json"))))
        bay = lambda U: {n: {k: v for k, v in d.items() if k not in ("kamera", "laju", "naik")} for n, d in U.items()}      # hanya ukuran yang dipakai kontak.py
        if bay(_K.get("ukuran", {})) != bay(json.loads(json.dumps(DESAIN))): sys.exit("Ukuran drone di kontak.py sudah berubah. Jalankan dulu: py -3.11 kontak.py")
    return _K


def letak_bay(D): return dict(kiri=D["bidik"], kanan=-D["bidik"], **({"tengah": 0.} if "tengah" in D else {}))


def awal(cfg, ds):
    """Config dengan angka awal desain ds; di drone asli diperbaiki oleh kalibrasi roda dan bay."""
    D = DESAIN[ds]; naik = D.get("naik", 0.) - DESAIN[cfg["desain"]].get("naik", 0.); return {**cfg, "desain": ds, "kamera": {**cfg["kamera"], "tinggi_mm": round(cfg["kamera"]["tinggi_mm"] + naik, 1)}, "bay": {n + "_mm": v for n, v in letak_bay(D).items()}, "roda": {**cfg["roda"], "poros_ke_dinding_mm": D["dinding"], "poros_ke_kamera_mm": D["kamera"], "maju_mm_s": round(280 * D["laju"], 1), "putar_deg_s": round(60 * D["laju"] * 232 / D["roda"], 1)}}


def ganti(cfg, n):
    """Config untuk sistem n payload. Kalibrasi drone yang ditinggalkan disimpan di drone_lain, dan dipakai lagi bila kembali ke drone itu. Drone yang belum pernah dikalibrasi harus dikalibrasi dulu."""
    if len(cfg["bay"]) == n: return cfg
    ds, lain = SISTEM[n], {**cfg.get("drone_lain", {}), str(len(cfg["bay"])): {k: cfg[k] for k in ("desain", "kamera", "bay", "roda")}}; lama = lain.pop(str(n), None); c = awal(cfg, ds); c["roda"] = {k: v for k, v in c["roda"].items() if k not in ("belok_deg_per_m", "reda_s")}; return {**c, **(lama or {}), "drone_lain": lain}


def pasang(ds): simpan_config(awal(baca_config(), ds)); print(f"config.json memakai ukuran drone {ds}")


def perbarui():
    """Di Jetson sesudah program dikirim: angka pengemudi mengikuti programnya, hasil kalibrasi tetap."""
    with open(os.path.join(DIR, "config.bawaan.json"), encoding="utf-8") as f: b = json.load(f)
    c = baca_config() if os.path.exists(os.path.join(DIR, "config.json")) else b; sudah = "belok_deg_per_m" in c["roda"]
    simpan_config({**c, "kendali": b["kendali"], "roda": c["roda"] if sudah else awal(b, c["desain"])["roda"]}); print("Hasil kalibrasi di Jetson tidak diubah." if sudah else "Roda belum dikalibrasi: kalibrasi dulu lewat halaman web.")


# garis luar mekanisme dilihat dari atas, tiap 5-10 mm: batang penuntun, dinding bay, dan bagian belakang. Hasil: garisnya, dan banyaknya titik milik batang penuntun (tebal 7 mm), sisanya panel bay (3 mm)
_l = lambda x0, x1, y0, y1, n: np.c_[np.linspace(x0, x1, n), np.linspace(y0, y1, n)]
def garis(D): R, d, u = rusuk(D), D["dinding"], D["dinding"] + D["batang"][2]; l = R[-1] + 1.5; G = np.vstack([_l(105, u, y, y, 24) for y in R] + [_l(d, d + 93, y, y, 20) for y in R] + [_l(-16, d, y, y, 8) for y in (-l, l)] + [_l(-16, -16, -l, l, 24)]); return G, np.arange(len(G)) < 24 * len(R)


def susunan(jenis, r):
    """Payload resmi di mat 2x2 m (x, y, arah hadap clip menjauhi pusat). Lingkaran 1,5 m; kubus 3x2 berjarak 0,75 m dari tengah."""
    if jenis == "kubus": P = [(x, y) for x in (-750., 0., 750.) for y in (-750., 750.)]
    else: n = 12 if jenis == "beanbag" else 6; P = [(750 * math.cos(2 * math.pi * i / n), 750 * math.sin(2 * math.pi * i / n)) for i in range(n)]
    return [[x + r.gauss(0, 15), y + r.gauss(0, 15), math.atan2(y, x) + r.gauss(0, math.radians(r.miring))] for x, y in P]


class Dunia:
    """Drone dan payload. Clip = [x, y, arah] titik tengah muka clip; arah menunjuk dari muka clip ke payload. kosong: tatakan yang payload-nya sudah diambil."""

    def __init__(s, cfg, seed, jenis=None, **e):
        s.e = dict(ubah={}, laju=1., mendarat=150., miring=8., vmaks=(210, 340), putar=(.35, .8), latensi=(.15, .40), selisih=.08, mati=.12, geser=3., kamera=1., nyala_mati=False, tingkat=None, buta=.03, tahan=1., sudut=1., fps=25., licin=.1, tabel=None); s.e.update(e); e = s.e; B = s.B = {**DESAIN[cfg["desain"]], **e["ubah"]}; s.K = kontak()[cfg["desain"]]; s.b = B["roda"] / 2; s.bay = letak_bay(B); s.KT = kontak().get(B.get("tengah")); s.garis, s.batang = garis(B); s.atas = B.get("batang_z", 71.) > 80          # atas: batang penuntunnya lewat di atas kubus dan hanya mengenai puncak bola
        r = s.r = random.Random(seed); r.miring = e["miring"]; s.jenis = jenis or r.choice(["beanbag", "bola", "kubus"]); s.clip = susunan(s.jenis, r); s.cfg = cfg
        s.x, s.y, s.a = r.uniform(-1, 1) * e["mendarat"], r.uniform(-1, 1) * e["mendarat"], r.uniform(-math.pi, math.pi); s.v = s.w = 0.; s.t = 0.; s.isi = {n: None for n in s.bay}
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
            if math.hypot(X + 62 * math.cos(A) - 102, Y + 62 * math.sin(A)) > 132 + s.B["batang"][0]: continue
            if s.jenis == "kubus" and i < len(s.clip) and s.v > 5 and s._ujung(z): s.tabrak.add(i); s.kosong.append(c); s.clip[i] = None; continue      # kubusnya jatuh dari tatakan
            n = min(s.bay, key=lambda n: abs(Y - s.bay[n])); y = Y - s.bay[n]; g = -1 if n == "kanan" else 1
            if D < s.B["batang"][2] - 18 and abs(y) < 27 and abs(A) < .74:                            # di mulut bay; bay kanan = cermin bay kiri
                if i >= len(s.clip): continue                                       # tatakan kosong yang baru ditinggalkan
                K = (s.KT if n == "tengah" else s.K)[s.e["tabel"] or s.jenis][s.kond]; T = lambda q, e=1.: hasil(K[q], g * y / e, g * A / e); dx = T("dx") if s.isi[n] is None else 110.
                if s.v > 0 and D <= dx: ok = s.isi[n] is None and T("ikut", s.e["tahan"]) > .5; s.kena = [i, n, ok, 0., z, (s.dind + dx, s.bay[n] + g * T("dy"), g * math.radians(T("da"))) if s.isi[n] is None else z]; s.sentuh.append((i, n, round(y, 1), round(math.degrees(A), 1), ok)); return
            elif s._tusuk(c) > 3 and s._tusuk(c) > (d := s._tusuk(c, p) + 1e-6):    # putarannya batal; geraknya juga batal kalau masih menekan. Jadi drone masih bisa bergeser lepas
                s.a, s.w = p[2], 0.; s.tabrak.add(i)
                if s._tusuk(c) > d: s.x, s.y, s.v = p[0], p[1], 0.
                return

    def _tusuk(s, q, p=None):
        """Seberapa dalam (mm) rangka bay masuk ke payload atau tatakan q bila drone di pose p. Negatif: jaraknya."""
        X, Y, a = p or (s.x, s.y, s.a); c, n = math.cos(a), math.sin(a); x, y = X + c * s.garis[:, 0] - n * s.garis[:, 1] - q[0], Y + n * s.garis[:, 0] + c * s.garis[:, 1] - q[1]; m, k = math.cos(q[2]), math.sin(q[2]); u, v = m * x + k * y, np.abs(-k * x + m * y)
        if s.jenis == "bola": return float((np.where(s.batang, 20. if s.atas else 40.5, 47) - np.hypot(u - 74, v)).max())           # batang penuntun lewat di atas tatakan bola, jadi yang kena bolanya
        if s.jenis == "kubus" and s.atas: u = np.where(s.batang, -1e3, u)
        a, b, h = np.where(s.batang, *([[22.5], [90.5], [32.5]], [[23.5], [90.5], [33.5]]) if s.jenis == "kubus" else ([[8.5], [119.5], [19.]], [[10.5], [119.5], [20.]])); return float(np.minimum(np.minimum(u - a, b - u), h - v).max())

    def _ujung(s, z):
        """Apakah ujung batang penuntun baru saja menabrak muka depan kubus z = (x, y, sudut) kerangka badan. Kubus menonjol 5 cm di atas tatakannya, jadi terdorong jatuh. Di simulator pilot (3D) batasnya sama: meleset sekitar 15 mm bila lurus."""
        if s.atas: return False
        X, Y, A = z; c, n = math.cos(A), math.sin(A); x = s.dind + s.B["batang"][2] - 3.5 - X
        return any(0 < c * x + n * (y - Y) - 22.5 < 6 and abs(-n * x + c * (y - Y)) < 31.5 for y in rusuk(s.B))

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
        r = s.r; p = s._kamera(s.lalu(s.t - s.L * .7)); out = []; s.nomor = []
        for i, c in enumerate(s.clip):
            if c is None: continue
            dx, dy = c[0] - p[0], c[1] - p[1]; n, m = math.cos(p[2]), math.sin(p[2]); x, y, a = n * dx + m * dy, -m * dx + n * dy, lingkar(c[2] - p[2]); d = math.hypot(x, y); b = math.atan2(y, x)
            if x < 75 or abs(b) > math.radians(62) or d > 1700 or abs(lingkar(a - b)) > math.radians(75) or r.random() < .04 + .10 * (d > 1000): continue
            q = s.sk * (1 + r.gauss(0, .015 + d / 3e4)); b += r.gauss(0, .009); ya = a + s.sy + (r.gauss(0, math.radians(2 + d / 100) * s.e["sudut"]) if r.random() > .04 else math.radians(r.uniform(-45, 45))); out.append((q * d * math.cos(b), q * d * math.sin(b), ya)); s.nomor.append(i)
        o, s.p0 = getattr(s, "p0", None), p
        if o is None or r.random() < s.e["buta"]: return out, None
        c, n = math.cos(p[2]), math.sin(p[2]); dx, dy = (o[0] - p[0]) * s.so, (o[1] - p[1]) * s.so; return out, (lingkar(o[2] - p[2]) + r.gauss(0, .0012), c * dx + n * dy + r.gauss(0, .35), -n * dx + c * dy + r.gauss(0, .35))


def hasil(T, y, a):
    """Nilai tabel kontak terdekat. Baris: meleset -25..25 mm tiap 2,5; kolom: sudut -40..40 derajat tiap 5."""
    return T[int(jepit(round((y + 25) / 2.5), 0, 20))][int(jepit(round((math.degrees(a) + 40) / 5), 0, 16))]


class KameraSim:
    """Pengganti kamera, detektor, dan radio untuk `pickup.py --sim`. Dunia berjalan menurut jam; gambarnya digambar dari posisi drone.
    Bila 3 detik diam dan tidak ada clip di depan, "pilot" memutar drone pelan-pelan sampai ada payload terlihat.
    Untuk oto(): pilot False = drone tidak diputar. asli True = seperti radio asli, sakelar trainernya tidak terlihat oleh program: selama mati, perintah roda tidak sampai. terbang: drone dibawa pergi, payload tidak terlihat."""
    esp = 2; pilot = True; asli = mati = terbang = False; tempat = None; pindah = 0.          # tempat: fungsi yang memberi jenis payload yang diminta misi. Bila berganti dan bay sudah kosong, drone "terbang" 2,5 detik ke sana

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
    def bentuk(s, im, q): p = s.np.full(3, .05); p[s.D.r.randrange(3) if s.D.r.random() < .1 else NAMA.index(s.D.jenis)] = .9; return p          # pengganti bentuk.py: payload tiruan di sini tidak mirip aslinya. Sengaja sering salah baca

    def _maju(s):
        s.tn = max(s.tn + s.dt, time.perf_counter() - s.dt); time.sleep(max(0, s.tn - time.perf_counter())); now = time.perf_counter()
        if s.pindah: s.terbang = now < s.pindah; s.pindah *= s.terbang
        if s.tempat and s.tempat() != s.jenis and not any(v is not None for v in s.D.isi.values()): s.jenis = s.tempat(); s.seed += 1; s.D = Dunia(s.cfg, s.seed, s.jenis); s.pindah, s.terbang = now + 2.5, True
        cari = s.pilot and now - s.gerak > 3 and not any(d["depan"] > .5 for d in s.det)
        while s.t < now: s.D.maju((0., 0.) if s.mati or s.terbang else (0., .5) if cari else s.u); s.t += DT
        if s.terbang: s.D.x, s.D.y, s.D.a = (q + s.D.r.uniform(-1, 1) * m for q, m in zip((s.D.x, s.D.y, s.D.a), (40, 40, .1)))
        return now

    def ambil(s):
        now = s._maju(); D, k, np, cv = s.D, s.k, s.np, s.cv; p = D._kamera(D.lalu(D.t - D.L * .7)); c, n = math.cos(p[2]), math.sin(p[2]); s.det = []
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
            if D.r.random() > .03 and not s.terbang: s.det.append(dict(q=Q + np.array([[D.r.gauss(0, 1.2) for _ in "xy"] for _ in range(4)]), skor=.9, depan=.95 if muka else .1))
        s.det.reverse(); cv.fillPoly(im, [np.array(a, np.int32) for a in s.cfg["kamera"]["stik_px"][:1]], (70, 190, 90)); return now, im


def episode(cfg, seed, jumlah=1, rekam=None, kalibrasi=True, pojok=False, **e):
    """Ambil `jumlah` payload. kalibrasi: roda sudah dikalibrasi, dengan sisa kesalahan seperti hasil kalibrasi otomatis. pojok: True, atau (a, b) mm, lihat Dunia.taruh.
    Hasil per payload: (berhasil, detik, sentuhan, mundur-ulang, alasan, payload yang tersenggol)."""
    D = Dunia(cfg, seed, **e); q = random.Random(seed + 10 ** 6)
    if kalibrasi: cfg = {**cfg, "roda": {**cfg["roda"], "maju_mm_s": D.vm * (1 + q.gauss(0, .03)), "putar_deg_s": math.degrees(D.vm / D.b if D.e["nyala_mati"] else D.wm) * (1 + q.gauss(0, .03)), "latensi_s": D.L + D.tau + q.gauss(0, .02), "reda_s": max(D.tau + q.gauss(0, .02), .04), "belok_deg_per_m": 1000 * math.degrees((D.gr - D.gl) / (D.gr + D.gl) / D.b) + q.gauss(0, 4)}}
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
SETEL = None
def setelan(): c = baca_config(); return awal(c, SETEL) if SETEL else c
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
    cfg = setelan()
    with Pool() as P:
        for nm, e in KONDISI: e = dict(e); c = copy.deepcopy(awal(cfg, e.pop("desain", cfg["desain"]))); c["roda"]["nyala_mati"] = bool(e.get("nyala_mati")); t = time.time(); print(f"{nm:44s}| {teks(ringkas(nilai(P, c, range(50000, 50000 + n), **e)))}   ({time.time()-t:.0f} s)", flush=True)


def baris(cfg, jenis, seed): U = Misi({"bay": cfg["bay"]}); U.atur({"latihan": [["merah", "hijau", "merah"], ["merah"] * 3, ["hijau"] * 3][seed % 3][:len(U.bay)] if jenis == "beanbag" else [jenis] * len(U.bay)}); return U


class Jam:                                                       # jam buatan untuk `mata`: tidak menunggu waktu sebenarnya
    def __init__(s): s.t = 1000.
    def perf_counter(s): return s.t
    def sleep(s, d): s.t += max(d, 0.)


def _mata(a):
    """Satu episode lewat pickup.py: kalibrasi roda, lalu dua kali mengambil kotak yang disarankan, atau (pojok) kotak yang paling ke samping."""
    global time; import queue; import cv2, pickup
    cfg, jenis, seed, pojok = a; cv2.setNumThreads(1); time = pickup.time = Jam(); S = KameraSim(cfg, jenis, seed); P = queue.Queue(); H, A, M = [], [], [None]; U = baris(cfg, jenis, seed); sisi = lambda k: abs(k["x"] + k["w"] / 2 - 640)
    def pilot():
        P.put(("kalibrasi", {"jenis": "roda"}))
        for _ in range(330): yield
        while True:
            t0 = time.perf_counter()
            while not (k := [k for k in M[0]["kotak"] if (k["depan"] and sisi(k) > 260 and k["jarak"] < 1000 and k["warna"] in [j for j, _ in U.mau()] if pojok else k["saran"])]):
                if time.perf_counter() - t0 > 10: A.append(None)     # dari sini tidak ada payload seperti itu: misi selesai, tidak dihitung gagal
                yield
            A.append(1); D = S.D; a0, isi, t0 = len(D.sentuh), sum(v is not None for v in D.isi.values()), time.perf_counter(); D.tabrak.clear(); P.put(("pilih", {"id": max(k, key=sisi)["id"]})); yield; yield; ulang = 0; lama = ""
            while M[0]["langkah"] != "SIAGA":
                p = M[0]["pesan"][:6]; ulang += p != lama and p in ("Belum ", "Tertin"); lama = p; yield
            p = M[0]["pesan"]; ada = sum(v is not None for v in D.isi.values()) > isi; H.append((ada, time.perf_counter() - t0, len(D.sentuh) - a0, ulang, ("" if ada == p.startswith("Berhasil") else "SALAH BACA: ") + p, len(D.tabrak))); yield
    q = pilot()
    def siar(d, im=None): M[0] = d; next(q)
    siar.n = 1; pickup.jalan(cfg, S, S, S, siar, P, simpan=lambda c: None, terus=lambda: len(H) < 2 and None not in A and time.perf_counter() < 1200, U=U); return H + [(False, 60., 0, 0, "tidak selesai", 0)] * (A.count(1) - len(H))


def mata(n=4):
    """Seperti uji, tetapi posisi clip dan gerak lantai dibaca dari gambar. Menangkap kesalahan baca yang tidak terlihat di uji."""
    cfg = setelan(); J = [(j, p) for p in (False, True) for j in ("kubus", "bola", "beanbag")]; t = time.time()
    with Pool() as P:
        R = P.imap(_mata, [(cfg, j, s, p) for j, p in J for s in range(n)], 1)
        for j, p in J: Q = [next(R) for _ in range(n)]; print(f"{j + (' di pojok' if p else ''):17s}| {teks(ringkas([h for H in Q for h in H]))}   ({sum(map(len, Q))} pickup, {time.time()-t:.0f} s)", *(f"\n   episode {s}: {h[4]}, {h[2]} sentuhan, {h[3]} ulang, {h[1]:.0f} s" for s, H in enumerate(Q) for h in H if h[2] != 1 or h[3] or not h[4].startswith("Berhasil")), flush=True)


class Cepat(KameraSim):
    """KameraSim tanpa gambar, untuk oto: letak clip dan gerak lantai langsung dari Dunia, lengkap dengan salah bacanya. Yang diuji tinggal keputusan pickup.py dan kendali.py, ratusan kali dalam semenit."""
    shape = 720, 1280, 3; __getitem__ = astype = lambda s, *_: s                       # sekaligus menjadi gambarnya

    def __init__(s, *a):
        super().__init__(*a); import pickup; from types import SimpleNamespace as N; np = s.np; sama = lambda im, *_, **k: im
        pickup.cv2 = N(cvtColor=sama, resize=sama, max=sama, absdiff=lambda *_: np.ones(1), COLOR_BGR2GRAY=0, INTER_AREA=0); pickup.rapikan = lambda g, q: (q, 0); pickup.hijau = lambda im, q: bool(q[1, 1]); pickup.rona = lambda *_: (0., 0.)
        pickup.Kamera = lambda cfg: N(utuh=lambda q: True, kasar=lambda q: (*q[0], 30.), pose=lambda q: (np.array([*q[0], q[1, 0], 0., 0.]), 0.)); pickup.Odometri = lambda *_: lambda *_: s.o

    def ambil(s): now = s._maju(); C, s.o = s.D.lihat(); s.det = [] if s.terbang else [dict(q=np.array([[x, y], [a, 1. - i % 2], [0, 0], [x, y]]), skor=.9, depan=.95) for (x, y, a), i in zip(C, s.D.nomor)]; return now, s


def _oto(a):
    """Dua kali trainer di satu episode, semua bay diisi tiap kali. asli: lewat radio sungguhan, jadi program hanya menunggu; sakelarnya dinyalakan 3 detik kemudian, lalu drone terbang pergi dan mendarat lagi."""
    global time; import queue; import cv2, pickup
    cfg, jenis, seed, asli, fps, gambar = a; cv2.setNumThreads(1); time = pickup.time = Jam(); S = (KameraSim if gambar else Cepat)(cfg, jenis, seed, fps); S.pilot, S.asli = False, asli; P = queue.Queue(); H, M = [], [None]; U = baris(cfg, jenis, seed); beku = lambda: M[0]["langkah"] == "SIAGA"
    def pilot():
        P.put(("kalibrasi", {"jenis": "roda"}))
        for _ in range(330): yield
        for k in range(2):
            D = S.D; t0 = time.perf_counter(); a0 = len(D.sentuh); D.tabrak.clear()
            if asli:                                               # terbang 6 detik, mendarat, tunggu 3 detik dengan sakelar mati: drone tidak boleh bergerak dan tidak boleh ada yang dicatat
                S.mati, S.terbang = True, True
                for _ in range(150): yield
                b = Dunia(cfg, seed + 1000 * k + 500, jenis); D.x, D.y, D.a = b.x, b.y, b.a; S.terbang = False; t0 = time.perf_counter()
                while not M[0]["oto"]["tunggu"] and time.perf_counter() - t0 < 40:
                    if 2 < (time.perf_counter() - t0) % 4 < 3: D.a = lingkar(D.a + .02)       # yang diminta tidak terlihat: pilot memutar drone sedikit, lalu menunggu
                    yield
                p = D.x, D.y
                for _ in range(75): yield
                t0 = time.perf_counter()
                while not M[0]["oto"]["tunggu"] and time.perf_counter() - t0 < 1: yield          # semua kotak sesekali terlewat sekejap
                assert (D.x, D.y) == p and not any(D.isi.values()) and M[0]["oto"]["tunggu"] and (H and H[-1][0] == 1 or not any(M[0]["bay"].values())), (seed, M[0]["pesan"], M[0]["bay"])       # baris yang baru terambil satu: yang satu itu dianggap masih dibawa
                S.mati = False; t0 = time.perf_counter()
                while M[0]["oto"]["tunggu"] and time.perf_counter() - t0 < 5: yield
            else: P.put(("trainer", {"nyala": True})); yield; yield
            while not beku() or time.perf_counter() - t0 < 1 or asli and M[0]["oto"]["tunggu"]: yield
            i = D.isi; n = sum(v is not None for v in i.values()); warna = jenis == "beanbag" and any(i[b] is not None and i[b] % 2 != (w == "merah") for b, w in U.bagi(U.latihan).items()); p = M[0]["pesan"]      # genap hijau, ganjil merah
            H.append((n, time.perf_counter() - t0, len(D.sentuh) - a0, warna, ("" if n == sum(M[0]["bay"].values()) else "SALAH CATAT: ") + p, len(D.tabrak))); S.mati = True
            if not asli: S.mati = False; [P.put(("bay", {"sisi": s, "isi": False})) for s in i]
            else: S.lepas(dict.fromkeys(i, False))           # payload dijatuhkan; program tidak diberi tahu
            for _ in range(50): yield
    q = pilot()
    def siar(d, im=None): M[0] = d; next(q, None)
    siar.n = 1; pickup.jalan(cfg, S, S, S, siar, P, simpan=lambda c: None, terus=lambda: len(H) < 2 and time.perf_counter() < 1400, U=U); return H + [(0, 60., 0, False, "tidak selesai: " + M[0]["pesan"], 0)] * (2 - len(H))


def oto(n=40, fps=25, gambar=False):
    """Trainer: sekali tekan harus mengisi semua bay. Beanbagnya bergantian merah di bay kanan dan hijau di kiri, dua merah, atau dua hijau. gambar: clip dan lantainya dibaca dari gambar, seperti di mata. Hasil: berapa kali yang tidak sempurna."""
    cfg = setelan(); b = len(cfg["bay"]); J = [(j, p) for p in (False, True) for j in ("beanbag", "bola", "kubus")]; t = time.time(); jelek = lambda h: h[0] < b or h[3] or h[5] > 0 or h[4].startswith("SALAH"); n_jelek = 0
    with Pool() as P:
        R = P.imap(_oto, [(cfg, j, s, p, fps, gambar) for j, p in J for s in range(n)], 1)
        for j, p in J:
            Q = [next(R) for _ in range(n)]; H = [h for q in Q for h in q]; n_jelek += sum(map(jelek, H)); T = sorted(h[1] for h in H if h[0] == b) or [0.]
            print(f"{j + (', radio asli' if p else ''):20s}| {b} payload {sum(h[0] == b for h in H)} dari {len(H)}, median {T[len(T) // 2]:.0f} s, paling lama {T[-1]:.0f} s | salah bay {sum(h[3] for h in H)} | salah catat {sum(h[4].startswith('SALAH') for h in H)} | menyenggol {sum(h[5] > 0 for h in H)}   ({time.time() - t:.0f} s)", *(f"\n   episode {s}: {h[0]} payload, {h[1]:.0f} s, {h[2]} sentuhan, {h[4]}" for s, q in enumerate(Q) for h in q if jelek(h)), flush=True)
    return n_jelek


def _misi(a):
    """Satu ronda penuh lewat pickup.py. Kombinasi mejanya acak dan pilot hanya menekan T, atau menyalakan sakelar trainer. Kadang bay dilepas satu-satu, dan kadang pilot mendarat di tempat yang salah.
    cara: simulator (tombol T, isi bay diketahui), kabel (radio asli tersambung USB), atau tebak (radio asli tanpa kabel). Hasil: dict jumlah tekan T, yang mengulang, yang dikoreksi pilot, pendaratan salah tempat, dan daftar kesalahannya."""
    global time; import queue; import cv2, pickup
    cfg, seed, cara, fps = a; cv2.setNumThreads(1); time = pickup.time = Jam(); S = Cepat(cfg, "beanbag", seed, fps); D, r, P, M = S.D, random.Random(seed), queue.Queue(), [None]; asli = cara != "simulator"; S.pilot, S.asli = False, asli; hasil = dict(tekan=0, ulang=0, koreksi=0, awas=0, salah=[], tamat=False)
    U = Misi({"bay": cfg["bay"]}); U.atur({"meja": [r.choice(WARNA) for _ in range(6)], "bola": r.choice(WARNA)}); urut = U.pasangan
    nama = lambda i: i if i is None or isinstance(i, str) else S.jenis if S.jenis != "beanbag" else WARNA[1 - i % 2]; diam = lambda: M[0]["langkah"] == "SIAGA" and not M[0]["oto"]["tunggu"]          # nomor genap hijau, ganjil merah

    def tunggu(detik, sampai=lambda: False):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < detik and not sampai(): yield

    def terbang(jenis, lepas=()):
        S.mati, S.terbang = asli, True; yield from tunggu(2)
        for n in lepas:
            D.isi[n] = None
            if cara != "tebak": P.put(("bay", {"sisi": n, "isi": False, "lantai": False}))
            yield from tunggu(.6)
        yield from tunggu(3); b = Dunia(cfg, r.randrange(10 ** 9), jenis); D.jenis = S.jenis = jenis; D.clip, D.kosong, D.kena, D.x, D.y, D.a, D.v, D.w = b.clip, [], None, b.x, b.y, b.a, 0., 0.; S.terbang = False; yield from tunggu(r.uniform(.2, 2))

    def tekan(harap):                                            # harap: {bay: payload} sesudahnya. Kosong: tempatnya salah, jadi drone harus diam
        lama = {n: nama(i) for n, i in D.isi.items()}; p = D.x, D.y, D.a; mau = {**lama, **harap}
        for k in range(1 if not harap else 3):
            hasil["tekan"] += 1; hasil["ulang"] += k > 0
            if asli:                                             # pilot menghadapkan drone ke payload bila perlu, lalu menyalakan sakelarnya. Selama sakelar mati drone tidak boleh bergerak
                t0 = time.perf_counter()
                while harap and not M[0]["oto"]["tunggu"] and time.perf_counter() - t0 < 40:
                    if time.perf_counter() - t0 > 3: D.a = lingkar(D.a + .5 / fps)
                    yield
                if harap and not M[0]["oto"]["tunggu"]: hasil["salah"].append(f"tidak siap di {S.jenis}: {M[0]['pesan']} | {U.arahan}")
                S.mati = False; yield from tunggu(3 if harap else 6, lambda: M[0]["langkah"] != "SIAGA")
            else: P.put(("trainer", {"nyala": True})); yield; yield
            yield from tunggu(100, diam); S.mati = asli; yield from tunggu(.5)
            if not harap:
                hasil["awas"] += 1; a = M[0]["oto"]["awas"]
                if not a or math.dist((D.x, D.y), p[:2]) > 60 or {n: nama(i) for n, i in D.isi.items()} != lama: hasil["salah"].append(f"di {S.jenis} tanpa peringatan: {a or M[0]['pesan']} | {U.arahan}")
                return
            if {n: nama(i) for n, i in D.isi.items()} == mau: break
            for n in harap:                                      # program mengira terambil, padahal payloadnya jatuh: pilot membuka magnetnya selagi di lantai, atau operator menekan tahapnya di panel
                if D.isi[n] is None and U.isi[n]: hasil["koreksi"] += 1; P.put(("bay", {"sisi": n, "isi": False, "lantai": True})) if cara != "tebak" else U.atur({"tahap": {n: U.tahap[n] - 1}})
            if asli or k: yield from terbang(S.jenis)            # belum lengkap: tekan lagi, lalu naik sebentar dan mendarat di tempat lain
        kini = {n: nama(i) for n, i in D.isi.items()}; D.isi.update(kini)
        if kini != mau: hasil["salah"].append(f"di {S.jenis} seharusnya {mau}, ternyata {kini}: {M[0]['pesan']} | {U.arahan}")

    def pilot():
        P.put(("radio", {"ada": cara != "tebak"})); P.put(("kalibrasi", {"jenis": "roda"})); yield from tunggu(13); bentuk = U.lanjut; sisa = ()
        for p in urut:
            B = U.bagi(p); BAY = [*B]; yield from terbang("beanbag", sisa); yield from tekan(B); K = {n: bentuk[w] for n, w in B.items()}; bay = r.sample(BAY, len(BAY))
            serentak = r.random() < .5 or cara == "tebak" and len({*p}) < len(p)          # dua beanbag dijatuhkan sekaligus, atau satu dulu. Tanpa kabel, dua yang sejenis selalu dikira sudah jatuh keduanya
            tujuan = [[n for n in BAY if K[n] == K[bay[0]]], [n for n in BAY if K[n] != K[bay[0]]]] if serentak else [[n] for n in bay]; bawa = list(BAY) if serentak else bay[:1]
            tujuan = [T for T in tujuan if T]
            for i, T in enumerate(tujuan):
                salah = [j for j in ("bola", "kubus") if j not in ([K[n] for n in BAY] if serentak else [K[T[0]]])]
                if r.random() < .5 and salah and (cara != "tebak" or len({*p}) == 1): yield from terbang(salah[0], bawa); bawa = []; yield from tekan({})
                yield from terbang(K[T[0]], bawa); yield from tekan({n: K[n] for n in T}); bawa = [n for q in tujuan[i:i + 2] for n in q if D.isi[n] is not None] if not serentak else []          # yang baru diambil ditaruh di meja, lalu beanbag berikutnya dijatuhkan
            sisa = [n for n in D.isi if D.isi[n] is not None]
        yield from terbang("beanbag", sisa); yield from tunggu(4); hasil["tamat"] = U.arahan == "Semua misi selesai"
        if not hasil["tamat"]: hasil["salah"].append(f"belum tamat: {U.arahan} {U.ke} {U.tahap}")
        hasil["usai"] = True
    q = pilot()
    def siar(d, im=None): M[0] = d; next(q, None)
    siar.n = 1; pickup.jalan(cfg, S, S, S, siar, P, simpan=lambda c: None, terus=lambda: "usai" not in hasil and time.perf_counter() < 3000, U=U); return hasil


def misi(n=30, fps=15):
    """Banyak ronda penuh. Hasil: jumlah ronda yang tidak sempurna."""
    cfg = setelan(); C = "simulator", "kabel", "tebak"; t = time.time(); jelek = 0
    with Pool() as P:
        R = P.imap(_misi, [(cfg, s, c, fps) for c in C for s in range(n)], 1)
        for c in C:
            Q = [next(R) for _ in range(n)]; b = [q for q in Q if q["salah"] or not q["tamat"]]; jelek += len(b)
            print(f"{c:10s}| {n - len(b)} dari {n} ronda selesai tanpa kesalahan | {sum(q['tekan'] for q in Q)} kali T, {sum(q['ulang'] for q in Q)} di antaranya mengulang, {sum(q['koreksi'] for q in Q)} dikoreksi | {sum(q['awas'] for q in Q)} kali salah tempat   ({time.time() - t:.0f} s)", *(f"\n   ronda {s}: {x}" for s, q in enumerate(Q) for x in q["salah"] or [""] * (not q["tamat"])), flush=True)
    return jelek


def cek():
    cfg = baca_config(); e = dict(kamera=0.)
    D = Dunia(cfg, 5, "kubus", **e); D.clip = []; log = []; t0 = D.t; ta = None                     # kalibrasi otomatis harus menemukan lagi angka roda yang sebenarnya
    while (u := urutan_kalibrasi(D.t - t0)) is not None:
        o = D.lihat()[1]; log.append((D.t - t0, *u, D.t - ta if ta else 0., o)); ta = D.t
        for _ in range(4): D.maju(u)
    k = hitung_kalibrasi(log); print("kalibrasi:", k, f"| sebenarnya: maju {D.vm:.0f} mm/s, putar {math.degrees(D.wm):.0f} deg/s, latensi {D.L:.2f} s")
    assert abs(k["maju_mm_s"] / D.vm - 1) < .15 and abs(k["putar_deg_s"] / math.degrees(D.wm) - 1) < .15 and abs(k["latensi_s"] - D.L - D.tau) < .04 and abs(k["reda_s"] - D.tau) < .06 and abs(k["poros_ke_kamera_mm"] - D.B["kamera"]) < 15 and abs(k["arah_deg"]) < 1.5
    belok = 1000 * math.degrees((D.gr - D.gl) / (D.gr + D.gl) / D.b); print(f"menyerong {k['belok_deg_per_m']:.1f} derajat tiap meter, sebenarnya {belok:.1f}"); assert abs(k["belok_deg_per_m"] - belok) < 10
    D = Dunia(cfg, 3, "bola", kamera=0., geser=0., selisih=0.); b = D.bay["kiri"]; D.clip = [[D.x + D.dind * math.cos(D.a) - b * math.sin(D.a), D.y + D.dind * math.sin(D.a) + b * math.cos(D.a), D.a]]; k = KalibrasiBay(Kendali(cfg), "kiri"); u = (0., 0.)
    for _ in range(60): D.maju(u)
    while u is not None:                                          # kalibrasi bay: payload mulai dari dinding bay kiri
        for _ in range(4): D.maju(u)
        L, o = D.lihat(); u = k.step(D.t, L, o)
    h = k.hasil(); print("kalibrasi bay kiri:", h, "| sebenarnya:", (D.dind, b, 0.)); assert abs(h[0] - D.dind) < 8 and abs(h[1] - b) < 6 and abs(h[2]) < 6
    H = [episode(cfg, s, miring=0., mendarat=40., geser=0., selisih=0., **e)[0] for s in range(12)]; print("pickup tanpa gangguan:", ringkas(H)); assert sum(h[0] for h in H) >= 11, H
    H = [h for s in range(12) for h in episode(cfg, s, pojok=(230., 480.) if s % 2 else True)]; print("payload di pojok:", ringkas(H)); assert sum(h[0] for h in H) >= 11 and sum(h[0] and h[3] == 0 for h in H) >= 9, H
    def jalani(U, *langkah):                                      # tiap langkah: (yang harus diminta misi, bay yang lalu diambil, bay yang lalu dilepas)
        for mau, ambil, lepas in langkah:
            assert U.mau() == mau, (U.mau(), mau, U.arahan)
            for n in ambil: U.isi[n] = True; U.samakan()
            for n in lepas: U.isi[n] = False; U.samakan()
    m, h, dua = "merah", "hijau", ("kiri", "kanan"); U = Misi(); assert U.mau() == [] and U.arahan == "Isi dulu kombinasi meja saji" and U.atur({"meja": [m, h, m, m, h, h]}) and U.pasangan == [[m, m], [h, h], [m, h]]
    jalani(U, ([(m, None)] * 2, dua, dua), ([("kubus", None)] * 2, dua, dua), ([(h, None)] * 2, dua, ["kiri"]), ([("bola", "kiri")], ["kiri"], ["kiri", "kanan"]), ([("bola", "kanan")], ["kanan"], ["kanan"]))          # buku aturan halaman 10 dan 12: kubus sesudah beanbag merah, bola sesudah hijau
    jalani(U, ([(m, "kanan"), (h, "kiri")], dua, ["kiri"])); assert U.awas("kubus").startswith("Salah tempat: ini kubus") and U.awas("bola") == "" == U.awas(None); jalani(U, ([("bola", "kiri")], ["kiri"], ["kanan"]), ([("kubus", "kanan")], ["kanan"], dua)); assert U.arahan == "Semua misi selesai" and U.mau() == []
    assert U.atur({"ke": 0, "bola": m, "kanan": h}) and U.lanjut == {m: "bola", h: "kubus"}; jalani(U, ([(m, None)] * 2, dua, []), ([], [], dua), ([("bola", None)] * 2, [], []))
    U.isi["kiri"] = True; U.samakan(); U.isi["kiri"] = False; U.samakan(True); assert U.mau() == [("bola", None)] * 2          # dilepas selagi di lantai: diambil lagi
    assert not any(U.atur(d) for d in ({"meja": [m] * 7}, {"meja": 5}, {"meja": ["bola"]}, {"meja": [[]]}, {"bola": "kubus"}, {"kanan": None}, {"ke": 9}, {"ke": True}, {"siaga": 1}, {"latihan": [m]}, {"latihan": [m, "bola"]}, {"tahap": {"atas": 1}}, {"tahap": {"kiri": 5}}, {"tahap": 3})) and U.mau() == [("bola", None)] * 2
    assert U.atur({"tahap": {"kiri": 3}}) and U.isi["kiri"] and U.mau() == [("bola", "kanan")] and U.atur({"meja": [m, m, h]}) and U.tahap["kiri"] == 3 and U.atur({"meja": [h, h]}) and U.mau() == [(h, None)] * 2          # koreksi operator, dan kombinasi yang dibetulkan di tengah jalan
    U = Misi(); U.atur({"meja": [m, h]}); jalani(U, ([(m, "kanan"), (h, "kiri")], dua, [])); U.tebak("beanbag"); assert U.mau() == []; U.tebak("bola"); jalani(U, ([("bola", "kiri")], ["kiri"], [])); U.tebak("kubus"); jalani(U, ([("kubus", "kanan")], ["kanan"], [])); U.tebak("beanbag"); assert U.arahan == "Semua misi selesai"          # tanpa kabel USB radio
    U = Misi({"bay": "123"}); tiga = "kanan", "kiri", "tengah"; assert U.atur({"meja": [m, h, m, h, h, h]}) and U.pasangan == [[h, h, h], [m, m, h]] and not U.atur({"latihan": [m, h]})          # sistem 3 payload: 3 sewarna dulu, lalu sisanya yang campur
    jalani(U, ([(h, None)] * 3, tiga, tiga), ([("bola", None)] * 3, tiga, tiga), ([(m, "kanan"), (h, "kiri"), (m, "tengah")], tiga, ["tengah"]), ([("kubus", "tengah")], ["tengah"], ["kiri", "kanan"]), ([("kubus", "kanan"), ("bola", "kiri")], ["kanan", "kiri"], tiga)); assert U.arahan == "Semua misi selesai"
    U.atur({"ke": 1}); U.isi.update(kanan=True, kiri=True, tengah=True); U.samakan(); U.tebak("kubus"); assert U.mau() == [("kubus", None)] * 2 and U.isi["kiri"]; U.pakai(2); assert U.mau() == [(m, None)] * 2 and [*U.isi] == ["kiri", "kanan"]
    c3 = ganti(ganti(ganti(cfg, 3), 2), 3); assert len(c3["bay"]) == 3 and ganti(c3, 2)["roda"] == cfg["roda"] and ganti(c3, 2)["kamera"] == cfg["kamera"] and abs(c3["kamera"]["tinggi_mm"] - cfg["kamera"]["tinggi_mm"] - 12.6) < .1          # kalibrasi tiap drone tidak tertukar
    c3 = awal(cfg, "tiga"); H = [h for s in range(12) for h in episode(c3, s, miring=0., mendarat=40., geser=0., selisih=0., **e)]; K = Kendali(c3); K.pilih(0., (140., -100., 0.), "kanan"); z = [*K.z]; K._baur((120., -90., .7)); assert [*K.z] == z; K._baur((150., -90., .7)); assert [*K.z] != z; print("drone 3 payload, pickup tanpa gangguan:", ringkas(H)); assert sum(h[0] for h in H) >= 11, H
    U = Misi(); U.atur({"meja": [m, m]}); jalani(U, ([(m, None)] * 2, dua, [])); U.tebak("bola"); assert U.awas("bola")
    global DIR; import kendali, tempfile; asal = DIR, kendali.CONFIG                  # menu 4: config lama di Jetson mendapat angka pengemudi yang baru, kalibrasinya tetap
    with tempfile.TemporaryDirectory() as DIR:
        kendali.CONFIG = os.path.join(DIR, "config.json"); simpan_config(cfg); os.rename(kendali.CONFIG, os.path.join(DIR, "config.bawaan.json"))
        lama = {**cfg, "kendali": {}, "roda": {**cfg["roda"], "maju_mm_s": 99., "belok_deg_per_m": 1.}}; simpan_config(lama); perbarui(); c = baca_config(); assert c["kendali"] == cfg["kendali"] and c["roda"] == lama["roda"], c
    DIR, kendali.CONFIG = asal; import pickup, types; L = pickup.Lacak(types.SimpleNamespace(kasar=lambda q: q, utuh=lambda q: True)); lihat = lambda t, x: [k["id"] for k in L(t, [dict(q=(x, 0., 30.), skor=.9, depan=.9)], (0., 0., 0.), False)]
    assert lihat(0., 500.) == [1] and lihat(1., 900.) == [2]; L.tahan = [1]; assert lihat(2., 500.) == [3]          # kotak 1 sudah terlupakan, tetapi nomornya masih ada di rencana trainer: tidak boleh pindah ke payload lain
    L.teliti(L.T[3], 400., 0., 0.); assert lihat(3., 500.) == [3] and abs(L.T[3]["xy"][0] - 400.) < 1          # tinggi kotaknya menunjukkan 500 mm, 4 sudutnya 400: sejak itu letaknya ikut dikoreksi
    K = Kendali(cfg); assert K.pasangan({1: ("putih", (K.dinding, K.bay["kanan"], 0.)), 2: ("putih", (700., 0., 0.))}, [("kubus", None)], ["kiri", "kanan"])[1] == [(1, "kanan")]          # payload yang sudah di dalam bay tetapi belum tercatat, misalnya sesudah macet: jalurnya kosong
    assert oto(2) < 2          # dari 24 kali trainer. 1-2% misi acak memang menyenggol payload lain
    assert misi(2) < 2
    print("cek lulus")


if __name__ == "__main__":
    kontak(); a = sys.argv[1:] or ["cek"]; SETEL = a.pop() if a[0] not in ("pasang", "cek") and a[-1] in SISTEM.values() else None; f, j = {"latih": (latih, float), "uji": (uji, int), "mata": (mata, int), "oto": (oto, int), "misi": (misi, int), "oto_gambar": (lambda n=3: oto(n, gambar=True), int), "cek": (cek, str), "pasang": (pasang, str), "perbarui": (perbarui, str)}[a[0]]; f(*map(j, a[1:3]))
