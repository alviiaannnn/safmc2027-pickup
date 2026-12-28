"""Urutan langkah pickup dan pengemudi roda. Dipakai sama persis oleh sim.py (latihan) dan pickup.py (drone asli).

Kerangka kamera : x maju, y kiri, dari titik di lantai tepat di bawah kamera.
Kerangka badan  : x maju, y kiri, dari tengah poros roda. Satuan mm, detik, radian; putar positif = ke kiri.
"""
import json, math, os
from bisect import bisect
from collections import deque
import numpy as np

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")


def baca_config():
    with open(CONFIG, encoding="utf-8") as f: return json.load(f)


def simpan_config(cfg):                                          # ditulis ke berkas sementara dulu, jadi config lama tidak rusak bila terputus
    t, d = "", 0
    for b in json.dumps(cfg, indent=2, ensure_ascii=False).splitlines(): t += b.strip() + " " * b.endswith(",") if d else "\n" + b; d += b.count("[") - b.count("]")       # daftar angka ditulis sebaris
    t = t.strip().replace(", \n", ",\n")
    with open(CONFIG + ".baru", "w", encoding="utf-8") as f: f.write(t + "\n")
    os.replace(CONFIG + ".baru", CONFIG)


def jepit(v, a, b): return a if v < a else b if v > b else v
def lingkar(a): return (a + math.pi) % (2 * math.pi) - math.pi


# garis luar mekanisme dilihat dari atas, mm dari tengah poros roda: tiga batang penuntun, dinding bay, dan bagian belakang
_BADAN = np.vstack([np.c_[np.linspace(22, 220, 12), np.full(12, y)] for y in (-99, 0, 99)] + [np.c_[np.linspace(-16, 22, 3), np.full(3, y)] for y in (-100, 100)] + [np.c_[np.full(9, x), np.linspace(-100, 100, 9)] for x in (-16, 22)]).astype(float)


def _longgar(pose, halangan):
    """Jarak terkecil (mm) antara mekanisme dan payload sepanjang pose [(x, y, arah)]. halangan: [(x, y, arah)] clip; payload dianggap kotak 121 x 94 mm di belakangnya. Negatif = menyenggol."""
    if not halangan: return 1e9
    P = np.asarray(pose, float); c, n = np.cos(P[:, 2, None]), np.sin(P[:, 2, None]); x, y = P[:, 0, None] + c * _BADAN[:, 0] - n * _BADAN[:, 1], P[:, 1, None] + n * _BADAN[:, 0] + c * _BADAN[:, 1]; H = np.asarray(halangan, float)[:, None, None]
    dx, dy, m, k = x - H[..., 0], y - H[..., 1], np.cos(H[..., 2]), np.sin(H[..., 2]); u, v = m * dx + k * dy, np.abs(-k * dx + m * dy); return float(np.maximum(np.maximum(-u, u - 121), v - 47).min())


class Kendali:
    """step() dipanggil sekali per gambar dan mengembalikan (maju, putar) dalam -1..1. Putar positif = kiri."""

    def __init__(s, cfg):
        s.k, s.r, s.q = cfg["kamera"], cfg["roda"], cfg["kendali"]
        s.arah, s.dinding = math.radians(s.k["arah_deg"]), s.r["poros_ke_dinding_mm"]
        s.bay = {"kiri": cfg["bay"]["kiri_mm"], "kanan": cfg["bay"]["kanan_mm"]}; s.isi = {"kiri": False, "kanan": False}
        s.v0, s.vm, s.wm = min(s.q["v0"], s.q["maju_mm_s"] / s.r["maju_mm_s"]), min(1., s.q["mundur_mm_s"] / s.r["maju_mm_s"]), math.radians(s.r["putar_deg_s"])      # perintah untuk kecepatan yang sama di roda cepat maupun lambat
        s.kv = 1.; s.jum = [150., 150., .15 * math.radians(s.r.get("belok_deg_per_m", 0.))]; s.cmd = deque(maxlen=400); s.t = None; s._siaga("Pilih clip" if "belok_deg_per_m" in s.r else "Roda belum dikalibrasi: buka Kalibrasi dan suara")

    # ---------------------------------------------------------------- perintah pilot
    def _siaga(s, pesan): s.langkah, s.pesan, s.z, s.sisi, s.lihat = "SIAGA", pesan, None, None, deque(maxlen=12); s.sentuh = s.tolak = 0; s.i = s.diam = 0.; s.rute, s.tinjau, s.ns, s.lain, s.ragu = None, 0., 0, [], 0
    def batal(s, pesan="Dibatalkan pilot"): s._siaga(pesan)

    def pilih(s, t, clip, sisi=None):
        """clip = (x, y, yaw atau None) di kerangka kamera. Bay dipilih otomatis: yang kosong dan paling sedikit perlu berputar."""
        kosong = [n for n in s.bay if not s.isi[n]] if sisi is None else [sisi]
        if not kosong: s._siaga("Kedua bay sudah terisi"); return False
        s._siaga(""); s.z = [clip[0], clip[1], math.atan2(clip[1], clip[0]) if clip[2] is None else clip[2]]; X, Y, _ = s._badan(s.z)
        s.sisi = min(kosong, key=lambda n: abs(math.atan2(Y - s.bay[n], max(X - s.dinding, 80.)))); s._ke("DEKATI", t, f"Mendekati, bay {s.sisi}"); s.lihat.append(True); s.mulai = s.tampak = t; s.tinjau, s.ns = t + .2, clip[2] is not None; return True

    def _ke(s, langkah, t, pesan): s.langkah, s.t0, s.pesan = langkah, t, pesan; s.lihat.clear(); s.diam = 0.

    # ---------------------------------------------------------------- perkiraan posisi clip
    def _badan(s, z):
        c, n = math.cos(s.arah), math.sin(s.arah); return s.r["poros_ke_kamera_mm"] + c * z[0] - n * z[1], s.k["geser_kiri_mm"] + n * z[0] + c * z[1], lingkar(z[2] + s.arah)

    def _perintah(s, a, b):                                     # jarak dan putaran dari perintah yang dikirim antara waktu a dan b
        d = w = 0.; e = b
        for t, v, p in reversed(s.cmd):
            if t < e: d += v * (e - max(t, a)); w += p * (e - max(t, a)); e = max(t, a)
            if t <= a: break
        return d * s.r["maju_mm_s"] * s.kv, w * math.radians(s.r["putar_deg_s"])

    def _gerak(s, t, dt, odo):
        L = s.r["latensi_s"]; d, w = s._perintah(t - dt - L, t - L)
        if odo is not None:                                      # odometri dari lantai: juga mengoreksi skala kecepatan roda
            c, n = math.cos(s.arah), math.sin(s.arah); maju = -(c * odo[1] - n * odo[2]); mm = abs(d) / s.kv; g = 1 if d > 0 else -1; macet = mm > .3 and abs(maju) < .2 * mm
            if mm > .3 and abs(w) < .02 and not macet: s.jum = [s.jum[0] + g * maju, s.jum[1] + mm, s.jum[2] - g * (odo[0] + w)]; s.kv = jepit(s.jum[0] / s.jum[1], .4, 1.8)      # jum[2]: belok sendiri karena roda kiri dan kanan tidak sama
            if s.jum[1] > 600: s.jum = [v * .5 for v in s.jum]
            s.diam = s.diam + dt if macet or mm < .3 and abs(w) > .1 * s.wm * dt and abs(odo[0]) < .2 * abs(w) else 0.      # yang kedua: berputar di tempat, tapi perintahnya kalah oleh gesekan roda depan
        if s.z is None: return
        if odo is not None: a, tx, ty = odo
        else:                                                    # tanpa odometri: pakai perintah roda, diubah ke gerak titik di kerangka kamera
            a = -w - s.jum[2] / s.jum[1] * d / s.kv; X, Y, _ = s._badan(s.z); c, n = math.cos(a), math.sin(a); X2, Y2 = c * (X - d) - n * Y, n * (X - d) + c * Y
            ca, na = math.cos(s.arah), math.sin(s.arah); u, v = X2 - s.r["poros_ke_kamera_mm"], Y2 - s.k["geser_kiri_mm"]; s.z = [ca * u + na * v, -na * u + ca * v, lingkar(s.z[2] + a)]; return
        c, n = math.cos(a), math.sin(a); x, y, p = s.z; s.z = [c * x - n * y + tx, n * x + c * y + ty, lingkar(p + a)]

    def _cocok(s, clip, r):                                      # clip terdekat dari posisi yang diperkirakan
        b = min(clip, key=lambda m: math.hypot(m[0] - s.z[0], m[1] - s.z[1]), default=None)
        return b if b is not None and math.hypot(b[0] - s.z[0], b[1] - s.z[1]) < r else None

    def _baur(s, m):
        z, d = s.z, math.hypot(m[0], m[1]); g = jepit(.55 - d / 2500, .2, .5); z[0] += g * (m[0] - z[0]); z[1] += g * (m[1] - z[1])
        if m[2] is not None: s.ns += 1; z[2] = lingkar(z[2] + max(.3 / (1 + (d / 250) ** 2) if d < s.q["baca_sudut_mm"] else 0., 1 / s.ns if s.ns < 14 else 0.) * lingkar(m[2] - z[2]))      # bacaan pertama dirata-ratakan, supaya jalur direncanakan dari arah yang benar

    def kini(s, t):
        """Posisi clip di kerangka badan pada saat ini: gambar terakhir + perintah yang efeknya belum terlihat, termasuk belok sendirinya."""
        X, Y, A = s._badan(s.z); d, w = s._perintah(t - s.r["latensi_s"], t); w += s.jum[2] / s.jum[1] * d / s.kv; X, Y = X - d * math.cos(w / 2), Y - d * math.sin(w / 2); c, n = math.cos(w), math.sin(w); return c * X + n * Y, -n * X + c * Y, lingkar(A - w)

    # ---------------------------------------------------------------- satu langkah
    def step(s, t, clip, odo=None):
        dt = 0. if s.t is None else jepit(t - s.t, 0., .5); s.t = t; s._gerak(t, dt, odo)
        if s.langkah != "SIAGA" and t - s.mulai > s.q["batas_waktu_s"]: s._siaga("Waktu habis, ambil alih")
        v, w = (0., 0.) if s.langkah == "SIAGA" else getattr(s, "_" + s.langkah.lower())(t, dt, clip); w = jepit(w - s.jum[2] / s.jum[1] * v * s.r["maju_mm_s"] / s.wm, -1., 1.); v = jepit(v, abs(w) - 1., 1. - abs(w)); s.cmd.append((t, v, w)); return v, w      # belok didahulukan: roda tidak pernah diminta lebih dari tenaga penuh, jadi geraknya sama dengan yang diperkirakan

    def _kemudi(s, X, Y, A, dt, dekat=False):
        q, y = s.q, s.bay[s.sisi]; D = X - s.dinding; lam = 0. if dekat else q["lam"] * jepit((D - q["d0"]) / 200, 0., 1.) * D
        e = math.atan2(Y - lam * math.sin(A) - y, max(D - lam * math.cos(A), 90.))
        if abs(e) < .15: s.i = jepit(s.i + e * dt, -.3, .3)
        v = 1. if dekat else s.v0 * jepit(1 - abs(e) / math.radians(q["ang"]), 0., 1.); return v, (q["kw"] * e + q["ki"] * s.i) / s.wm

    # ---------------------------------------------------------------- jalur ke depan clip
    def _pra(s, X, Y, A, L): d = s.dinding + L; y = s.bay[s.sisi]; c, n = math.cos(A), math.sin(A); return X - d * c + y * n, Y - d * n - y * c      # tempat poros roda saat drone lurus L mm di depan clip, di kerangka badan sekarang

    def _langsung(s, X, Y, A, k=1.):
        """Bila langsung maju dari sini: (menempel lurus?, detik sampai menyentuh, pose yang dilewati). k mengecilkan batas lurusnya."""
        x = y = a = T = 0.; P = []; g = s.r["poros_ke_kamera_mm"] + s.k["batas_dekat_mm"]; b = s.bay[s.sisi]; lolos, uj = True, X - s.dinding < 173
        while T < 14:
            dx, dy = X - x, Y - y; c, n = math.cos(a), math.sin(a); X2, Y2, A2 = c * dx + n * dy, -n * dx + c * dy, lingkar(A - a)
            if not uj and X2 - s.dinding < 173: uj, lolos = True, abs(Y2 + 26 * math.sin(A2) - b) < k * s.q["gy"]          # ujung batang penuntun sampai di muka payload: kalau sudah meleset di sini, kubus tersenggol jatuh
            if X2 < s.dinding + 4: return lolos and abs(Y2 - b) < k * s.q["gy"] and abs(A2) < k * math.radians(s.q["ga"]), T, P
            v, w = s._kemudi(X2, Y2, A2, 0., X2 < g); w = jepit(w * (s.q["kb"] if X2 < g else 1.), -1., 1.); v, w = jepit(v, abs(w) - 1., 1. - abs(w)) * s.r["maju_mm_s"], w * s.wm
            x += v * .05 * c; y += v * .05 * n; a += w * .05; T += .05; P.append((x, y, a))
        return False, 99., P

    def _rencana(s, X, Y, A, terpaksa=False):
        """Pilih jalur tercepat yang tidak menyenggol payload mana pun. None = langsung maju. Selain itu [tahap, X akhir mundur lurus, arah jalan, L]:
        mundur lurus -> putar dan jalan ke L mm di depan clip -> luruskan arah -> maju. Target boleh keluar dari pandangan; posisinya diikuti dari gerak lantai."""
        # .6: dari jauh batasnya lebih ketat daripada di gerbang. Yang pas-pasan sering baru ditolak di depan payload, lalu harus mundur dan payload tersenggol
        v, vm, w = s.v0 * s.r["maju_mm_s"], s.vm * s.r["maju_mm_s"], .85 * s.wm; ok, T, P = s._langsung(X, Y, A, .6); H = [(X, Y, A)] + s.lain; best = (T, None) if ok and not terpaksa and _longgar(P[::3], s.lain) > 5 else (1e9, None); cad = (-1e9, None)
        for b in (0., 70., 140., 210.):
            for L in (s.q["lurus_mm"] + e for e in (0., 50., 110., 180., 260.)):
                px, py = s._pra(X + b, Y, A, L)
                for m in (1, -1):
                    r = math.hypot(px, py); h = math.atan2(m * py, m * px) if r > 25 else 0.; k = lingkar(A - h); T = b / vm + r / (v if m > 0 else vm) + (abs(h) + abs(k)) / w + L / v + s.q["jeda"] * ((b > 0) + (abs(h) > .15) + (abs(k) > .1))
                    if T >= best[0]: continue
                    P = [(-b, 0., h * q / 6) for q in range(7)] + [(-b + px * q / 8, py * q / 8, h) for q in range(1, 9)] + [(-b + px, py, h + k * q / 6) for q in range(1, 7)]; e = (L - 170) / 4; P2 = [(-b + px + e * q * math.cos(A), py + e * q * math.sin(A), A) for q in range(1, 5)]
                    g = min(_longgar(P, H), _longgar(P2 + [(-b * q / 3, 0., 0.) for q in range(3)], s.lain))          # mundur lurus keluar dari mulut payload selalu aman terhadap target
                    if g > s.q["ruang_mm"]: best = (T, [0, X + b, m, L])
                    elif g > cad[0]: cad = (g, [0, X + b, m, L])
        return best[1] if best[0] < 1e9 else cad[1]

    def _ikuti(s, t, dt, X, Y, A):
        f, x0, m, L = s.rute; px, py = s._pra(X, Y, A, L); r, h = math.hypot(px, py), math.atan2(m * py, m * px)
        if f == 0:
            if X < x0 - 5: return -s.vm, 0.
            f = s.rute[0] = 1
        if f == 1:
            if r > 25 and (m * px > 8 or r > 90): h = h if r > 90 else math.atan2(m * py, max(m * px, 90.)); return m * (s.v0 if m > 0 else s.vm) * jepit(1 - abs(h) / math.radians(s.q["belok"]), 0., 1.), s.q["kw"] * h / s.wm
            f = s.rute[0] = 2
        if abs(A) > math.radians(4) or abs(s.cmd[-1][2]) > .4: return 0., math.copysign(max(s.q["kp"] * abs(A) / s.wm, 2 * s.diam), A)          # tunggu putarannya reda. diam: belum berputar juga, jadi perintahnya dinaikkan
        s.rute = None; s.lihat.clear(); s.tampak = t + .5; s.tinjau = t + .3; s.i = 0.; s.pesan = f"Mendekati, bay {s.sisi}"; return s._kemudi(X, Y, A, dt)

    def _dekati(s, t, dt, clip):
        m = s._cocok(clip, 70 + .3 * s.z[0])
        if m: s._baur(m); s.lihat.append(True); s.tampak = max(s.tampak, t)
        X, Y, A = s.kini(t)
        if s.diam > 1.: s._siaga("Drone tidak bergerak: cek sakelar trainer, atau ada yang mengganjal"); return 0., 0.
        if s.rute:
            if t - s.t0 > 15 * max(1., 150 / (s.v0 * s.r["maju_mm_s"])): s._siaga("Tidak bisa mengambil posisi, ambil alih"); return 0., 0.
            return s._ikuti(t, dt, X, Y, A)
        if s.z[0] < s.k["batas_dekat_mm"] and abs(s.z[1]) < 200 or s.diam > .3 and X - s.dinding < 230:       # gerbang: clip segera keluar dari gambar (atau batang penuntun sudah tertahan payload), putuskan sekarang
            if not s.lihat: s._siaga("Clip hilang, pilih lagi"); return 0., 0.         # tidak terlihat lagi sesudah mengambil posisi: jangan mendorong ke tempat kosong
            if s._langsung(X, Y, A)[0]: s._ke("DORONG", t, "Mendorong"); s.sentuh += 1; s.batas = t + 2.5 * (X - s.dinding + s.q["lebih_mm"]) / (s.v0 * s.r["maju_mm_s"]); return s._kemudi(X, Y, A, dt, True)
            s.tolak += 1
            if s.tolak > s.q["maks_tolak"]: s._siaga("Tidak bisa lurus, ambil alih"); return 0., 0.
            s._ke("DEKATI", t, "Belum lurus, ambil posisi lagi"); s.rute = s._rencana(X, Y, A, True); return -s.vm, 0.
        if t >= s.tinjau and X - s.dinding > 215:                 # masih cukup jauh untuk mengubah jalur
            s.tinjau = t + .25; s.lain = [s._badan((c[0], c[1], math.atan2(c[1], c[0]))) for c in clip if math.hypot(c[0] - s.z[0], c[1] - s.z[1]) > 90]; rute = s._rencana(X, Y, A); s.ragu = s.ragu + 1 if rute else 0
            if rute and (s.ragu > 1 or t < s.mulai + .3): s.rute = rute; s.ragu = 0; s.t0, s.pesan = t, f"Mengambil posisi, bay {s.sisi}"; return s._ikuti(t, dt, X, Y, A)
        if t - s.tampak > .5:                                     # clip hilang: berhenti, lalu serahkan ke pilot
            if t - s.tampak > 2.5: s._siaga("Clip hilang, pilih lagi")
            return 0., 0.
        v, w = s._kemudi(X, Y, A, dt); return (0. if t < s.mulai + .2 else v), w

    def _dorong(s, t, dt, clip):
        """Dorong dengan tenaga penuh sampai mentok. Tatakan diam di lantai, jadi begitu payload di dinding magnet drone tertahan. lebih_mm: cadangan bila lantai tidak terbaca atau tatakannya ikut terdorong."""
        X, Y, A = s._badan(s.z)
        if s.diam > s.q["diam_s"] or X - s.dinding < -s.q["lebih_mm"] or t > s.batas:
            if X < s.dinding - 15:                                # tatakannya ikut terdorong: bila tertinggal, payload ada tepat di depan dinding
                y = s.bay[s.sisi]; c, n = math.cos(s.arah), math.sin(s.arah); u, v = s.dinding - s.r["poros_ke_kamera_mm"], y - s.k["geser_kiri_mm"]; s.z = [c * u + n * v, -n * u + c * v, -s.arah]
            s._ke("PERIKSA", t, "Mundur untuk memeriksa"); return -s.vm, 0.
        X, Y, A = s.kini(t); v, w = s._kemudi(X, Y, A, dt, True); return v, 0. if s.diam > 0 else s.q["kb"] * w       # sesudah tertahan: dorong lurus, semua tenaga untuk maju

    def _periksa(s, t, dt, clip):
        if s.z[0] > s.k["batas_dekat_mm"] + 45:                   # payload yang tertinggal pasti sudah terlihat di sini
            m = s._cocok(clip, 200); s.lihat.append(m is not None)     # payload lain paling dekat 390 mm
            if m: s._baur(m)
            if len(s.lihat) >= 8:                                      # payload sungguhan terlihat terus selama drone mundur. Yang mirip clip hanya sebentar: lengan silang lakban dari dekat, dinding dalam tatakan kosong dari jauh
                if sum(s.lihat) < 5 or sum([*s.lihat][-4:]) < 2: n = s.sisi; s.isi[n] = True; s._siaga(f"Berhasil, bay {n} terisi"); return 0., 0.
                if s.sentuh >= s.q["maks_sentuh"]: s._siaga(f"Gagal {s.sentuh}x, ambil alih"); return 0., 0.
                s._ke("DEKATI", t, "Tertinggal, ambil posisi lagi"); s.tampak = t; s.i = 0.; s.rute = s._rencana(*s.kini(t), True); return -s.vm, 0.
        return (-s.vm if s.z[0] < s.k["batas_dekat_mm"] + 90 else 0.), 0.


class Roda:
    """Keluaran ke radio. Bila roda hanya bisa nyala/mati, kecepatan pelan dibuat dari denyut nyala-mati."""

    def __init__(s, cfg): s.nm, s.s = cfg["roda"].get("nyala_mati"), [0., 0.]

    def __call__(s, u):
        if not s.nm: return u
        if u == (0., 0.): s.s = [0., 0.]; return u
        o = [0., 0.]                                             # belok dan maju bergantian, belok dulu: bila dinyalakan bersamaan, satu roda mati dan beloknya tinggal separuh
        for i in (1, 0):
            s.s[i] = jepit(s.s[i] + u[i], -1.5, 1.5)
            if abs(s.s[i]) >= .5 and not o[1]: o[i] = math.copysign(1., s.s[i]); s.s[i] -= o[i]
        return tuple(o)


# -------------------------------------------------------------------- kalibrasi posisi bay
class KalibrasiBay:
    """Payload sudah menempel di dinding bay dan magnet dilepas. Drone mundur 25 cm; posisi awal clip dihitung balik dari gerak lantai."""

    def __init__(s, K, sisi): s.K, s.sisi, s.a, s.x, s.y, s.P, s.o, s.t0 = K, sisi, 0., 0., 0., [], (0., 0., 0.), None

    def step(s, t, clip, odo):
        """-> (maju, putar), atau None bila selesai (lalu panggil hasil())."""
        s.t0 = s.t0 or t; s.o = odo or s.o; w, tx, ty = s.o; c, n = math.cos(w), math.sin(w); s.a += w; s.x, s.y = c * s.x - n * s.y + tx, n * s.x + c * s.y + ty; c, n = math.cos(s.a), math.sin(s.a)
        for x, y, p in clip:
            if p is not None and 75 < x < 260 and abs(y) < 150: x, y = x - s.x, y - s.y; s.P.append(s.K._badan((c * x + n * y, -n * x + c * y, p - s.a)))
        return None if math.hypot(s.x, s.y) > 250 or t - s.t0 > 10 else (-1., 0.)

    def hasil(s):
        """-> (jarak poros ke dinding, samping bay, sudut), mm dan derajat."""
        P = [p for p in s.P if (p[1] > 0) == (s.sisi == "kiri")]
        if len(P) < 8: raise ValueError(f"clip hanya terlihat {len(P)}x; pastikan payload tertinggal saat drone mundur")
        m = [sorted(v)[len(P) // 2] for v in zip(*P)]; sebar = max(sorted(abs(p[i] - m[i]) for p in P)[int(.8 * len(P))] for i in (0, 1))
        if sebar > 8: raise ValueError(f"hasil bay {s.sisi} berubah-ubah ({sebar:.0f} mm); ulangi")
        return round(m[0], 1), round(m[1], 1), round(math.degrees(m[2]), 1)


# -------------------------------------------------------------------- kalibrasi roda otomatis (11 detik, tanpa payload)
URUTAN = [(0, 0, 1.), (1, 0, 1.), (0, 0, .8), (-1, 0, 1.), (0, 0, .8), (0, 1, .8), (0, 0, .8), (0, -1, .8), (0, 0, .8), (.5, 0, 1.), (0, 0, .8), (-.5, 0, 1.), (0, 0, .8)]


def urutan_kalibrasi(t):
    """Perintah (maju, putar) pada detik ke-t, atau None bila selesai."""
    for v, w, d in URUTAN:
        if t < d: return float(v), float(w)
        t -= d
    return None


def hitung_kalibrasi(log):
    """log: [(t, maju, putar, dt, odo)] -> angka roda dan arah kamera untuk config.json. odo = (putar, tx, ty) gerak titik lantai di kerangka kamera."""
    T = [r[0] for r in log if r[4] is not None and r[3] > 0]; V = [[-r[4][1] / r[3], -r[4][2] / r[3], -r[4][0] / r[3]] for r in log if r[4] is not None and r[3] > 0]   # kecepatan kamera: maju, kiri, putar
    jarang = ValueError("gambar terlalu jarang atau lantai tidak terbaca; tutup program lain, cek cahaya dan tekstur lantai, lalu ulangi")
    if len(T) < 60: raise jarang
    W = [r[0] for r in log]
    def per(t): i = bisect(W, t); return tuple(log[i - 1][1:3]) if i else (0., 0.)       # perintah yang benar-benar berlaku saat itu: ikut terlambat bila gambar tersendat
    best = None
    for L in [i * .02 for i in range(0, 41)]:                     # latensi: geser perintah sampai paling cocok dengan gerak yang terlihat (roda dianggap ikut dalam 0,12 s)
        a = b = 0.; sv = [0.] * 4
        for i, t in enumerate(T):
            dt = T[i] - T[i - 1] if i else 0.; u = per(t - L); g = 1 - math.exp(-dt / .12); a += g * (u[0] - a); b += g * (u[1] - b); sv[0] += a * a; sv[1] += a * V[i][0]; sv[2] += b * b; sv[3] += b * V[i][2]
        kv, kw = sv[1] / max(sv[0], 1e-6), sv[3] / max(sv[2], 1e-6); a = b = err = 0.
        for i, t in enumerate(T):
            dt = T[i] - T[i - 1] if i else 0.; u = per(t - L); g = 1 - math.exp(-dt / .12); a += g * (u[0] - a); b += g * (u[1] - b); err += ((V[i][0] - kv * a) / max(abs(kv), 20)) ** 2 + ((V[i][2] - kw * b) / max(abs(kw), .2)) ** 2
        if best is None or err < best[0]: best = (err, L)
    L = best[1]
    def rata(u, j):                                              # nilai tengah saat gerak sudah tetap
        x = sorted(V[i][j] for i, t in enumerate(T) if per(t - L - .06) == u and per(t - L - .4) == u and per(t - L + .1) == u)
        if not x: raise jarang
        return x[len(x) // 2]
    maju, mundur, kiri, kanan, se, sm = rata((1., 0.), 0), rata((-1., 0.), 0), rata((0., 1.), 2), rata((0., -1.), 2), rata((.5, 0.), 0), rata((-.5, 0.), 0); belok = (rata((1., 0.), 2) - rata((-1., 0.), 2)) / max(maju - mundur, 1)       # belok sendiri saat diminta lurus
    if maju < 15 or kiri < .1: raise ValueError(f"roda tidak bergerak sesuai perintah (maju {maju:.0f} mm/s, kiri {math.degrees(kiri):.0f} deg/s); cek sakelar trainer dan arah kanal")
    P = V                                                        # kamera ada `lengan` mm di depan poros: ke kiri = -tan(arah) * maju + lengan / cos(arah) * putar. Kuadrat terkecil, gambar yang jauh menyimpang dibuang
    for _ in range(3):
        ff, fw, ww, fl, wl = (sum(p[a] * p[b] for p in P) for a, b in ((0, 0), (0, 2), (2, 2), (0, 1), (2, 1))); d = ff * ww - fw * fw; a, b = (fl * ww - wl * fw) / d, (wl * ff - fl * fw) / d
        sisa = lambda p: abs(p[1] - a * p[0] - b * p[2]); r = sorted(map(sisa, V))[len(V) // 2]; P = [p for p in V if sisa(p) < 4 * r + 1]
    arah = -math.atan(a); lengan = b * math.cos(arah); w = (kiri - kanan) / 2
    return dict(latensi_s=round(L + .06, 3), maju_mm_s=round((maju - mundur) / 2, 1), putar_deg_s=round(math.degrees(w), 1), belok_deg_per_m=round(1000 * math.degrees(belok), 1), setengah=round((se - sm) / max(maju - mundur, 1), 2), arah_deg=round(math.degrees(arah), 2), poros_ke_kamera_mm=round(lengan, 1))
