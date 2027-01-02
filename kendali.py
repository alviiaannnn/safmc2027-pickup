"""Urutan langkah pickup dan pengemudi roda. Dipakai sama persis oleh sim.py (latihan) dan pickup.py (drone asli).

Kerangka kamera : x maju, y kiri, dari titik di lantai tepat di bawah kamera.
Kerangka badan  : x maju, y kiri, dari tengah poros roda. Satuan mm, detik, radian; putar positif = ke kiri.
"""
import json, math, os
from bisect import bisect
from collections import deque
import numpy as np
from kontak import DESAIN

CONFIG = os.environ.get("PICKUP_CONFIG") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")       # PICKUP_CONFIG: berkas lain untuk uji, supaya config.json asli tidak tersentuh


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
def dari(p, q): c, n = math.cos(p[2]), math.sin(p[2]); x, y = q[0] - p[0], q[1] - p[1]; return c * x + n * y, -n * x + c * y, lingkar(q[2] - p[2])      # pose q dilihat dari pose p


# -------------------------------------------------------------------- misi satu ronda
WARNA, BAY = ("merah", "hijau"), ("kanan", "kiri", "tengah")          # bay tengah hanya ada di drone 3 payload
SISI = "kiri", "kanan", "tengah"                                # urutan di config.json dan di simulator
BENTUK = dict(merah="beanbag", hijau="beanbag", bola="bola", kubus="kubus")      # payload dan bentuknya di kamera. merah dan hijau: warna beanbag


def sebut(H, kata="ke"):
    """[(payload, bay), ...] menjadi kalimat."""
    nama = lambda j: f"beanbag {j}" if j in WARNA else j
    if len(H) > 1 and len({j for j, _ in H}) == 1: return f"{len(H)} {nama(H[0][0])}"
    *A, z = [""] * (not H) + [nama(j) + (f" {kata} bay {n}" if n else "") for j, n in H]; return ", ".join(A) + " dan " * bool(A) + z


def mestinya(x, y, a):
    """Apakah clip di (x, y, arah) kerangka kamera pasti terlihat. Kalau di sini tidak ada, clipnya memang tidak ada; di luar ini ia mungkin hanya di luar gambar."""
    b = math.atan2(y, x); return x > 130 and math.hypot(x, y) < 900 and abs(b) < .9 and abs(lingkar(a - b)) < .9


def samping(z, a):
    """Apakah bacaan arah a tidak bisa dipercaya untuk clip z = (x, y, arah). Dari samping yang terbaca adalah sisi clipnya, yang juga hitam: tampak seperti muka yang miring 40 derajat, padahal arahnya meleset 90."""
    b = math.atan2(z[1], z[0]); return abs(lingkar(z[2] - b)) > .8 and abs(lingkar(a - z[2])) > .4 and abs(lingkar(a - b)) > .5


class Misi:
    """Isi satu ronda, disusun dari kombinasi meja saji yang diumumkan di awal. Diatur lewat atur.html.
    meja: warna tiap meja, None = belum diisi. Sebanyak bay-nya, dua atau tiga meja dikerjakan bersamaan, yang sewarna dulu, lalu sisanya yang campur (pasangan). Di drone 3 payload: 3 merah, 3 hijau, lalu campurannya. ke: pasangan yang sedang dikerjakan.
    tahap: tiap bay menjalani 0 ambil beanbag, 1 jatuhkan, 2 ambil lanjutannya, 3 jatuhkan di meja, 4 selesai. Sesudah semua bay selesai, pasangan berikutnya. isi: bay mana yang terisi; Kendali memakai dict yang sama.
    bola: warna beanbag yang lanjutannya bola; lanjutan warna satunya kubus. kanan: warna untuk bay kanan bila pasangannya campur; warna satunya di kiri, sisanya di tengah. siaga: di drone asli, jalan sendiri begitu sakelar trainer di radio dinyalakan.
    latihan: payload tiap bay yang selalu diambil selama latihan di simulator, tidak disimpan. pasti: bay yang sudah dilepas diketahui, dari simulator atau dari radio yang tersambung USB ke laptop."""

    def __init__(s, cfg=None): s.meja, s.bola, s.kanan, s.siaga, s.latihan, s.pasti = [None] * 6, "hijau", "merah", True, None, False; s.isi = {}; s.pakai(len((cfg or {}).get("bay", "12"))); s.atur((cfg or {}).get("misi", {}))
    def _ke(s, ke): s.ke, s.tahap = ke, {n: 0 for n in s.bay}
    def pakai(s, n):
        """Sistem untuk drone dengan n bay. Misinya mulai dari awal, kombinasi mejanya tetap. isi tetap dict yang sama, karena Kendali juga memakainya."""
        s.bay, s.latihan = BAY[:n], None; s.isi.clear(); s.isi.update({b: False for b in SISI[:n]}); s._ke(0)

    @property
    def setelan(s): return dict(meja=s.meja, bola=s.bola, kanan=s.kanan, siaga=s.siaga)
    @property
    def lanjut(s): return {w: "bola" if w == s.bola else "kubus" for w in WARNA}
    @property
    def pasangan(s): b = len(s.bay); n = [s.meja.count(w) for w in WARNA]; sisa = [w for w, k in zip(WARNA, n) for _ in range(k % b)]; return [[w] * b for w, k in zip(WARNA, n) for _ in range(k // b)] + [sisa[i:i + b] for i in range(0, len(sisa), b)]

    def atur(s, d, simpan=False):
        """Ganti sebagian setelan. ke: mulai pasangan itu dari awal. tahap: koreksi, misalnya {"kiri": 2} karena payloadnya meleset. False bila isinya tidak sah; yang lama tetap berlaku."""
        try:
            m, b, k, g, l = (d.get(n, getattr(s, n)) for n in ("meja", "bola", "kanan", "siaga", "latihan")); ke, th = d.get("ke"), d.get("tahap", {})
            if not (type(m) is list and len(m) <= 6 and all(w in (*WARNA, None) for w in m) and b in WARNA and k in WARNA and type(g) is bool and (l is None or type(l) is list and len(l) == len(s.bay) and len({BENTUK[j] for j in l}) == 1)): return False
            if ke is not None and (type(ke) is not int or not 0 <= ke < 6) or type(th) is not dict or not set(th) <= set(s.bay) or not all(type(v) is int and 0 <= v <= 4 for v in th.values()): return False
        except (TypeError, KeyError): return False
        lama, i = s.pasangan, s.ke; s.meja, s.bola, s.kanan, s.siaga, s.latihan = [*m, *[None] * (6 - len(m))], b, k, g, l; P = s.pasangan
        if ke is not None or P[:i + 1] != lama[:i + 1]: s._ke(ke if ke is not None else i if P[:i] == lama[:i] else 0); s.isi.update(dict.fromkeys(s.isi, False))          # kombinasinya dibetulkan sesudah berjalan: pasangan yang sudah selesai tidak diulang, asal pasangannya sama
        for n, v in th.items(): s.tahap[n] = v; s.isi[n] = v in (1, 3)
        s.samakan(); simpan and simpan_config({**baca_config(), "misi": s.setelan}); return True

    def bagi(s, p=None):
        """{bay: warna} untuk pasangan p; kosong: yang sekarang dikerjakan. Yang warnanya sama bebas di bay mana saja."""
        p = [*(next(iter(s.pasangan[s.ke:]), []) if p is None else p)]; B = {n: p.pop(p.index(w)) for n, w in (("kanan", s.kanan), ("kiri", next(w for w in WARNA if w != s.kanan))) if w in p}; return B | dict(zip([n for n in s.bay if n not in B], p))

    def payload(s, n):
        """Yang diambil atau sedang dibawa bay n di tahapnya sekarang. None bila bay itu tidak dipakai atau sudah selesai."""
        w = s.bagi(s.latihan).get(n)
        return w if s.latihan or not w or s.tahap[n] < 2 else s.lanjut[w] if s.tahap[n] < 4 else None

    def _daftar(s, T): return [(j, n) for n in s.bay if s.tahap[n] in T and (j := s.payload(n))]

    def mau(s, z=None):
        """Yang diambil bila trainer ditekan sekarang: [(payload, bay), ...]. Bay None: yang mana saja, karena semua bay yang kosong butuh payload yang sama. z: hanya yang bentuknya begini."""
        H = [(j, n) for j, n in ([(s.payload(n), n) for n in s.bay] if s.latihan else s._daftar((0, 2))) if not s.isi[n] and z in (None, BENTUK[j])]; return [(j, None) for j, _ in H] if len(H) > 1 and len({j for j, _ in H}) == 1 and len(H) == [*s.isi.values()].count(False) else H

    def samakan(s, lantai=False):
        """Majukan tahapnya menurut isi bay. lantai: payloadnya dilepas selagi drone di lantai, jadi harus diambil lagi."""
        if s.latihan: return
        for n in s.bay:
            if s.payload(n) and s.isi[n] == (s.tahap[n] in (0, 2)): s.tahap[n] += -1 if lantai and not s.isi[n] else 1
        if s.ke < len(s.pasangan) and not any(map(s.payload, s.bay)): s._ke(s.ke + 1)

    def tebak(s, z):
        """Drone asli tanpa kabel USB radio: program tidak tahu payload mana yang sudah dilepas, jadi ditebak dari tempat mendaratnya. Di tempat bola, beanbag yang lanjutannya bola pasti sudah dijatuhkan; kembali ke beanbag, bola dan kubusnya sudah."""
        if s.pasti: return
        J = [n for n in s.bay if s.tahap[n] == 1 and z in ("bola", "kubus")]; J = [n for n in J if s.lanjut[s.payload(n)] == z] or ([] if s.mau(z) else J)          # tidak ada yang cocok: semua beanbag dianggap sudah dijatuhkan, dan pilotnya salah tempat
        s.isi.update({n: False for n in s.bay if s.latihan or n in J or s.tahap[n] == 3 and z == "beanbag"}); s.samakan()

    def awas(s, z):
        """Peringatan bila yang terlihat di depan drone (z) bukan yang diminta misi. Kosong bila cocok, belum jelas, atau sedang latihan."""
        return "" if s.latihan or not z or not (m := s.mau()) or s.mau(z) else f"Salah tempat: ini {z}. Misi sekarang mengambil {sebut(m)}"

    @property
    def arahan(s):
        """Yang harus dikerjakan sekarang, satu kalimat."""
        if not s.latihan and not any(s.meja): return "Isi dulu kombinasi meja saji"
        if not s.latihan and s.ke >= len(s.pasangan): return "Semua misi selesai"
        J, A = [(s.payload(n), n) for n in s.bay if s.isi[n]] if s.latihan else s._daftar((1, 3)), s.mau(); return ", atau ".join(["jatuhkan " + sebut(J, "dari")] * bool(J) + ["ambil " + sebut(A)] * bool(A)).capitalize()


def rusuk(D): d, l = D.get("batang_dalam", 0.), D["batang"][0]; return (-l, -d, d, l) if d else (-l, 0., l)          # letak samping semua batang penuntun, mm dari garis tengah


def garis_badan(D):
    """Garis luar mekanisme dilihat dari atas, mm dari tengah poros roda: batang penuntun, dinding bay, dan bagian belakang."""
    d, u, l = D["dinding"], D["dinding"] + D["batang"][2], D["batang"][0] + 1.5; return np.vstack([np.c_[np.linspace(d, u, 12), np.full(12, y)] for y in rusuk(D)] + [np.c_[np.linspace(-16, d, 3), np.full(3, y)] for y in (-l, l)] + [np.c_[np.full(9, x), np.linspace(-l, l, 9)] for x in (-16, d)])


def _longgar(badan, pose, halangan):
    """Jarak terkecil (mm) antara mekanisme dan payload sepanjang pose [(x, y, arah)]. halangan: [(x, y, arah)] clip; payload dianggap kotak 121 x 94 mm di belakangnya. Negatif = menyenggol."""
    if not halangan or not pose: return 1e9                      # tanpa pose: payloadnya sudah di dalam bay, tidak ada jalan yang perlu ditempuh
    P, H = np.asarray(pose, float), np.asarray(halangan, float); i, j = np.nonzero(np.hypot(P[:, None, 0] - H[:, 0], P[:, None, 1] - H[:, 1]) < np.hypot(*badan.T).max() + 170)          # hanya pasangan pose dan payload yang mungkin berjarak di bawah 40 mm
    if not len(i): return 1e9
    P, H = P[i, :, None], H[j, :, None]; c, n = np.cos(P[:, 2]), np.sin(P[:, 2]); x, y = P[:, 0] + c * badan[:, 0] - n * badan[:, 1], P[:, 1] + n * badan[:, 0] + c * badan[:, 1]
    dx, dy, m, k = x - H[:, 0], y - H[:, 1], np.cos(H[:, 2]), np.sin(H[:, 2]); u, v = m * dx + k * dy, np.abs(-k * dx + m * dy); return float(np.maximum(np.maximum(-u, u - 121), v - 47).min())


SEMPIT, CARI = 60., 15.                                          # detik, untuk membandingkan pilihan: jalur yang mungkin menyenggol, dan payload yang belum terlihat
DIAM, HABIS = "Drone tidak bergerak: cek sakelar trainer, atau ada yang mengganjal", "Payload tidak ditemukan"
RAPAT = 200.                                                     # mm. Payload di arena paling dekat 390 mm satu sama lain, jadi yang lebih rapat dari ini pasti payload yang sama


class Kendali:
    """step() dipanggil sekali per gambar dan mengembalikan (maju, putar) dalam -1..1. Putar positif = kiri."""

    def __init__(s, cfg):
        s.k, s.r, s.q = cfg["kamera"], cfg["roda"], cfg["kendali"]
        s.arah, s.dinding = math.radians(s.k["arah_deg"]), s.r["poros_ke_dinding_mm"]
        D = DESAIN[cfg["desain"]]; s.bay = {n: cfg["bay"][n + "_mm"] for n in SISI if n + "_mm" in cfg["bay"]}; s.isi = {n: False for n in s.bay}; s.badan, s.ujung = garis_badan(D), D["batang"][2] - 25          # ujung: jarak clip ke dinding magnet saat ujung batang penuntun sampai di muka payload
        s.v0, s.vm, s.wm = min(s.q["v0"], s.q["maju_mm_s"] / s.r["maju_mm_s"]), min(1., s.q["mundur_mm_s"] / s.r["maju_mm_s"]), math.radians(s.r["putar_deg_s"])      # perintah untuk kecepatan yang sama di roda cepat maupun lambat
        s.reda = s.r.get("reda_s", .12); s.L = s.r["latensi_s"] - (s.reda if "reda_s" in s.r else .06); s.laju = 0., 0.          # perintah baru terasa sesudah L detik, lalu roda mendekati kecepatan itu dalam reda detik. Kalibrasi lama belum mengukur reda
        s.kv = 1.; s.turut = s.liar = 0.; s.tunda = False; s.ingat = []; s.jum = [150., 150., .15 * math.radians(s.r.get("belok_deg_per_m", 0.))]; s.cmd = deque(maxlen=400); s.t = None; s._siaga("Pilih clip" if "belok_deg_per_m" in s.r else "Roda belum dikalibrasi: buka Kalibrasi dan suara")

    # ---------------------------------------------------------------- perintah pilot
    def _siaga(s, pesan): s.langkah, s.pesan, s.z, s.sisi, s.lihat = "SIAGA", pesan, None, None, deque(maxlen=12); s.sentuh = s.tolak = 0; s.i = s.diam = 0.; s.rute, s.tinjau, s.ns, s.lain, s.ragu = None, 0., 0, [], 0
    def batal(s, pesan="Dibatalkan pilot"): s._siaga(pesan)

    def pilih(s, t, clip, sisi=None):
        """clip = (x, y, yaw atau None[, banyaknya bacaan yaw]) di kerangka kamera. Bay dipilih otomatis: yang kosong dan paling sedikit perlu berputar."""
        kosong = [n for n in s.bay if not s.isi[n]] if sisi is None else [sisi]
        if not kosong: s._siaga("Semua bay sudah terisi"); return False
        s._siaga(""); s.z = [clip[0], clip[1], math.atan2(clip[1], clip[0]) if clip[2] is None else clip[2]]; X, Y, _ = s._badan(s.z)
        s.sisi = min(kosong, key=lambda n: abs(math.atan2(Y - s.bay[n], max(X - s.dinding, 80.)))); s._ke("DEKATI", t, f"Mendekati, bay {s.sisi}"); s.mulai = s.tampak = t; s.tinjau, s.ns = t + .2, min([*clip[3:], clip[2] is not None][0], 5); return True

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

    def _ikut(s, t):
        """Gerak roda sejak gambar sebelumnya menurut perintah, dan lajunya sekarang: (mm, rad), (mm/s, rad/s)."""
        a = t if s.t is None else max(s.t, t - .5); h = t - a; q = math.exp(-h / s.reda); u = [p / h if h else v for p, v in zip(s._perintah(a - s.L, t - s.L), s.laju)]
        return [p * h + (v - p) * s.reda * (1 - q) for p, v in zip(u, s.laju)], [p + (v - p) * q for p, v in zip(u, s.laju)]

    def duga(s, t):
        """Gerak titik lantai sejak gambar sebelumnya menurut perintah roda saja: (putar, tx, ty) di kerangka kamera, sama bentuknya dengan hasil Odometri."""
        (d, w), _ = s._ikut(t); a = -w - s.jum[2] / s.jum[1] * d / s.kv; k, g = s.r["poros_ke_kamera_mm"], s.k["geser_kiri_mm"]
        c, n = math.cos(a), math.sin(a); x, y = c * (k - d) - n * g - k, n * (k - d) + c * g - g; c, n = math.cos(s.arah), math.sin(s.arah); return a, c * x + n * y, -n * x + c * y

    def _gerak(s, t, dt, odo):
        """turut: 1 = saat diperintah, drone memang bergerak seperti itu, jadi sakelar trainer menyala. liar: 1 = bergerak tanpa diperintah, jadi sedang dikemudikan atau diterbangkan pilot."""
        L = s.r["latensi_s"]; duga = s.duga(t); (d, w), s.laju = s._ikut(t); laju = lambda a, x, y: (math.hypot(x, y) + 100 * abs(a)) / max(dt, .01)
        if odo is not None:                                      # odometri dari lantai: juga mengoreksi skala kecepatan roda
            p = laju(*duga); cocok = laju(*(u - v for u, v in zip(odo, duga))) < 25 + .5 * p; s.liar += dt * ((not cocok and laju(*odo) > 25 + .5 * p) - s.liar)
            if p > 25: s.turut += jepit(dt / .4, 0., 1.) * ((cocok and laju(*odo) > .5 * p) - s.turut)          # drone yang diam juga cocok dengan perintah yang kecil
            c, n = math.cos(s.arah), math.sin(s.arah); maju = -(c * odo[1] - n * odo[2]); mm = abs(d) / s.kv; g = 1 if d > 0 else -1; macet = mm > .3 and abs(maju) < .2 * mm
            if mm > .3 and abs(w) < .5 * dt and not macet and s.langkah != "DORONG" and (s.langkah != "PERIKSA" or t > s.t0 + L + .3): s.jum = [s.jum[0] + g * maju, s.jum[1] + mm, s.jum[2] - g * (odo[0] + w)]; s.kv = jepit(s.jum[0] / s.jum[1], .4, 1.8)      # jum[2]: belok sendiri karena roda kiri dan kanan tidak sama
            if s.jum[1] > 600: s.jum = [v * .5 for v in s.jum]
            s.diam = s.diam + min(dt, .15) if macet or mm < .3 and abs(w) > .1 * s.wm * dt and abs(odo[0]) < .2 * abs(w) else 0.      # yang kedua: berputar di tempat, tapi perintahnya kalah oleh gesekan roda depan. Paling banyak .15 per gambar: satu dua gambar yang terlambat belum berarti macet
        if s.z is not None: a, tx, ty = odo or duga; c, n = math.cos(a), math.sin(a); x, y, p = s.z; s.z = [c * x - n * y + tx, n * x + c * y + ty, lingkar(p + a)]

    def _cocok(s, clip, r):                                      # clip terdekat dari posisi yang diperkirakan
        b = min(clip, key=lambda m: math.hypot(m[0] - s.z[0], m[1] - s.z[1]), default=None)
        return b if b is not None and math.hypot(b[0] - s.z[0], b[1] - s.z[1]) < r else None

    def _baur(s, m):
        if len(s.bay) > 2 and m[0] < 145 and abs(m[1]) > 60: return          # bay samping drone 3 payload: sedekat ini sudut clip terbaca salah 23-50 derajat (diukur di simulator pilot). Sisa jalannya ditempuh menurut gerak lantai
        z, d = s.z, math.hypot(m[0], m[1]); g = jepit(.55 - d / 2500, .2, .5); b = .3 if s.ns > 4 else 9.; z[0] += g * (m[0] - z[0]); z[1] += g * (m[1] - z[1])
        if m[2] is not None and not (s.ns > 4 and samping(z, m[2])): s.ns += 1; z[2] = lingkar(z[2] + max(.3 / (1 + (d / 250) ** 2) if d < s.q["baca_sudut_mm"] else 0., 1 / s.ns if s.ns < 14 else 0.) * jepit(lingkar(m[2] - z[2]), -b, b))      # bacaan pertama dirata-ratakan, supaya jalur direncanakan dari arah yang benar. b: satu bacaan yang jauh meleset tidak boleh memutar perkiraannya

    def kini(s, t):
        """Posisi clip di kerangka badan sesudah semua perintah sampai saat ini selesai dijalankan roda: gambar terakhir + perintah yang efeknya belum terlihat, termasuk belok sendirinya."""
        X, Y, A = s._badan(s.z); d, w = (p + v * s.reda for p, v in zip(s._perintah(t - s.L, t), s.laju)); w += s.jum[2] / s.jum[1] * d / s.kv; X, Y = X - d * math.cos(w / 2), Y - d * math.sin(w / 2); c, n = math.cos(w), math.sin(w); return c * X + n * Y, -n * X + c * Y, lingkar(A - w)

    # ---------------------------------------------------------------- satu langkah
    def step(s, t, clip, odo=None):
        dt = 0. if s.t is None else jepit(t - s.t, 0., .5); s._gerak(t, dt, odo); s.t = t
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
        """Bila langsung maju dari sini: (menempel lurus?, detik sampai menyentuh, pose yang dilewati, termasuk mundurnya sesudah menempel). k mengecilkan batas lurusnya."""
        x = y = a = T = 0.; P = []; miring = []; g = s.r["poros_ke_kamera_mm"] + s.k["batas_dekat_mm"]; b = s.bay[s.sisi]; uj = X - s.dinding < s.ujung; lolos = not uj or abs(Y - b) < 45 and abs(A) < .8
        while T < 14:
            dx, dy = X - x, Y - y; c, n = math.cos(a), math.sin(a); X2, Y2, A2 = c * dx + n * dy, -n * dx + c * dy, lingkar(A - a)
            if X2 - s.dinding > s.ujung + 7: uj = False                     # payload tadinya di samping, sekarang di depan ujung batang penuntun
            if not uj and X2 - s.dinding < s.ujung: uj, lolos = True, abs(Y2 + 26 * math.sin(A2) - b) < k * s.q["gy"]          # ujung batang penuntun sampai di muka payload: kalau sudah meleset di sini, kubus tersenggol jatuh
            if abs(Y2 - b) > 45 or abs(A2) > .8: miring.append((x, y, a))               # belum menghadap mulut bay: batang penuntun tidak boleh menyapu payload yang dituju
            if X2 < s.dinding + 4: return lolos and abs(Y2 - b) < k * s.q["gy"] and abs(A2) < k * math.radians(s.q["ga"]) and (not miring or _longgar(s.badan, miring[::3], [(X, Y, A)]) > 5), T, P + [(x - 20 * q * c, y - 20 * q * n, a) for q in range(13)]          # 240 mm: sejauh _periksa mundur
            v, w = s._kemudi(X2, Y2, A2, 0., X2 < g); w = jepit(w * (s.q["kb"] if X2 < g else 1.), -1., 1.); v, w = jepit(v, abs(w) - 1., 1. - abs(w)) * s.r["maju_mm_s"], w * s.wm
            x += v * .05 * c; y += v * .05 * n; a += w * .05; T += .05; P.append((x, y, a))
        return False, 99., P

    def _rencana(s, X, Y, A, terpaksa=False):
        """Pilih jalur tercepat yang tidak menyenggol payload mana pun: (perkiraan detik, jalur). Jalur None = langsung maju. Selain itu [tahap, X akhir mundur lurus, arah jalan, L]:
        mundur lurus -> putar dan jalan ke L mm di depan clip -> luruskan arah -> maju. Target boleh keluar dari pandangan; posisinya diikuti dari gerak lantai."""
        # .6: dari jauh batasnya lebih ketat daripada di gerbang. Yang pas-pasan sering baru ditolak di depan payload, lalu harus mundur dan payload tersenggol
        v, vm, w = s.v0 * s.r["maju_mm_s"], s.vm * s.r["maju_mm_s"], .85 * s.wm; ok, T, P = s._langsung(X, Y, A, .6); H = [(X, Y, A)] + s.lain; best = (T, None) if ok and not terpaksa and _longgar(s.badan, P, s.lain) > 5 else (1e9, None); cad = (-1e9, None)
        for b in (0., 70., 140., 210.):
            for L in (s.q["lurus_mm"] + e for e in (0., 50., 110., 180., 260.)):
                px, py = s._pra(X + b, Y, A, L)
                for m in (1, -1):
                    r = math.hypot(px, py); h = math.atan2(m * py, m * px) if r > 25 else 0.; k = lingkar(A - h); T = b / vm + r / (v if m > 0 else vm) + (abs(h) + abs(k)) / w + L / v + s.q["jeda"] * ((b > 0) + (abs(h) > .15) + (abs(k) > .1))
                    if T >= best[0]: continue
                    P = [(-b, 0., h * q / 14) for q in range(15)] + [(-b + px * q / 8, py * q / 8, h) for q in range(1, 9)] + [(-b + px, py, h + k * q / 14) for q in range(1, 15)]          # putarannya tiap 13 derajat atau kurang: ujung batang berpindah 23 cm tiap radian
                    e = (L - 170) / 4; P2 = [(-b + px + e * q * math.cos(A), py + e * q * math.sin(A), A) for q in range(1, 5)]
                    g = min(_longgar(s.badan, P, H), _longgar(s.badan, P2 + [(-b * q / 3, 0., 0.) for q in range(3)], s.lain))          # mundur lurus keluar dari mulut payload selalu aman terhadap target
                    if g > s.q["ruang_mm"]: best = (T, [0, X + b, m, L])
                    elif g > cad[0]: cad = (g, [0, X + b, m, L])
        return best if best[0] < 1e9 else (SEMPIT, cad[1])

    def pasangan(s, C, mau, kosong, H=(), asal=(0., 0., 0.), cari=CARI):
        """Payload mana ke bay mana untuk semua yang diminta, menurut urutannya, supaya jumlah waktunya paling singkat: (detik, [(kunci, bay), ...]). Hasilnya berhenti di yang belum ketemu.
        C: {kunci: (warna, (x, y, arah))} di kerangka badan. mau: [(jenis, bay atau None), ...]. H: tatakan yang sudah kosong. Payload kedua dinilai dari tempat drone berada sesudah mengambil yang pertama."""
        best = (cari * len(mau), []); P = []
        if not mau: return best
        banyak, terus = (99, 3) if len(s.bay) < 3 else (5, 2); (j, b), *lagi = mau; dulu = s.sisi, s.lain; c, m = math.cos(asal[2]), math.sin(asal[2])
        for k, (_, z) in sorted(((k, c) for k, c in C.items() if j not in WARNA or c[0] == j), key=lambda p: math.dist(p[1][1][:2], asal[:2]))[:banyak]:
            X = dari(asal, z); s.lain = [dari(asal, q) for i, (_, q) in C.items() if i != k] + [dari(asal, q) for q in H]
            for s.sisi in [b] if b else [n for n in kosong if n not in [q for _, q in lagi]]: x, y = s._pra(*X, s.r["poros_ke_kamera_mm"] + s.k["batas_dekat_mm"] + 90 - s.dinding); P.append((s._rencana(*X)[0], k, s.sisi, (asal[0] + c * x - m * y, asal[1] + m * x + c * y, z[2])))
        s.sisi, s.lain = dulu
        for T, k, n, nanti in sorted(P, key=lambda p: p[0])[:terus]:     # ponytail: hanya 3 yang tercepat yang diteruskan ke payload kedua. Di drone 3 payload 2 yang tercepat dari 5 yang terdekat, supaya waktunya sama walau pilihannya jauh lebih banyak
            if T < best[0]:
                T2, R = s.pasangan({i: q for i, q in C.items() if i != k}, lagi, [q for q in kosong if q != n], [*H, C[k][1]], nanti, cari)
                if T + T2 < best[0]: best = (T + T2, [(k, n), *R])
        return best

    def cari(s, t):
        """Berputar di tempat sampai pemanggil melihat payload yang dicari lalu memanggil pilih(). Berhenti sendiri sesudah satu putaran, atau bila tidak ada ruang."""
        s._siaga(""); s.putar = 1; s.balik = False; s.mulai = t; s._ke("CARI", t, "Mencari payload")

    def _cari(s, t, dt, clip):
        buntu = False
        if _longgar(s.badan, [(0., 0., s.putar * q) for q in (.12, .24, .36)], s._sekitar(clip)) < 4: buntu, s.balik, s.putar = s.balik, True, -s.putar      # ada payload di sisi itu: putar balik, sekali saja
        pesan = DIAM if s.diam > 1. else "Tidak ada ruang untuk berputar" if buntu else HABIS if t - s.t0 > .5 + 2 * math.pi / (.6 * s.wm) else ""
        if pesan: s._siaga(pesan)
        return 0., 0. if pesan else .6 * s.putar

    def _sekitar(s, clip):                                       # payload dan tatakan lain di kerangka badan: yang terlihat, dan yang diingat (ingat) walau sedang di luar gambar
        P = [(c[0], c[1], math.atan2(c[1], c[0]) if c[2] is None else c[2]) for c in [*clip, *s.ingat]]; return [s._badan(c) for c in P if s.z is None or math.hypot(c[0] - s.z[0], c[1] - s.z[1]) > RAPAT]

    def _ikuti(s, t, dt, X, Y, A):
        f, x0, m, L = s.rute; px, py = s._pra(X, Y, A, L); r, h = math.hypot(px, py), math.atan2(m * py, m * px)
        if f == 0:
            if X < x0 - 5: return -s.vm, 0.
            f = s.rute[0] = 1
        if f == 1:
            if r > 25 and (m * px > 8 or r > 90): h = h if r > 90 else math.atan2(m * py, max(m * px, 90.)); return m * (s.v0 if m > 0 else s.vm) * jepit(1 - abs(h) / math.radians(s.q["belok"]), 0., 1.), s.q["kw"] * h / s.wm
            f = s.rute[0] = 2
        if abs(A) > math.radians(4) or abs(s.cmd[-1][2]) > .4: return 0., math.copysign(max(s.q["kp"] * abs(A) / s.wm, 2 * s.diam), A)          # tunggu putarannya reda. diam: belum berputar juga, jadi perintahnya dinaikkan
        s.rute = None; s.lihat.clear(); s.tampak = t + .5; s.tinjau = t + .3; s.ragu = int(dt > .06); s.i = 0.; s.pesan = f"Mendekati, bay {s.sisi}"; return s._kemudi(X, Y, A, dt)

    def _dekati(s, t, dt, clip):
        m = s._cocok(clip, RAPAT + .1 * abs(s.z[0]) if not s.lihat else 70 + .3 * s.z[0] if sum(s.lihat) < 5 else 25 + .12 * s.z[0] + 40 * max(t - s.tampak, 0.))      # pertama kali terlihat lagi: perkiraannya sudah bergeser selama tidak terlihat. Sesudah diikuti dengan mantap, kotak yang meloncat jauh pasti benda lain, misalnya silang lakban
        if m: s._baur(m); s.lihat.append(True); s.tampak = max(s.tampak, t)
        X, Y, A = s.kini(t)
        if s.diam > 1.: s._siaga(DIAM); return 0., 0.
        if s.rute:
            if t - s.t0 > 15 * max(1., 150 / (s.v0 * s.r["maju_mm_s"])): s._siaga("Tidak bisa mengambil posisi, ambil alih"); return 0., 0.
            return s._ikuti(t, dt, X, Y, A)
        if t > s.mulai + .4 and abs(s.z[1]) < 200 and (s.z[0] < s.k["batas_dekat_mm"] and (s.lihat or abs(s.z[1]) < 1.5 * s.z[0]) or s.diam > .3 and X - s.dinding < 230):       # gerbang: clip segera keluar dari gambar (atau batang penuntun sudah tertahan payload), putuskan sekarang
            if not s.lihat: s._siaga("Clip hilang, pilih lagi"); return 0., 0.         # tidak terlihat lagi sesudah mengambil posisi: jangan mendorong ke tempat kosong
            if s.tunda: return s._kemudi(X, Y, A, dt, True)                            # trainer belum menyala: jangan dikira sudah mentok
            if s._langsung(X, Y, A)[0]: s._ke("DORONG", t, "Mendorong"); s.sentuh += 1; s.batas = t + 2.5 * (X - s.dinding + s.q["lebih_mm"]) / (s.v0 * s.r["maju_mm_s"]); return s._kemudi(X, Y, A, dt, True)
            s.tolak += 1
            if s.tolak > s.q["maks_tolak"]: s._siaga("Tidak bisa lurus, ambil alih"); return 0., 0.
            s._ke("DEKATI", t, "Belum lurus, ambil posisi lagi"); s.rute = s._rencana(X, Y, A, True)[1]; return -s.vm, 0.
        if t >= s.tinjau and (X - s.dinding > 215 or s.ragu or t < s.mulai + .4):       # masih cukup jauh untuk mengubah jalur, atau baru mulai
            s.tinjau = t + .25; s.lain = s._sekitar(clip); rute = s._rencana(X, Y, A)[1]; s.ragu = s.ragu + 1 if rute else 0
            if rute and (s.ragu > 1 or t < s.mulai + .4): s.rute = rute; s.ragu = 0; s.t0, s.pesan = t, f"Mengambil posisi, bay {s.sisi}"; return s._ikuti(t, dt, X, Y, A)
        if not mestinya(*s.z): s.tampak = max(s.tampak, t)        # masih di samping atau di belakang: berputar dulu
        if t - s.tampak > (1.2 if s.z[0] < 200 else .5):          # clip hilang: berhenti, lalu serahkan ke pilot. Tepat di depan payload clip hitam bisa menyatu dengan silang lakban di belakangnya; sisa jaraknya ditempuh menurut gerak lantai
            if t - s.tampak > 2.5: s._siaga("Clip hilang, pilih lagi")
            return 0., 0.
        if t < s.mulai + .2: return 0., 0.                         # jalurnya belum direncanakan: berputar sekarang bisa mengenai payload di samping
        v, w = s._kemudi(X, Y, A, dt); return (0. if s.ragu else v * jepit(.06 / max(dt, .01), .6, 1.)), w          # ragu: tidak maju dulu sampai jalurnya ditinjau sekali lagi. Di bawah 17 gambar per detik drone juga menunggu itu sesudah mengambil posisi, lalu maju lebih pelan, supaya koreksinya sempat

    def _dorong(s, t, dt, clip):
        """Dorong dengan tenaga penuh sampai mentok. Tatakan diam di lantai, jadi begitu payload di dinding magnet drone tertahan. lebih_mm: cadangan bila lantai tidak terbaca atau tatakannya ikut terdorong."""
        X, Y, A = s._badan(s.z)
        if s.diam > s.q["diam_s"] or X - s.dinding < -s.q["lebih_mm"] or t > s.batas:
            if X < s.dinding - 15:                                # tatakannya ikut terdorong: bila tertinggal, payload ada tepat di depan dinding
                y = s.bay[s.sisi]; c, n = math.cos(s.arah), math.sin(s.arah); u, v = s.dinding - s.r["poros_ke_kamera_mm"], y - s.k["geser_kiri_mm"]; s.z = [c * u + n * v, -n * u + c * v, -s.arah]
            s._ke("PERIKSA", t, "Mundur untuk memeriksa"); return -s.vm, 0.
        X, Y, A = s.kini(t); v, w = s._kemudi(X, Y, A, dt, True); return v, 0. if s.diam > 0 else s.q["kb"] * w       # sesudah tertahan: dorong lurus, semua tenaga untuk maju

    def _periksa(s, t, dt, clip):
        if s.diam > 1.5: s._siaga(DIAM); return 0., 0.
        if s.z[0] > s.k["batas_dekat_mm"] + 45:                   # payload yang tertinggal pasti sudah terlihat di sini
            m = s._cocok(clip, 200); s.lihat.append(m is not None)     # payload lain paling dekat 390 mm
            if m: s._baur(m)
            if len(s.lihat) >= 8:                                      # payload sungguhan terlihat terus selama drone mundur. Yang mirip clip hanya sebentar: lengan silang lakban dari dekat, dinding dalam tatakan kosong dari jauh
                if sum(s.lihat) < 5 or sum([*s.lihat][-4:]) < 2: n = s.sisi; s.isi[n] = True; s._siaga(f"Berhasil, bay {n} terisi"); return 0., 0.
                if s.sentuh >= s.q["maks_sentuh"]: s._siaga(f"Gagal {s.sentuh}x, ambil alih"); return 0., 0.
                s._ke("DEKATI", t, "Tertinggal, ambil posisi lagi"); s.tampak = t; s.i = 0.; s.rute = s._rencana(*s.kini(t), True)[1]; return -s.vm, 0.
        if s.z[0] >= s.k["batas_dekat_mm"] + 90: return 0., 0.
        A = s.kini(t)[2]; return -s.vm, jepit(s.q["kp"] * A / s.wm, -.4, .4) if len(s.bay) > 2 and abs(A) > .05 else 0.          # hanya drone 3 payload: dorongan di bay samping memutarnya sampai 19 derajat. Di drone 2 payload pelurusan ini malah mengganggu (42 dari 45 ronda, tanpa ini 45). Diluruskan lagi selagi mundur, supaya ekornya tidak mengenai payload tetangga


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
        P = [p for p in s.P if min(s.K.bay, key=lambda n: abs(s.K.bay[n] - p[1])) == s.sisi]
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
    W = [r[0] for r in log]; J = [(0., 0.)]
    for a, b in zip(log, log[1:]): J.append((J[-1][0] + a[1] * (b[0] - a[0]), J[-1][1] + a[2] * (b[0] - a[0])))
    def jumlah(t): i = max(bisect(W, t) - 1, 0); h = max(t - W[i], 0.); return J[i][0] + log[i][1] * h, J[i][1] + log[i][2] * h       # perintah yang terkumpul sampai saat t
    def per(t): i = bisect(W, t); return tuple(log[i - 1][1:3]) if i else (0., 0.)       # perintah yang benar-benar berlaku saat itu: ikut terlambat bila gambar tersendat
    def ikut(L, reda):                                           # gerak roda (bagian dari kecepatan penuh) bila perintah terlambat L detik lalu diikuti dalam reda detik, rata-rata selama satu gambar
        s, Q, P = (0., 0.), jumlah(-1.), []
        for i, t in enumerate(T): h = t - T[i - 1] if i else 1.; Q0, Q = Q, jumlah(t - L); q = math.exp(-h / reda); u = [(b - a) / h for a, b in zip(Q0, Q)]; P.append([a + (b - a) * reda * (1 - q) / h for a, b in zip(u, s)]); s = [a + (b - a) * q for a, b in zip(u, s)]
        return P
    def beda(L, reda):                                           # seberapa jauh gerak itu dari yang terlihat
        P, e = ikut(L, reda), 0.
        for q, j, kecil in ((0, 0, 20.), (1, 2, .2)): k = sum(p[q] * v[j] for p, v in zip(P, V)) / max(sum(p[q] ** 2 for p in P), 1e-6); e += sum((v[j] - k * p[q]) ** 2 for p, v in zip(P, V)) / max(abs(k), kecil) ** 2
        return e
    L = min((i * .02 for i in range(41)), key=lambda L: beda(L, .12)); L, reda = min(((max(L + .12 - r + i * .02, 0.), r) for i in range(-3, 4) for r in (.04, .07, .1, .13, .17, .22, .3, .4)), key=lambda p: beda(*p))
    P = ikut(L, reda)
    def rata(u, j):                                              # nilai tengah saat gerak sudah hampir tetap, dibagi seberapa jauh roda sudah mencapai kecepatan yang diminta
        q = u[0] == 0; x = sorted(V[i][j] * u[q] / P[i][q] for i, t in enumerate(T) if per(t - L - .06) == u and per(t - L - .4) == u and per(t - L + .1) == u)
        if not x: raise jarang
        return x[len(x) // 2]
    maju, mundur, kiri, kanan, se, sm = rata((1., 0.), 0), rata((-1., 0.), 0), rata((0., 1.), 2), rata((0., -1.), 2), rata((.5, 0.), 0), rata((-.5, 0.), 0); belok = (rata((1., 0.), 2) - rata((-1., 0.), 2)) / max(maju - mundur, 1)       # belok sendiri saat diminta lurus
    if maju < 15 or kiri < .1: raise ValueError(f"roda tidak bergerak sesuai perintah (maju {maju:.0f} mm/s, kiri {math.degrees(kiri):.0f} deg/s); cek sakelar trainer dan arah kanal")
    P = V                                                        # kamera ada `lengan` mm di depan poros: ke kiri = -tan(arah) * maju + lengan / cos(arah) * putar. Kuadrat terkecil, gambar yang jauh menyimpang dibuang
    for _ in range(3):
        ff, fw, ww, fl, wl = (sum(p[a] * p[b] for p in P) for a, b in ((0, 0), (0, 2), (2, 2), (0, 1), (2, 1))); d = ff * ww - fw * fw; a, b = (fl * ww - wl * fw) / d, (wl * ff - fl * fw) / d
        sisa = lambda p: abs(p[1] - a * p[0] - b * p[2]); r = sorted(map(sisa, V))[len(V) // 2]; P = [p for p in V if sisa(p) < 4 * r + 1]
    arah = -math.atan(a); lengan = b * math.cos(arah); w = (kiri - kanan) / 2
    return dict(latensi_s=round(L + reda, 3), reda_s=reda, maju_mm_s=round((maju - mundur) / 2, 1), putar_deg_s=round(math.degrees(w), 1), belok_deg_per_m=round(1000 * math.degrees(belok), 1), setengah=round((se - sm) / max(maju - mundur, 1), 2), arah_deg=round(math.degrees(arah), 2), poros_ke_kamera_mm=round(lengan, 1))
