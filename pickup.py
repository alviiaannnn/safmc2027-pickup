"""Program misi: video FPV -> kotak pada tiap clip -> pilot memilih kotak -> roda dikemudikan sampai payload menempel.

  py -3.11 pickup.py --sim                    coba seluruh alur tanpa alat (drone, kamera, payload tiruan)
  py -3.11 pickup.py --video rekaman.mp4      kotak pada rekaman, roda tidak dikirim
  py -3.11 pickup.py --simulator              payload di simulator pilot diambil program ini; buka http://127.0.0.1:8080/simulator
  python3 pickup.py --kamera 0 --serial /dev/ttyACM0      misi, dijalankan di Jetson lewat `ssh -L 8080:127.0.0.1:8080 ...` (sama dengan jalankan.bat nomor 3)

Lalu buka http://127.0.0.1:8080 di browser laptop. Dengan #suara di belakang alamat, mikrofon langsung nyala.
Sistemnya untuk drone 2 payload atau 3 payload, dipilih di panel Misi. Di simulator, program mengikuti drone yang dipilih di halaman Drone.
Trainer (tombol T, atau sakelar trainer di radio): payload yang diminta misi, satu untuk tiap bay, diambil sendiri. Misinya disusun dari kombinasi meja saji, yang diisi di halaman /atur. Kalau yang terlihat bukan yang diminta, drone tidak bergerak dan peringatannya muncul.
Perintah suara pilot (suara.py): "kanan merah kiri hijau" = payload merah ke bay kanan dulu, lalu yang hijau ke bay kiri, apa pun misinya.

Roda diam bila: tidak ada kotak dipilih, gambar terlambat atau membeku, halaman web tertutup, ada galat di program (lalu mulai lagi sendiri), program macet (ESP32 yang menghentikan).
Pilot selalu bisa mengambil alih dengan mematikan sakelar trainer di radio.
"""
import argparse, base64, json, math, os, queue, sys, threading, time, traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from concurrent.futures import ThreadPoolExecutor
from itertools import count
import cv2, kendali, numpy as np
from bentuk import NAMA, Bentuk
from detector import Detektor
from kamera import Kamera, Odometri, hijau, rapikan, rona
from kendali import BENTUK, CARI, DIAM, HABIS, RAPAT, WARNA, KalibrasiBay, Kendali, Misi, Roda, baca_config, hitung_kalibrasi, lingkar, mestinya, samping, sebut, simpan_config, urutan_kalibrasi

DIR = os.path.dirname(os.path.abspath(__file__))


class Video:
    """Selalu memberi gambar terbaru; gambar yang terlewat dibuang supaya tidak menumpuk."""

    def __init__(s, sumber):
        s.sumber, s.berkas, s.c, s.f = sumber, not isinstance(sumber, int), threading.Condition(), None
        if s.berkas and not os.path.exists(sumber): sys.exit(f"Video tidak ditemukan: {sumber}")
        threading.Thread(target=s._jalan, daemon=True).start()

    def _buka(s):
        if s.berkas: return cv2.VideoCapture(s.sumber)
        v = cv2.VideoCapture(s.sumber, cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2)
        for k, n in ((cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")), (cv2.CAP_PROP_FRAME_WIDTH, 1280), (cv2.CAP_PROP_FRAME_HEIGHT, 720), (cv2.CAP_PROP_FPS, 60), (cv2.CAP_PROP_BUFFERSIZE, 1)): v.set(k, n)
        return v

    def _jalan(s):
        while True:
            v = s._buka(); dt = 1 / (v.get(cv2.CAP_PROP_FPS) or 30); t = time.perf_counter()
            while True:
                ok, f = v.read()
                if not ok: break
                if s.berkas: t += dt; time.sleep(max(0, t - time.perf_counter()))
                with s.c: s.f = (time.perf_counter(), f); s.c.notify()       # bukan time.monotonic: di Python 3.11 Windows jam itu hanya berubah tiap 15,6 ms
            v.release(); time.sleep(.5)                           # rekaman diulang dari awal; kamera dicoba dibuka lagi

    def ambil(s):
        with s.c:
            if not s.c.wait_for(lambda: s.f is not None, .4): return None
            r, s.f = s.f, None; return r


class Radio:
    """Perintah roda ke ESP32, 40x per detik. Perintah yang lebih tua dari 0,25 detik diganti netral."""

    def __init__(s, port):
        s.port, s.u, s.t, s.esp, s.tesp = port, (0., 0.), 0., None, 0.
        if port: import serial; s.serial = serial; threading.Thread(target=s._jalan, daemon=True).start()

    def __call__(s, maju, kiri): s.u, s.t = (maju, kiri), time.perf_counter()
    def status(s): return s.esp if time.perf_counter() - s.tesp < 1 else None       # 2 aktif, 1 netral, 0 pulsa berhenti, None tidak tersambung
    asli = property(lambda s: bool(s.port))                      # radio sungguhan: letak sakelar trainernya tidak diketahui program

    def _jalan(s):
        while True:
            try:
                with s.serial.Serial(s.port, 115200, timeout=0, write_timeout=.2) as p:
                    sisa = b""
                    while True:
                        u = s.u if time.perf_counter() - s.t < .25 else (0., 0.); b = b"R,%d,%d" % (round(100 * u[0]), round(-100 * u[1])); cek = 0          # kanal 7: kanan positif
                        for c in b: cek ^= c
                        p.write(b"$%s*%02X\n" % (b, cek)); *baris, sisa = (sisa + p.read(200)).split(b"\n"); sisa = sisa[-60:]
                        for r in baris:
                            if r.startswith(b"S,") and r[2:3].isdigit(): s.esp, s.tesp = int(r[2:3]), time.perf_counter()
                        time.sleep(.025)
            except (OSError, s.serial.SerialException): time.sleep(.5)        # kabel tercabut: coba sambung lagi


class Simulator(Video):
    """Simulator pilot (SIMULATOR.html) sebagai kamera dan roda. Halamannya mengirim tiap gambar FPV ke /simulator; jawabannya denyut kanal 6 dan 7, sama dengan yang dibuat ESP32, dan kotak untuk digambar di sana."""
    UNDUH = "Unduh dari https://github.com/alviiaannnn/safmc2027-simulator/releases/latest, lalu taruh di folder program ini."

    def __init__(s, cfg, siar, berkas=""):
        F = [berkas] if berkas else [os.path.join(DIR, "SIMULATOR.html"), os.path.join(DIR, "..", "simulator", "SIMULATOR.html"), os.path.join(DIR, "..", "SIMULATOR.html"), os.path.expanduser("~/Downloads/SIMULATOR.html")]; F = next(filter(os.path.exists, F), None)
        if not F: sys.exit("SIMULATOR.html tidak ditemukan. " + s.UNDUH)
        with open(F, "rb") as f: html = f.read()
        if b'src="/atur"' not in html: sys.exit(f"{os.path.abspath(F)} versi lama, belum bisa disambung. " + s.UNDUH)
        k = cfg["kamera"]; P = dict(lensa=[960 / math.radians(k["fov_deg"]), 0, 0, .75 * k["pusat_px"][0], .75 * k["pusat_px"][1]], tunduk=k["tunduk_deg"], tinggi=k["tinggi_mm"] / 1000)      # kamera simulator disamakan dengan config.json; lensanya dihitung untuk gambar 960x540
        s.html = html.replace(b"<head>", b"<head><script>window.PICKUP=" + json.dumps(P).encode() + b"</script>", 1); s.siar, s.c, s.f, s.i = siar, threading.Condition(), None, count(); s.u, s.t = (0., 0.), 0.; s.derau = np.random.default_rng(0).integers(0, 7, (4, 720, 1280, 3), np.uint8)

    __call__ = Radio.__call__; asli = False
    def status(s): return 2

    def ambil(s):
        """Gambar yang benar-benar dipakai diberi derau halus seperti kamera sungguhan: tanpa itu, gambar drone yang diam selalu persis sama dan dikira video beku."""
        r = super().ambil()
        with s.c: s.c.notify_all()
        return r and (r[0], cv2.add(r[1], s.derau[next(s.i) % 4]))

    def terima(s, b, w):
        """Satu gambar JPEG dari halaman simulator. w: waktu di simulator saat gambar itu dibuat. Dijawab begitu gambarnya mulai dikerjakan: perintah roda yang dikembalikan selalu yang terbaru, dan simulator tidak memotret lebih cepat daripada yang bisa dikerjakan."""
        f = cv2.imdecode(np.frombuffer(b, np.uint8), 1) if b else None
        if f is None or w != w: return None
        if f.shape[:2] != (720, 1280): f = cv2.resize(f, (1280, 720))
        with s.c: s.f = (w, f); s.c.notify_all(); s.c.wait_for(lambda: s.f is None, .5)
        u = s.u if time.perf_counter() - s.t < .25 else (0., 0.); return json.dumps(dict(s.siar.d, kanal=[round(1500 + 400 * u[0]), round(1500 - 400 * u[1])])).encode()


def warna(k): return "hijau" if k.get("hijau", 0) > .5 else "merah"


class Sistem:
    """Sistem untuk drone 2 atau 3 payload. Diminta dari halaman web, dipasang oleh program utama di antara dua gambar, supaya kendali tidak pernah melihat bay yang setengah berganti."""
    def __init__(s, U): s.U, s.c, s.minta = U, threading.Condition(), None
    def ganti(s, n):
        """Menunggu sampai terpasang. False bila n tidak dikenal atau programnya tidak menjawab."""
        if type(n) is not int or n not in (2, 3): return False
        with s.c: s.minta = n if n != len(s.U.bay) else None; return s.c.wait_for(lambda: s.minta is None, 5)
    def pasang(s):
        with s.c: s.U.pakai(s.minta); s.minta = None; s.c.notify_all()


class Lacak:
    """Memberi nomor tetap pada tiap clip, dan mengingat letaknya selama di luar gambar. Posisi lama digeser menurut gerak lantai sebelum dicocokkan.
    kosong: (x, y, arah) tatakan yang payloadnya sudah diambil. tahan: nomor yang ada di rencana trainer. Bila kotaknya terlupakan, nomornya tidak diberikan ke payload lain, supaya rencananya tidak menunjuk payload yang salah."""

    def __init__(s, kam): s.kam, s.T, s.kosong, s.tahan = kam, {}, [], ()

    def __call__(s, t, D, o, yakin=True):
        """o: gerak lantai (putar, tx, ty). yakin: drone hanya bergerak menurut perintah program. Kalau tidak, misalnya dibawa terbang pilot, yang di luar gambar dilupakan."""
        c, n = math.cos(o[0]), math.sin(o[0]); geser = lambda x, y, a: (c * x - n * y + o[1], n * x + c * y + o[2], lingkar(a + o[0])); s.kosong = [geser(*p) for p in s.kosong] if yakin else []
        for k in s.T.values(): x, y, k["arah"] = geser(*k["xy"], k["arah"]); k["xy"] = x, y
        bebas = dict(s.T); ada = []
        for d in sorted(D, key=lambda d: -d["skor"]):
            x, y, z = s.kam.kasar(d["q"]); r = math.hypot(x, y)
            if r > 1800 or not -15 - .12 * r < z < 100 + .2 * r or not s.kam.utuh(d["q"]): continue      # tinggi dan jaraknya tidak mungkin untuk clip di mat, walau drone miring 7-11 derajat: benda lain di latar
            if any(math.hypot(a - x, b - y) < 50 for a, b in ada): continue       # satu payload hanya punya satu clip: kotak kedua di tempat yang sama pasti salah
            ada.append((x, y))
            jarak = lambda i: math.hypot(*(a - b * bebas[i]["skala"] for a, b in zip(bebas[i]["xy"], (x, y)))); i = min(bebas, key=jarak, default=None)
            if i is None or jarak(i) > 60 + .15 * r:
                if d["skor"] < .45: continue                                  # kotak baru harus lebih yakin daripada kotak yang sudah diikuti
                i = next(n for n in count(1) if n not in s.T and n not in s.tahan); s.T[i] = dict(id=i, depan=d["depan"], n=0, nu=0, tu=t, xy=(x, y), skala=1.)
            else: del bebas[i]
            k = s.T[i]; g = .4 if yakin and k["n"] > 2 else 1.; x, y = (a + g * (b * k["skala"] - a) for a, b in zip(k["xy"], (x, y))); k.update(q=d["q"], xy=(x, y), t=t, skor=d["skor"], depan=.8 * k["depan"] + .2 * d["depan"], n=k["n"] + 1, **({} if k["nu"] else dict(arah=math.atan2(y, x))))          # sebelum sudutnya terukur: dianggap menghadap kamera
        kembar = lambda k: any(math.dist(k["xy"], q["xy"]) < RAPAT for q in s.T.values() if q["t"] == t)          # ingatan yang sudah bergeser dari payload yang sekarang terlihat
        s.T = {i: k for i, k in s.T.items() if t - k["t"] < .5 or yakin and k["n"] >= 3 and t - k["t"] < 60 and not mestinya(*k["xy"], k["arah"]) and not kembar(k)}; return [k for k in s.T.values() if k["t"] == t]


    def teliti(s, k, x, y, a):
        """Hasil ukur dari 4 sudut. skala: perbandingannya dengan jarak dari tinggi kotak saja, yang untuk kubus di tepi gambar 10-25% terlalu jauh."""
        k["skala"] += max(1 / (k["nu"] + 1), .3) * (math.hypot(x, y) / math.hypot(*s.kam.kasar(k["q"])[:2]) - k["skala"])
        if k["nu"] < 5 or not samping((*k["xy"], k["arah"]), a): k["nu"] += 1; k["arah"] = lingkar(k["arah"] + max(1 / k["nu"], .2) * lingkar(a - k["arah"]))
    def ambil(s, z): s.T = {i: k for i, k in s.T.items() if math.hypot(k["xy"][0] - z[0], k["xy"][1] - z[1]) > 150}; s.kosong.append(tuple(z))


class Tugas:
    """Sekali jalan: satu payload atau lebih diambil berurutan. Memeriksa apakah tempatnya benar, menentukan payload mana masuk bay mana, mencari yang belum terlihat, dan mencatat hasilnya di misi.
    rencana: [(jenis, bay atau None = bebas), ...] yang belum dimulai. tuju: [(nomor kotak, bay), ...] pilihannya. hasil: [(jenis, bay), ...] yang sudah diambil. tanya: waktu trainer ditekan, selama payload di depan drone masih diperiksa.
    bukti: bacaan bentuk dari semua kotak sejak drone mendarat, dijumlah, karena payload di satu tempat selalu sejenis.
    Radio asli: letak sakelar trainer tidak terlihat oleh program, jadi begitu siap, perintah roda dikirim terus (tunggu) dan radio baru meneruskannya saat sakelar dinyalakan."""

    def __init__(s, K, L, U): s.K, s.L, s.U = K, L, U; s.siap, s.paksa, s.udara, s.tiba, s.nanti = False, False, 0., 0., 0.; s.lupa(); s.mulai([])
    def mulai(s, rencana, tunggu=False): s.rencana, s.tuju, s.sasaran, s.hasil, s.tiada, s.putar, s.tunggu, s.oto, s.tanya = rencana, [], None, [], [], False, tunggu, bool(rencana), None

    def lupa(s): s.bukti, s.tb, s.zona, s.salah = np.zeros(3), 0., None, -99.          # salah: waktu peringatan terakhir. Mendarat lagi di tempat yang salah diperingatkan lagi
    def lihat(s, t, p):
        """Satu bacaan bentuk. zona: beanbag, bola, kubus, atau None selama belum jelas, yaitu paling sedikit tiga bacaan yang yakin. Sekali jelas tidak berubah sampai drone terbang lagi: kubus yang terguling pun sering dibaca bola."""
        b = (.93 * s.bukti if t - s.tb < 1.5 else 0.) + np.log(np.maximum(p, .03)); s.bukti, s.tb = np.maximum(b - b.max(), -12.), t; a = np.sort(b)
        if s.zona is None and a[2] - a[1] > 6: s.zona = NAMA[int(b.argmax())]
    def jenis(s, k): b = s.zona or next((BENTUK[j] for j, _ in s.U.mau()), "beanbag"); return warna(k) if b == "beanbag" else b

    def di_sini(s):
        """Yang akan diambil di tempat ini: dari yang diminta misi, yang bentuknya paling mirip dengan yang terlihat."""
        m = s.U.mau(); return m and s.U.mau(max(dict.fromkeys(BENTUK[j] for j, _ in m), key=lambda b: s.bukti[NAMA.index(b)]))

    def jawab(s, t):
        """Trainer ditekan: begitu jelas payload apa yang ada di depan drone, ambil atau peringatkan. Ditunggu paling lama 1,5 detik, atau 3 detik bila dronenya baru mendarat. Bila tetap belum jelas, diperiksa sambil mendekat."""
        if s.oto and not s.tunggu and s.K.langkah in ("DEKATI", "CARI"): s.tolak(t)          # CARI: di depan hanya ada tatakan kosong, dan payloadnya baru terlihat sesudah berputar
        if s.tanya is None: return
        if s.U.mau() and not s.U.latihan and not s.zona and t - s.tanya < (3. if s.K.liar > .5 else 1.5): s.K.pesan = "Memeriksa payload di depan drone"; return
        if not s.tolak(t): m = s.di_sini(); s.mulai(m); m or s.K.batal(s.U.arahan)

    def tolak(s, t):
        """Yang terlihat bukan yang diminta misi: berhenti dan peringatkan. paksa: trainer ditekan lagi sesudah peringatan, atau payloadnya disebut lewat suara. Itu tetap dituruti, karena pilot yang lebih tahu."""
        a = not s.paksa and s.U.awas(s.zona)
        if a: s.mulai([]); s.salah = t; s.K.batal(a + ". Tekan T lagi kalau tetap mau diambil")
        return bool(a)

    def calon(s):                                                # payload yang bisa diambil: yang terlihat, dan yang diingat. Tatakan kosong kadang masih dikira payload. Batas depan .4: di foto arena 2026, 92% clip yang menghadap kamera lolos (dengan .6 hanya 64%), dan kotak yang bukan clip tidak bertambah
        return {i: (warna(k), s.K._badan((*k["xy"], k["arah"]))) for i, k in s.L.T.items() if k["depan"] > .4 and k["n"] >= 3 and all(math.hypot(k["xy"][0] - x, k["xy"][1] - y) > 120 for x, y, _ in s.L.kosong)}

    def pilihan(s, mau, cari=CARI): return s.K.pasangan(s.calon(), mau, [n for n in s.K.isi if not s.K.isi[n]], [s.K._badan(p) for p in s.L.kosong], cari=cari)[1]

    def lanjut(s, t, letak):
        """Mulai mengambil yang berikutnya. Kalau belum semuanya terlihat, dicari dulu dengan berputar di tempat mendarat, karena dari sana semua clip menghadap drone; dari dekat payload pertama, tetangganya terlihat dari samping.
        Sesudah satu putaran, yang jalurnya sempit pun dipakai, dan yang tetap tidak ada dilewati."""
        K = s.K; siaga = K.langkah == "SIAGA"; habis = siaga and s.putar
        if not s.rencana or not siaga and K.langkah != "CARI": return
        P = s.tuju if s.tuju and s.tuju[0][0] in s.calon() else s.pilihan(s.rencana, 1e3 if habis else CARI)
        if P and (habis or len(P) == len(s.rencana)):
            if s.tolak(t): return                                # payloadnya baru terlihat sesudah berputar, atau bentuknya baru jelas sesudah yang pertama diambil
            (i, n), s.tuju, s.putar = P[0], P, habis and K.pesan == HABIS; s.sasaran = s.rencana.pop(0)[0], n; K.pilih(t, letak(s.L.T[i]), n)
        elif siaga and not s.putar: s.putar = True; K.cari(t)
        elif siaga: j = s.rencana.pop(0)[0]; s.tiada.append(j); K.batal(f"Payload {j} tidak ditemukan"); s.rencana or s.selesai()

    def sesudah(s, t, z):
        """Drone baru saja kembali siaga. z: letak clip terakhir. Yang berikutnya menyusul hanya bila yang ini berhasil."""
        K = s.K
        if K.pesan.startswith("Berhasil"): s.L.ambil(z); s.hasil.append(s.sasaran); s.tuju = s.tuju[1:]; s.U.samakan(); s.rencana or s.selesai()
        elif z or K.pesan == DIAM: s.rencana = []; s.nanti = t if s.tunggu else t + 5          # z None: yang selesai baru pencariannya

    def selesai(s):
        s.siap, s.udara = s.siap and not s.hasil, 0.
        if s.hasil and s.oto: s.K.pesan = "Berhasil, " + " dan ".join(f"{j} di bay {n}" for j, n in s.hasil) + "".join(f". Payload {j} tidak ditemukan" for j in s.tiada)

    def siaga(s, t, dt, ada):
        """Dipanggil tiap gambar bila radionya asli. ada: ada payload yang terlihat. Sesudah payloadnya terambil atau dibatalkan, baru siap lagi sesudah terbang dan mendarat."""
        K = s.K
        if K.liar > .5 and (s.tunggu or s.oto and K.langkah != "SIAGA") or s.tunggu and (K.langkah == "SIAGA" and not ada or s.U.awas(s.zona)): p = "" if s.tunggu else "Pilot mengambil alih"; s.mulai([]); K.batal(p)          # pilot terbang atau mengemudi sendiri, atau payloadnya tidak terlihat lagi, atau ternyata tempatnya salah
        s.tunggu = s.tunggu and K.turut < .5
        if K.liar > .5 and not ada: s.udara += dt
        if not ada or K.liar > .2 or K.langkah != "SIAGA" or s.rencana: return
        if s.udara > 3: s.udara, s.siap, s.tiba = 0., True, t
        if s.siap and t > s.nanti and (s.zona or t - s.tiba > 3):          # bentuknya tetap belum jelas: percaya pada pilot
            s.nanti = t + .3; s.U.tebak(s.zona)
            if not s.U.awas(s.zona) and s.pilihan(m := s.di_sini()): s.mulai(m, True); s.paksa = False; K.turut = 0.


class Siar:
    """Pesan terbaru (gambar + kotak jadi satu, supaya selalu cocok) untuk semua browser yang terbuka. JPEG dibuat di utas sendiri supaya kendali tidak menunggu.
    n: banyaknya halaman yang terbuka. Halaman simulator dihitung sejak awal lewat tetap=1; ia mengambil d, tanpa gambar."""

    def __init__(s, tetap=0): s.c, s.k, s.b, s.n, s.tetap, s.d, s.baru = threading.Condition(), 0, b"", tetap, tetap, {}, queue.Queue(1); threading.Thread(target=s._jalan, daemon=True).start()

    def __call__(s, d, im=None):
        s.d = dict(d)
        try: s.baru.put_nowait((d, im))
        except queue.Full: pass                                  # gambar sebelumnya masih dibuat: lewati yang ini

    def _jalan(s):
        while True:
            d, im = s.baru.get()
            if im is not None and s.n > s.tetap: d["img"] = base64.b64encode(cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 70])[1]).decode()
            b = b"data: " + json.dumps(d, separators=(",", ":")).encode() + b"\n\n"
            with s.c: s.b, s.k = b, s.k + 1; s.c.notify_all()


def jalan(cfg, sumber, det, radio, siar, perintah, simpan=simpan_config, terus=lambda: True, U=None):
    kam = Kamera(cfg); odo = Odometri(kam, cfg["kamera"]["stik_px"]); K = Kendali(cfg); R = Roda(cfg); L = Lacak(kam); U = U or Misi(cfg); K.isi = U.isi; G = Tugas(K, L, U); bentuk = getattr(det, "bentuk", None); dengar = {}; kal = lama = None; tutup = []; intip, segar, tl = [], 0., None; fps = ms = buta = 0.; acu = None, None; ta = hidup = time.perf_counter(); sambil = ThreadPoolExecutor(1); asli = getattr(radio, "asli", False)
    urutan = lambda k: math.hypot(*k["xy"]) + 300 * abs(math.atan2(k["xy"][1], k["xy"][0])); sibuk = lambda: (G.rencana or G.tanya is not None or K.langkah != "SIAGA") and not G.tunggu
    dekat = lambda B, z: min(B, key=lambda k: math.hypot(k["xy"][0] - z[0], k["xy"][1] - z[1]), default=None)
    oto = lambda: dict(arahan=U.arahan, awas="" if sibuk() else U.awas(G.zona), zona=G.zona, latihan=bool(U.latihan), tunggu=G.tunggu)

    def ukur(k):                                                 # posisi teliti dari 4 sudut; bila ragu, pakai posisi kasar tanpa sudut. gf: kanal warna yang paling terang. Di abu-abu, tepi clip hitam ke kain merah kalah jelas dari tepi putih tatakan di sebelahnya
        for q in (rapikan(gf, k["q"])[0], k["q"]):
            p, e = kam.pose(q)
            if k["depan"] > .3 and e < max(3., .08 * np.linalg.norm(q[0] - q[3])) and abs(p[4]) < .26: return tuple(map(float, p[:3]))          # clip berdiri hampir tegak. Yang terbaca condong lebih dari 15 derajat biasanya salah tepi, dan jaraknya ikut salah sampai 30%: coba lagi dengan sudut dari detektor
        return *k["xy"], None
    letak = lambda k: ukur(k) if k["t"] == t and k["nu"] < 3 else (*(ukur(k)[:2] if k["t"] == t else k["xy"]), k["arah"] if k["nu"] else None, k["nu"])       # arahnya, dan letak yang sedang tidak terlihat, dari ingatan

    while terus():
        r = sumber.ambil()
        if r is None:
            radio(0., 0.)
            if kal or sibuk() or G.tunggu: kal = None; G.mulai([]); K.batal("Video hilang, ambil alih")
            siar(dict(kotak=[], langkah=K.langkah, pesan="Video tidak masuk", bay=K.isi, roda=[0, 0], fps=0, ms=0, esp=radio.status(), oto=oto())); continue
        t, im = r; t1 = time.perf_counter(); dt = min(t - (tl or t), .5); tl = t
        if im.shape[:2] != (720, 1280): im = cv2.resize(im, (1280, 720), interpolation=cv2.INTER_AREA)
        g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY); gf = cv2.max(cv2.max(im[..., 0], im[..., 1]), im[..., 2]).astype(np.float32); gk = cv2.resize(g, (640, 360), interpolation=cv2.INTER_AREA); cari = sambil.submit(det, im); duga = K.duga(t); o = odo(gk, tutup, duga); ubah = 99. if lama is None else cv2.absdiff(gk, lama).mean()
        buta = buta + dt if o is None and ubah > 3 and not sibuk() and not G.tunggu and kal is None else 0.
        if buta > .25: K.liar = 1.                                # gambarnya berubah, gerak lantainya tidak terbaca, dan bukan karena perintah program: drone sedang diterbangkan, jadi letak payload yang diingat tidak berlaku lagi
        L.tahan = [i for i, _ in G.tuju]; B = L(t, cari.result(), o or duga, K.liar < .5)
        if ubah > .15: hidup = t                                  # kamera hidup selalu berubah sedikit (0,9 di rekaman tim); link FPV yang putus menahan gambar terakhir (0,0)
        lama = gk; beku = t - hidup > .3
        for k in B:
            if (h := hijau(im, k["q"])) is not None: k["hijau"] = .85 * k.get("hijau", h) + .15 * h
        if K.liar > .5: G.lupa()                                  # sedang terbang: yang dilihat sesudah mendarat dinilai dari awal
        if k := min((k for k in B if k["n"] >= 3 and math.hypot(*k["xy"]) < 1100), key=lambda k: k["tu"], default=None):       # tiap gambar satu kotak diukur sudutnya dan dikenali bentuknya, bergiliran, untuk memilih dan mengingat
            k["tu"] = t; q = ukur(k)
            if q[2] is not None: L.teliti(k, *q)
            h = np.linalg.norm(k["q"][0] - k["q"][3])
            if bentuk and K.liar < .5 and k["depan"] > .4 and h < 110 and k["q"][:, 1].mean() + 1.65 * h < 720: G.lihat(t, bentuk(im, k["q"]))          # tepat di depan kubus hanya sebagian mukanya yang tampak, dan itu sering dikira beanbag

        while not perintah.empty():
            nama, d = perintah.get()
            if G.tunggu and nama not in ("bay", "radio") or nama in ("batal", "pilih", "kalibrasi"): G.tunggu and K.batal(""); G.mulai([])
            if nama in ("batal", "kalibrasi"): G.siap = False
            if nama == "batal": kal = None; K.batal()
            elif nama == "trainer":                               # tombol T atau sakelar trainer di simulator: ambil yang diminta misi
                if d.get("nyala") is False: G.siap = False; (sibuk() or kal) and (G.mulai([]), K.batal()); kal = None
                elif not sibuk() and kal is None: G.siap = True; G.tanya = t; G.paksa = t - G.salah < 8
            elif nama == "galat": K.batal("Ada galat, program mulai lagi. Periksa tahap misinya")
            elif nama == "ronda": kal = None; G.mulai([]); G.lupa(); K.batal(""); L.T, L.kosong = {}, []       # penerbangan di simulator dimulai lagi: drone berpindah seketika, jadi letak payload yang diingat tidak berlaku lagi
            elif nama == "radio": U.pasti = not asli or bool(d.get("ada"))          # radio tersambung USB ke laptop: halaman operator tahu payload mana yang dilepas
            elif nama == "suara":                                 # hasil suara.py: hanya suara pilot yang sampai menjadi rencana atau batal
                dengar = d
                if d.get("batal") and (kal or sibuk()): kal = None; G.siap = False; G.mulai([]); K.batal("Dibatalkan lewat suara")
                elif d.get("rencana") and not sibuk() and kal is None: m = [(w, s) for s, w in d["rencana"] if not K.isi[s]]; G.mulai(m); G.paksa = True; m or K.batal("Bay itu sudah terisi")
            elif nama == "bay" and d.get("sisi") in K.isi: K.isi[d["sisi"]] = bool(d.get("isi")); U.samakan(bool(d.get("lantai"))); hasattr(sumber, "lepas") and sumber.lepas(K.isi)
            elif nama == "pilih" and kal is None:                 # satu payload saja, dipilih operator, ke bay yang membutuhkannya
                k = L.T.get(d.get("id")) if isinstance(d.get("id"), int) else None
                if k:
                    j, m = G.jenis(k), U.mau()
                    if K.pilih(t, letak(k), next((n for i, n in m if i == j), m[0][1] if m else None)): G.sasaran = j, K.sisi
                elif K.langkah == "SIAGA": K.batal("Kotak itu baru saja hilang, pilih lagi")
            elif nama == "kalibrasi" and K.langkah == "SIAGA": kal = [t, [], t] if d.get("jenis") == "roda" else KalibrasiBay(K, d["jenis"]) if d.get("jenis") in K.isi else None
        if beku or siar.n == 0:
            if kal or sibuk() or G.tunggu: kal = None; G.mulai([]); K.batal("Gambar FPV membeku, ambil alih" if beku else "Halaman web tertutup")
        elif asli and U.siaga and kal is None and "belok_deg_per_m" in cfg["roda"]: G.siaga(t, dt, B)
        G.jawab(t); G.lanjut(t, letak); K.tunda = G.tunggu; lain = [k["id"] for k in L.T.values() if G.sasaran and K.langkah == "DEKATI" and G.sasaran[0] in WARNA and warna(k) != G.sasaran[0] and k["n"] >= 3]          # beanbag yang warnanya lain tidak pernah dianggap sasaran, hanya halangan
        K.ingat = [(*k["xy"], k["arah"]) for k in L.T.values() if k["t"] != t or k["id"] in lain] + L.kosong; B = [b for b in B if b["id"] not in lain]

        z = K.z; k = dekat(B, z) if z else None; jalan_ = K.langkah != "SIAGA"
        if K.langkah == "DEKATI" and k and k["depan"] > .6 and math.dist(k["xy"], z[:2]) < 60: w = np.array(rona(im, k["q"])); acu = K.mulai, acu[1] + .2 * (w - acu[1]) if acu[0] == K.mulai else w          # warna clip yang dituju
        if K.langkah == "PERIKSA" and acu[0] == K.mulai: B = [b for b in B if math.dist(rona(im, b["q"]), acu[1]) < 30]; k = dekat(B, z)          # yang warnanya lain bukan clip itu: dinding dalam tatakan yang sudah kosong
        u = K.step(t, [ukur(b) if b is k else (*b["xy"], None) for b in B], o)
        if jalan_ and K.langkah == "SIAGA": G.sesudah(t, z)
        try:
            if isinstance(kal, KalibrasiBay):
                u = kal.step(t, [ukur(b) for b in B if math.hypot(*b["xy"]) < 330], o); K.pesan = f"Kalibrasi bay {kal.sisi}…"
                if u is None:
                    u = (0., 0.); X, Y, A = kal.hasil(); cfg["roda"]["poros_ke_dinding_mm"] = X; cfg["bay"][kal.sisi + "_mm"] = Y; K.dinding, K.bay[kal.sisi] = X, Y; simpan({**cfg, "misi": U.setelan})
                    K.pesan = f"Bay {kal.sisi}: {Y:+.0f} mm dari tengah, dinding {cfg['roda']['poros_ke_kamera_mm'] - X:.0f} mm di belakang kamera, sudut {A:+.0f}°. Tersimpan."; kal = None
            elif kal:
                u = urutan_kalibrasi(t - kal[0]); K.pesan = "Kalibrasi roda…"
                if u: kal[1].append((t - kal[0], *u, t - kal[2], o)); kal[2] = t
                else:
                    u = (0., 0.); log, kal = kal[1], None; h = hitung_kalibrasi(log); r_ = cfg["roda"]; r_["poros_ke_dinding_mm"] = round(r_["poros_ke_dinding_mm"] + h["poros_ke_kamera_mm"] - r_["poros_ke_kamera_mm"], 1); s = h.pop("setengah"); r_["nyala_mati"] = not .2 < s < .8; cfg["kamera"]["arah_deg"] = h.pop("arah_deg"); r_.update(h); simpan({**cfg, "misi": U.setelan})
                    K, R = Kendali(cfg), Roda(cfg); K.isi = U.isi; G.K = K; K.pesan = f"Roda {h['maju_mm_s']:.0f} mm/s, putar {h['putar_deg_s']:.0f}°/s, latensi {1000 * h['latensi_s']:.0f} ms, {'hanya nyala/mati' if r_['nyala_mati'] else 'bisa pelan'}. Tersimpan."
        except ValueError as e: u, kal, K.pesan = (0., 0.), None, f"Kalibrasi gagal: {e}"
        u = R(u); radio(*u); T = [k for k in L.T.values() if t - k["t"] < .5]; tutup = [(*k["xy"], None) for k in T] + ([K.z] if K.z else [])        # payload yang harus diabaikan saat membaca gerak lantai

        now = time.perf_counter(); fps = 1 / (.9 / max(fps, 1) + .1 * (now - ta)); ta = now
        if siar.n:
            diam = K.langkah == "SIAGA" and not G.rencana and kal is None; salah = U.awas(G.zona)
            if diam and t > segar: segar = t + .5; intip = G.pilihan(G.di_sini()) if K.liar < .5 and not salah else []       # yang akan diambil bila trainer ditekan sekarang
            urut = {i: [a, n] for a, (i, n) in enumerate(intip if diam else G.tuju, 1 if diam else 1 + len(G.hasil))}
            z = K.z if K.langkah in ("DEKATI", "PERIKSA") else None; pil = dekat(T, z) if z else None; pil = pil if pil and math.hypot(pil["xy"][0] - z[0], pil["xy"][1] - z[1]) < 150 else None
            saran = next((k for i, _ in intip[:1] for k in T if k["id"] == i), None) or min((k for k in T if k["depan"] > .6 and G.jenis(k) in [j for j, _ in U.mau()]), key=urutan, default=None) if diam and not salah else None; kotak = []          # yang tercepat bisa sedang di luar gambar: sarankan yang terlihat dan diminta misi
            for k in T:                                           # termasuk yang terlewat di gambar ini (paling lama 0,5 detik), supaya kotak tidak berkedip saat diklik
                if k["n"] < 3 and k is not pil: continue          # kotak yang baru muncul 1-2 gambar sering salah
                a, b = k["q"].min(0) - 5, k["q"].max(0) + 5; kotak.append(dict(id=k["id"], x=round(float(a[0])), y=round(float(a[1])), w=round(float(b[0] - a[0])), h=round(float(b[1] - a[1])), depan=k["depan"] > .6, jarak=round(math.hypot(*k["xy"])), warna=G.jenis(k), pilih=k is pil, saran=k is saran, urut=urut.get(k["id"])))
            siar(dict(kotak=kotak, langkah="SIAGA" if G.tunggu else "LANJUT" if sibuk() and K.langkah == "SIAGA" else K.langkah, pesan="Gambar FPV membeku, ambil alih" if beku else "Siap. Nyalakan trainer untuk mengambil " + sebut(G.di_sini()) if G.tunggu else K.pesan, bay=K.isi, roda=[round(100 * u[0]), round(-100 * u[1])], fps=round(fps), ms=round(ms), esp=radio.status(), suara=dengar, oto=oto()), im)
        ms += .1 * (1000 * (time.perf_counter() - t1) - ms)


def layani(host, port, siar, perintah, telinga, sim=None, U=None, S=None):
    html = {}
    for j, f in (("/", "index.html"), ("/atur", "atur.html")):
        with open(os.path.join(DIR, f), "rb") as b: html[j] = b.read()
    if sim: html["/simulator"] = sim.html
    oto = lambda: json.dumps(dict(U.setelan, bay=list(U.bay), bagi=U.bagi(), pasangan=U.pasangan, lanjut=U.lanjut, ke=U.ke, tahap=U.tahap, latihan=U.latihan, arahan=U.arahan, asli=not sim)).encode()

    class Web(BaseHTTPRequestHandler):
        disable_nagle_algorithm = True
        def log_message(s, *a): pass

        def _kepala(s, kode, jenis="text/plain"): s.send_response(kode); s.send_header("Content-Type", jenis); s.send_header("Cache-Control", "no-store"); s.end_headers()

        def do_GET(s):
            if s.path in html: s._kepala(200, "text/html; charset=utf-8"); s.wfile.write(html[s.path])
            elif s.path == "/oto": s._kepala(200, "application/json"); s.wfile.write(oto())
            elif s.path == "/aliran":
                s._kepala(200, "text/event-stream"); siar.n += 1; k = siar.k          # hanya pesan baru: pesan terakhir sebelum halaman ditutup sudah basi
                try:
                    s.connection.settimeout(3)
                    while True:
                        with siar.c: siar.c.wait_for(lambda: siar.k != k, 1); b, k = (siar.b if siar.k != k else b": \n\n"), siar.k
                        s.wfile.write(b)
                except OSError: pass
                finally: siar.n -= 1
            else: s._kepala(404)

        def do_POST(s):
            n = int(s.headers.get("Content-Length") or 0); foto = sim and s.path == "/simulator"
            if s.headers.get("X-Pickup") != "1" or not 0 <= n < (4000000 if foto else 20000 if s.path == "/suara" else 4000 if s.path == "/atur" else 1000): return s._kepala(403)      # halaman lain di browser tidak bisa mengirim perintah
            if foto:
                try: b = sim.terima(s.rfile.read(n), float(s.headers.get("X-Waktu") or "nan")); s._kepala(200 if b else 400, "application/json"); return s.wfile.write(b or b"")
                except OSError: return                                                            # tab simulator ditutup di tengah pengiriman
            if s.path == "/suara": telinga(s.rfile.read(n // 2 * 2)); return s._kepala(204)       # potongan suara mikrofon, 16 bit 16 kHz
            try: d = json.loads(s.rfile.read(n) or b"{}")
            except ValueError: return s._kepala(400)
            if s.path[1:] not in ("pilih", "batal", "bay", "kalibrasi", "rekam", "trainer", "radio", "atur", "ronda") or not isinstance(d, dict): return s._kepala(404)
            if s.path in ("/atur", "/ronda"):                                                     # atur: setelan, disimpan. ronda: dari simulator, tiap latihan dimulai; ulang = misi dari awal, meja = kombinasi yang diumumkan. Tidak disimpan. bay: sistem 2 atau 3 payload. Langsung di sini, karena simulator hanya mengirim gambar selama terbang
                if "bay" in d and not S.ganti(d.pop("bay")): s._kepala(400, "application/json"); return s.wfile.write(oto())
                if s.path == "/ronda" and not d: s._kepala(200, "application/json"); return s.wfile.write(oto())          # hanya ganti drone
                ok = U.atur(d, True) if s.path == "/atur" else U.atur({"latihan": d.get("latihan"), **({"ke": 0} if d.get("ulang") else {}), **({"meja": d["meja"]} if "meja" in d else {})}); ok and s.path == "/ronda" and perintah.put(("ronda", d)); s._kepala(200 if ok else 400, "application/json"); return s.wfile.write(oto())
            if s.path == "/rekam": telinga("selesai" if d.get("selesai") else "rekam")
            else: perintah.put((s.path[1:], d))
            s._kepala(204)

    ThreadingHTTPServer.allow_reuse_address = os.name != "nt"       # di Windows, dengan ini dua program bisa memakai port yang sama, dan halaman web tersambung ke program yang salah
    try: w = ThreadingHTTPServer((host, port), Web)
    except OSError: sys.exit(f"Port {port} sedang dipakai. Program ini mungkin sudah berjalan di jendela lain: tutup jendela itu dulu.")
    w.daemon_threads = True; w.handle_error = lambda *a: isinstance(sys.exc_info()[1], OSError) or ThreadingHTTPServer.handle_error(w, *a)          # halaman ditutup di tengah jawaban: bukan kesalahan
    threading.Thread(target=w.serve_forever, daemon=True).start(); return w


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); g = a.add_mutually_exclusive_group(required=True)
    g.add_argument("--sim", action="store_true"); g.add_argument("--video"); g.add_argument("--kamera", type=int); g.add_argument("--simulator", nargs="?", const="", metavar="SIMULATOR.html", help="simulator pilot di browser sebagai drone dan kamera")
    a.add_argument("--serial", help="port ESP32, misalnya COM5 atau /dev/ttyACM0"); a.add_argument("--host", default="127.0.0.1"); a.add_argument("--port", type=int, default=8080); a.add_argument("--jenis", default="misi", choices=["misi", "beanbag", "bola", "kubus"], help="untuk --sim: misi lengkap, atau latihan mengambil satu jenis payload"); a = a.parse_args()
    if (a.sim or a.simulator is not None) and not os.environ.get("PICKUP_CONFIG"):          # latihan punya setelan sendiri: angka drone dibaca dari config.json, tetapi kombinasi meja yang diisi saat latihan tidak pernah sampai ke drone asli
        cfg = baca_config(); kendali.CONFIG = os.path.join(DIR, "config.latihan.json")
        try: cfg["misi"] = baca_config()["misi"]
        except (OSError, ValueError, KeyError): pass
        simpan_config(cfg)
    cfg = baca_config(); sim = None; siar, perintah = Siar(int(a.simulator is not None)), queue.Queue(); simpan = simpan_config
    if a.sim: from sim import KameraSim; sumber = det = KameraSim(cfg, "beanbag" if a.jenis == "misi" else a.jenis); radio = sumber; simpan = lambda c: print("mode simulasi: hasil kalibrasi tidak disimpan")
    elif a.simulator is not None:                                # drone di simulator memakai ukuran rancangan dan kalibrasi rodanya sendiri, bukan angka drone asli
        from sim import SISTEM, awal
        def simulator(n): c = awal(cfg, SISTEM[n]); c["kamera"].update(geser_kiri_mm=0, arah_deg=0); c["roda"].update(maju_mm_s=277., putar_deg_s=59.4, latensi_s=.29, reda_s=.13, nyala_mati=False, belok_deg_per_m=0.); return c
        cfg = simulator(2); sumber = radio = sim = Simulator(cfg, siar, a.simulator); det = Detektor(); simpan = lambda c: print("mode simulator: hasil kalibrasi tidak disimpan")
    else: sumber, det, radio = Video(a.video if a.video else a.kamera), Detektor(), Radio(a.serial if a.kamera is not None else None); print("Detektor:", det.nama)
    if not a.sim:
        try: det.bentuk = Bentuk()
        except cv2.error as e: print("Pengenal bentuk tidak bisa dibuka, jadi peringatan salah tempat mati:", e)
    U = Misi(cfg); S = Sistem(U); U.pasti = bool(a.sim or sim)
    if a.sim:
        if a.jenis != "misi": U.atur({"latihan": ["merah", "hijau", "merah"][:len(U.bay)] if a.jenis == "beanbag" else [a.jenis] * len(U.bay)})
        elif not any(U.meja): U.atur({"meja": ["merah", "hijau", "merah", "merah", "hijau", "hijau"]})       # contoh, supaya langsung bisa dicoba
        sumber.tempat = lambda: next((BENTUK[j] for j, _ in U.mau()), sumber.jenis)
    from suara import Telinga; layani(a.host, a.port, siar, perintah, Telinga(lambda d: perintah.put(("suara", d))), sim, U, S); print(f"Buka http://{a.host}:{a.port}{'/simulator' if sim else ''}   (Ctrl+C untuk berhenti)", flush=True)
    while True:
        try:
            jalan(cfg, sumber, det, radio, siar, perintah, simpan, terus=lambda: S.minta is None, U=U); radio(0., 0.)          # kembali dari sini: sistemnya diganti
            if sim: cfg = simulator(S.minta)
            elif a.sim: from sim import SISTEM, awal; cfg = awal(cfg, SISTEM[S.minta]); tempat = sumber.tempat; sumber = det = radio = KameraSim(cfg, sumber.jenis); sumber.tempat = tempat
            else: from sim import ganti; cfg = ganti(baca_config(), S.minta); simpan(cfg)
            S.pasang()
        except KeyboardInterrupt: radio(0., 0.); time.sleep(.1); break
        except Exception: radio(0., 0.); traceback.print_exc(); time.sleep(.5); perintah.put(("galat", {}))          # galat yang belum dikenal. Di tengah lomba tidak ada waktu menjalankan ulang program
