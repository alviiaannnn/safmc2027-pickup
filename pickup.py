"""Program misi: video FPV -> kotak pada tiap clip -> pilot memilih kotak -> roda dikemudikan sampai payload menempel.

  py -3.11 pickup.py --sim                    coba seluruh alur tanpa alat (drone, kamera, payload tiruan)
  py -3.11 pickup.py --video rekaman.mp4      kotak pada rekaman, roda tidak dikirim
  py -3.11 pickup.py --simulator              payload di simulator pilot diambil program ini; buka http://127.0.0.1:8080/simulator
  python3 pickup.py --kamera 0 --serial /dev/ttyACM0      misi, dijalankan di Jetson lewat `ssh -L 8080:127.0.0.1:8080 ...` (sama dengan jalankan.bat nomor 3)

Lalu buka http://127.0.0.1:8080 di browser laptop. Dengan #suara di belakang alamat, mikrofon langsung nyala.
Perintah suara pilot (suara.py): "kiri merah kanan hijau" = payload merah ke bay kiri dulu, lalu yang hijau ke bay kanan.

Roda diam bila: tidak ada kotak dipilih, gambar terlambat atau membeku, halaman web tertutup, program macet (ESP32 yang menghentikan).
Pilot selalu bisa mengambil alih dengan mematikan sakelar trainer di radio.
"""
import argparse, base64, json, math, os, queue, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from concurrent.futures import ThreadPoolExecutor
from itertools import count
import cv2, numpy as np
from detector import Detektor
from kamera import Kamera, Odometri, hijau, rapikan
from kendali import KalibrasiBay, Kendali, Roda, baca_config, hitung_kalibrasi, simpan_config, urutan_kalibrasi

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
        if b"window.PICKUP" not in html: sys.exit(f"{os.path.abspath(F)} versi lama, belum bisa disambung. " + s.UNDUH)
        k = cfg["kamera"]; P = dict(lensa=[960 / math.radians(k["fov_deg"]), 0, 0, .75 * k["pusat_px"][0], .75 * k["pusat_px"][1]], tunduk=k["tunduk_deg"], tinggi=k["tinggi_mm"] / 1000)      # kamera simulator disamakan dengan config.json; lensanya dihitung untuk gambar 960x540
        s.html = html.replace(b"<head>", b"<head><script>window.PICKUP=" + json.dumps(P).encode() + b"</script>", 1); s.siar, s.c, s.f, s.i = siar, threading.Condition(), None, count(); s.u, s.t = (0., 0.), 0.; s.derau = np.random.default_rng(0).integers(0, 7, (4, 720, 1280, 3), np.uint8)

    __call__ = Radio.__call__
    def status(s): return 2

    def terima(s, b):
        """Satu gambar JPEG dari halaman simulator. Diberi derau halus seperti kamera sungguhan: tanpa itu, gambar drone yang diam selalu persis sama dan dikira video beku."""
        f = cv2.imdecode(np.frombuffer(b, np.uint8), 1) if b else None
        if f is None: return None
        f = cv2.add(f if f.shape[:2] == (720, 1280) else cv2.resize(f, (1280, 720)), s.derau[next(s.i) % 4])
        with s.c: s.f = (time.perf_counter(), f); s.c.notify()
        u = s.u if time.perf_counter() - s.t < .25 else (0., 0.); return json.dumps(dict(s.siar.d, kanal=[round(1500 + 400 * u[0]), round(1500 - 400 * u[1])])).encode()


class Lacak:
    """Memberi nomor tetap pada tiap clip. Posisi lama digeser menurut gerak lantai sebelum dicocokkan."""

    def __init__(s, kam): s.kam, s.T = kam, {}

    def __call__(s, t, D, o):
        if o:
            c, n = math.cos(o[0]), math.sin(o[0])
            for k in s.T.values(): x, y = k["xy"]; k["xy"] = (c * x - n * y + o[1], n * x + c * y + o[2])
        bebas = dict(s.T); ada = []
        for d in sorted(D, key=lambda d: -d["skor"]):
            x, y, z = s.kam.kasar(d["q"]); r = math.hypot(x, y)
            if r > 1800 or not -15 - .12 * r < z < 100 + .2 * r: continue      # tinggi dan jaraknya tidak mungkin untuk clip di mat, walau drone miring 7-11 derajat: benda lain di latar
            if any(math.hypot(a - x, b - y) < 50 for a, b in ada): continue       # satu payload hanya punya satu clip: kotak kedua di tempat yang sama pasti salah
            ada.append((x, y))
            jarak = lambda i: math.hypot(bebas[i]["xy"][0] - x, bebas[i]["xy"][1] - y); i = min(bebas, key=jarak, default=None)
            if i is None or jarak(i) > 60 + .15 * r:
                if d["skor"] < .45: continue                                  # kotak baru harus lebih yakin daripada kotak yang sudah diikuti
                i = next(n for n in count(1) if n not in s.T); s.T[i] = dict(id=i, depan=d["depan"], n=0)
            else: del bebas[i]
            k = s.T[i]; k.update(q=d["q"], xy=(x, y), t=t, skor=d["skor"], depan=.8 * k["depan"] + .2 * d["depan"], n=k["n"] + 1)
        s.T = {i: k for i, k in s.T.items() if t - k["t"] < .5}; return [k for k in s.T.values() if k["t"] == t]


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


def jalan(cfg, sumber, det, radio, siar, perintah, simpan=simpan_config, terus=lambda: True):
    kam = Kamera(cfg); odo = Odometri(kam, cfg["kamera"]["stik_px"]); K = Kendali(cfg); R = Roda(cfg); L = Lacak(kam); rencana, tunggu, dengar = [], 0., {}; kal = lama = None; tutup = []; fps = ms = 0.; ta = hidup = time.perf_counter(); sambil = ThreadPoolExecutor(1)
    urutan = lambda k: math.hypot(*k["xy"]) + 300 * abs(math.atan2(k["xy"][1], k["xy"][0])); warna = lambda k: "hijau" if k.get("hijau", 0) > .5 else "merah"
    dekat = lambda B, z: min(B, key=lambda k: math.hypot(k["xy"][0] - z[0], k["xy"][1] - z[1]), default=None)

    def ukur(k):                                                 # posisi teliti dari 4 sudut; bila ragu, pakai posisi kasar tanpa sudut
        q, _ = rapikan(gf, k["q"]); p, e = kam.pose(q); return tuple(map(float, p[:3])) if k["depan"] > .3 and e < max(3., .08 * np.linalg.norm(q[0] - q[3])) else (*k["xy"], None)

    while terus():
        r = sumber.ambil()
        if r is None:
            radio(0., 0.)
            if kal or rencana or K.langkah != "SIAGA": kal = None; rencana = []; K.batal("Video hilang, ambil alih")
            siar(dict(kotak=[], langkah=K.langkah, pesan="Video tidak masuk", bay=K.isi, roda=[0, 0], fps=0, ms=0, esp=radio.status())); continue
        t, im = r; t1 = time.perf_counter()
        if im.shape[:2] != (720, 1280): im = cv2.resize(im, (1280, 720), interpolation=cv2.INTER_AREA)
        g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY); gf = g.astype(np.float32); gk = cv2.resize(g, (640, 360), interpolation=cv2.INTER_AREA); cari = sambil.submit(det, im); o = odo(gk, tutup); B = L(t, cari.result(), o)
        if lama is None or cv2.absdiff(gk, lama).mean() > .15: hidup = t      # kamera hidup selalu berubah sedikit (0,9 di rekaman tim); link FPV yang putus menahan gambar terakhir (0,0)
        lama = gk; beku = t - hidup > .3
        for k in B:
            if (h := hijau(im, k["q"])) is not None: k["hijau"] = .85 * k.get("hijau", h) + .15 * h

        while not perintah.empty():
            nama, d = perintah.get()
            if nama in ("batal", "pilih", "kalibrasi"): rencana = []
            if nama == "batal": kal = None; K.batal()
            elif nama == "suara":                                 # hasil suara.py: hanya suara pilot yang sampai menjadi rencana atau batal
                dengar = d
                if d.get("batal") and (kal or rencana or K.langkah != "SIAGA"): kal = None; rencana = []; K.batal("Dibatalkan lewat suara")
                elif d.get("rencana") and K.langkah == "SIAGA" and kal is None:
                    rencana, tunggu = [(s, w) for s, w in d["rencana"] if not K.isi[s]], t + 1.
                    if not rencana: K.batal("Bay itu sudah terisi")
            elif nama == "bay" and d.get("sisi") in K.isi: K.isi[d["sisi"]] = bool(d.get("isi")); hasattr(sumber, "lepas") and sumber.lepas(K.isi)
            elif nama == "pilih" and kal is None:
                k = L.T.get(d.get("id")) if isinstance(d.get("id"), int) else None
                if k: K.pilih(t, ukur(k) if k["t"] == t else (*k["xy"], None), d.get("sisi") if d.get("sisi") in K.isi else None)
                elif K.langkah == "SIAGA": K.batal("Kotak itu baru saja hilang, pilih lagi")
            elif nama == "kalibrasi" and K.langkah == "SIAGA": kal = [t, [], t] if d.get("jenis") == "roda" else KalibrasiBay(K, d["jenis"]) if d.get("jenis") in K.isi else None
        if (beku or siar.n == 0) and (kal or rencana or K.langkah != "SIAGA"): kal = None; rencana = []; K.batal("Gambar FPV membeku, ambil alih" if beku else "Halaman web tertutup")

        if rencana and K.langkah == "SIAGA":                       # perintah suara: ambil payload berwarna itu yang paling mudah dijangkau
            s, w = rencana[0]; k = min((k for k in L.T.values() if k["depan"] > .6 and k["n"] >= 3 and warna(k) == w), key=urutan, default=None)
            if k: rencana.pop(0); K.pilih(t, ukur(k) if k["t"] == t else (*k["xy"], None), s)
            elif t > tunggu: rencana = []; K.batal(f"Payload {w} untuk bay {s} tidak terlihat. Arahkan drone, lalu ulangi perintahnya")

        z = K.z; k = dekat(B, z) if z else None; jalan_ = K.langkah != "SIAGA"; u = K.step(t, [ukur(b) if b is k else (*b["xy"], None) for b in B], o)
        if jalan_ and K.langkah == "SIAGA" and rencana: rencana, tunggu = (rencana, t + 2.) if K.pesan.startswith("Berhasil") else ([], 0.)       # yang kedua menyusul hanya bila yang pertama berhasil
        try:
            if isinstance(kal, KalibrasiBay):
                u = kal.step(t, [ukur(b) for b in B if math.hypot(*b["xy"]) < 330], o); K.pesan = f"Kalibrasi bay {kal.sisi}…"
                if u is None:
                    u = (0., 0.); X, Y, A = kal.hasil(); cfg["roda"]["poros_ke_dinding_mm"] = X; cfg["bay"][kal.sisi + "_mm"] = Y; K.dinding, K.bay[kal.sisi] = X, Y; simpan(cfg)
                    K.pesan = f"Bay {kal.sisi}: {Y:+.0f} mm dari tengah, dinding {cfg['roda']['poros_ke_kamera_mm'] - X:.0f} mm di belakang kamera, sudut {A:+.0f}°. Tersimpan."; kal = None
            elif kal:
                u = urutan_kalibrasi(t - kal[0]); K.pesan = "Kalibrasi roda…"
                if u: kal[1].append((t - kal[0], *u, t - kal[2], o)); kal[2] = t
                else:
                    u = (0., 0.); log, kal = kal[1], None; h = hitung_kalibrasi(log); r_ = cfg["roda"]; r_["poros_ke_dinding_mm"] = round(r_["poros_ke_dinding_mm"] + h["poros_ke_kamera_mm"] - r_["poros_ke_kamera_mm"], 1); s = h.pop("setengah"); r_["nyala_mati"] = not .2 < s < .8; cfg["kamera"]["arah_deg"] = h.pop("arah_deg"); r_.update(h); simpan(cfg)
                    isi, K, R = K.isi, Kendali(cfg), Roda(cfg); K.isi = isi; K.pesan = f"Roda {h['maju_mm_s']:.0f} mm/s, putar {h['putar_deg_s']:.0f}°/s, latensi {1000 * h['latensi_s']:.0f} ms, {'hanya nyala/mati' if r_['nyala_mati'] else 'bisa pelan'}. Tersimpan."
        except ValueError as e: u, kal, K.pesan = (0., 0.), None, f"Kalibrasi gagal: {e}"
        u = R(u); radio(*u); tutup = [(*k["xy"], None) for k in L.T.values()] + ([K.z] if K.z else [])        # payload yang harus diabaikan saat membaca gerak lantai

        now = time.perf_counter(); fps = 1 / (.9 / max(fps, 1) + .1 * (now - ta)); ta = now
        if siar.n:
            z = K.z if K.langkah in ("DEKATI", "PERIKSA") else None; pil = dekat(L.T.values(), z) if z else None; pil = pil if pil and math.hypot(pil["xy"][0] - z[0], pil["xy"][1] - z[1]) < 150 else None
            saran = min((k for k in L.T.values() if k["depan"] > .6), key=urutan, default=None) if K.langkah == "SIAGA" and not all(K.isi.values()) else None; kotak = []
            for k in L.T.values():                                # termasuk yang terlewat di gambar ini (paling lama 0,5 detik), supaya kotak tidak berkedip saat diklik
                if k["n"] < 3 and k is not pil: continue          # kotak yang baru muncul 1-2 gambar sering salah
                a, b = k["q"].min(0) - 5, k["q"].max(0) + 5; kotak.append(dict(id=k["id"], x=round(float(a[0])), y=round(float(a[1])), w=round(float(b[0] - a[0])), h=round(float(b[1] - a[1])), depan=k["depan"] > .6, jarak=round(math.hypot(*k["xy"])), warna=warna(k), pilih=k is pil, saran=k is saran))
            siar(dict(kotak=kotak, langkah=K.langkah, pesan="Gambar FPV membeku, ambil alih" if beku else K.pesan, bay=K.isi, roda=[round(100 * u[0]), round(-100 * u[1])], fps=round(fps), ms=round(ms), esp=radio.status(), suara=dengar), im)
        ms += .1 * (1000 * (time.perf_counter() - t1) - ms)


def layani(host, port, siar, perintah, telinga, sim=None):
    with open(os.path.join(DIR, "index.html"), "rb") as f: html = f.read()

    class Web(BaseHTTPRequestHandler):
        disable_nagle_algorithm = True
        def log_message(s, *a): pass

        def _kepala(s, kode, jenis="text/plain"): s.send_response(kode); s.send_header("Content-Type", jenis); s.send_header("Cache-Control", "no-store"); s.end_headers()

        def do_GET(s):
            if s.path == "/": s._kepala(200, "text/html; charset=utf-8"); s.wfile.write(html)
            elif s.path == "/simulator" and sim: s._kepala(200, "text/html; charset=utf-8"); s.wfile.write(sim.html)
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
            if s.headers.get("X-Pickup") != "1" or not 0 <= n < (4000000 if foto else 20000 if s.path == "/suara" else 1000): return s._kepala(403)      # halaman lain di browser tidak bisa mengirim perintah
            if foto:
                try: b = sim.terima(s.rfile.read(n)); s._kepala(200 if b else 400, "application/json"); return s.wfile.write(b or b"")
                except OSError: return                                                            # tab simulator ditutup di tengah pengiriman
            if s.path == "/suara": telinga(s.rfile.read(n // 2 * 2)); return s._kepala(204)       # potongan suara mikrofon, 16 bit 16 kHz
            try: d = json.loads(s.rfile.read(n) or b"{}")
            except ValueError: return s._kepala(400)
            if s.path[1:] not in ("pilih", "batal", "bay", "kalibrasi", "rekam") or not isinstance(d, dict): return s._kepala(404)
            if s.path == "/rekam": telinga("selesai" if d.get("selesai") else "rekam")
            else: perintah.put((s.path[1:], d))
            s._kepala(204)

    w = ThreadingHTTPServer((host, port), Web); w.daemon_threads = True; threading.Thread(target=w.serve_forever, daemon=True).start(); return w


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); g = a.add_mutually_exclusive_group(required=True)
    g.add_argument("--sim", action="store_true"); g.add_argument("--video"); g.add_argument("--kamera", type=int); g.add_argument("--simulator", nargs="?", const="", metavar="SIMULATOR.html", help="simulator pilot di browser sebagai drone dan kamera")
    a.add_argument("--serial", help="port ESP32, misalnya COM5 atau /dev/ttyACM0"); a.add_argument("--host", default="127.0.0.1"); a.add_argument("--port", type=int, default=8080); a.add_argument("--jenis", default="kubus", choices=["kubus", "bola", "beanbag"], help="payload untuk --sim"); a = a.parse_args()
    cfg = baca_config(); sim = None; siar, perintah = Siar(int(a.simulator is not None)), queue.Queue(); simpan = simpan_config
    if a.sim: from sim import KameraSim; sumber = det = KameraSim(cfg, a.jenis); radio = sumber; simpan = lambda c: print("mode simulasi: hasil kalibrasi tidak disimpan")
    elif a.simulator is not None:                                # drone di simulator memakai ukuran rancangan dan kalibrasi rodanya sendiri, bukan angka drone asli
        from sim import awal; cfg = awal(cfg, "v17"); cfg["kamera"].update(geser_kiri_mm=0, arah_deg=0); cfg["roda"].update(maju_mm_s=279., putar_deg_s=60., latensi_s=.28, nyala_mati=False, belok_deg_per_m=0.); sumber = radio = sim = Simulator(cfg, siar, a.simulator); det = Detektor(); simpan = lambda c: print("mode simulator: hasil kalibrasi tidak disimpan")
    else: sumber, det, radio = Video(a.video if a.video else a.kamera), Detektor(), Radio(a.serial if a.kamera is not None else None); print("Detektor:", det.nama)
    from suara import Telinga; layani(a.host, a.port, siar, perintah, Telinga(lambda d: perintah.put(("suara", d))), sim); print(f"Buka http://{a.host}:{a.port}{'/simulator' if sim else ''}   (Ctrl+C untuk berhenti)", flush=True)
    try: jalan(cfg, sumber, det, radio, siar, perintah, simpan)
    except KeyboardInterrupt: radio(0., 0.); time.sleep(.1)
