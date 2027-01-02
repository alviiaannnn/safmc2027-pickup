"""Menu pemakaian sehari-hari. Windows: klik dua kali jalankan.bat. Jetson: python3 mulai.py

Bisa juga langsung: jalankan.bat 1    atau    jalankan.bat cek
"""
import glob, io, os, socket, subprocess, sys, tarfile, threading, time, webbrowser
from http.client import HTTPException
from urllib.request import urlopen

DIR = os.path.dirname(os.path.abspath(__file__)); os.chdir(DIR)
JETSON, DI_JETSON = "nvidia@192.168.55.1", "safmc-pickup"              # alamat bawaan Jetson lewat kabel USB-C
KIRIM = ["*.py", "index.html", "atur.html", "kontak.json", "clip.onnx", "bentuk.onnx", "suara/*.wav"]
ESP = {0x303A: "usb", 0x10C4: "uart", 0x1A86: "uart", 0x0403: "uart"}  # pembuat port USB di papan ESP32: bawaan Espressif, CP210x, CH340, FTDI
ALAMAT = "http://127.0.0.1:8080/"


def buka_halaman(jalur="", port=8080):
    """Buka browser begitu program siap. Bila contoh suara pilot sudah ada, mikrofon langsung nyala. False: programnya masih jalan di jendela lain. Tanpa cek ini browser membuka halaman program yang lama itu."""
    try: socket.create_server(("127.0.0.1", port)).close()
    except OSError: print(f"\nProgram ini masih berjalan di jendela lain. Tutup jendela itu dulu, lalu pilih lagi.\nBila hanya ingin membuka halamannya: {ALAMAT}{jalur}"); return False
    alamat = f"http://127.0.0.1:{port}/"
    def tunggu():
        for _ in range(120):
            try: socket.create_connection(("127.0.0.1", port), 1).close(); return webbrowser.open(alamat + (jalur or ("#suara" if glob.glob("suara/*.wav") else "")))
            except OSError: time.sleep(.5)
    threading.Thread(target=tunggu, daemon=True).start(); return True


def pickup(*a, jalur="", port=8080):
    if not buka_halaman(jalur, port): return 1
    print(f"\nHalaman web terbuka sendiri di http://127.0.0.1:{port}/{jalur}\nUntuk berhenti: tekan Ctrl+C di jendela ini.\n")
    try: subprocess.run([sys.executable, "-X", "utf8", "pickup.py", *a, "--port", str(port)])
    except KeyboardInterrupt: pass


def esp32():
    """(port, jenis) papan ESP32 yang tercolok, atau (None, None)."""
    from serial.tools import list_ports; return next(((p.device, ESP[p.vid]) for p in list_ports.comports() if p.vid in ESP), (None, None))


def kamera():
    """Nomor kamera FPV. Bila ada beberapa, gambarnya ditampilkan supaya bisa dipilih."""
    import cv2, numpy as np; G = {}
    for i in range(5):
        v = cv2.VideoCapture(i, cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2)
        for _ in range(8 if v.isOpened() else 0): ok, f = v.read(); G.update({i: f} if ok else {})
        v.release()
    if len(G) < 2: return next(iter(G), None)
    T = [cv2.putText(cv2.resize(f, (480, 270)), f"tekan {i}", (14, 44), 0, 1.3, (0, 255, 255), 3) for i, f in G.items()]
    if os.name == "nt" or os.environ.get("DISPLAY"):
        print("Lihat jendela gambar: tekan nomor yang menampilkan kamera drone."); cv2.imshow("Pilih kamera drone", np.hstack(T))
        while (k := cv2.waitKey(0) - 48) not in G: pass
        cv2.destroyAllWindows(); return k
    return int(input(f"Nomor kamera drone {list(G)}: "))


# -------------------------------------------------------------------- pilihan menu
def simulasi():
    """Simulasi, tanpa alat apa pun"""
    j = {"2": "beanbag", "3": "bola", "4": "kubus"}.get(input("1 misi lengkap, 2 beanbag saja, 3 bola saja, 4 kubus saja [1]: ").strip(), "misi") if sys.stdin.isatty() else "misi"; return pickup("--sim", "--jenis", j)


def misi():
    """Misi, program berjalan di komputer ini"""
    k = kamera(); p, _ = esp32()
    if k is None: return print("Kamera tidak ditemukan. Colokkan Hawkeye Box ke USB, nyalakan, lalu ulangi.")
    if not p and input("ESP32 tidak ditemukan, jadi roda tidak akan bergerak. Lanjut hanya untuk melihat video? (y/t): ").lower() != "y": return
    print(f"Kamera {k}, ESP32 {p or 'tidak ada'}"); return pickup("--kamera", str(k), *(["--serial", p] if p else []))


def misi_jetson():
    """Misi, program berjalan di Jetson"""
    if not buka_halaman(): return 1
    print(f"\nMenyambung ke {JETSON}. Bila diminta, ketik kata sandi Jetson.\nHalaman web terbuka sendiri di {ALAMAT}\nUntuk berhenti: tekan Ctrl+C.\n")
    subprocess.run(["ssh", "-t", "-L", "8080:127.0.0.1:8080", JETSON, f"cd {DI_JETSON} && P=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -1); [ -n \"$P\" ] || echo 'ESP32 tidak ditemukan di Jetson: roda tidak akan bergerak.'; python3 pickup.py --kamera 0 ${{P:+--serial $P}}"])


def kirim_jetson():
    """Kirim atau perbarui program di Jetson"""
    b = io.BytesIO()
    with tarfile.open(fileobj=b, mode="w") as t: [t.add(f, f.replace("\\", "/")) for g in KIRIM for f in glob.glob(g)]; t.add("config.json", "config.bawaan.json")
    print(f"Mengirim ke {JETSON}. Bila diminta, ketik kata sandi Jetson.")
    r = subprocess.run(["ssh", JETSON, f"mkdir -p {DI_JETSON} && cd {DI_JETSON} && tar --warning=no-timestamp -xf - && python3 -c 'import cv2, numpy, serial' && python3 sim.py perbarui && echo 'Program di Jetson siap.' || echo 'Program di Jetson belum siap. Paket Python yang dibutuhkan: cv2, numpy, dan serial. Pasang dulu, lalu kirim lagi.'"], input=b.getvalue()); print("Terkirim." if r.returncode == 0 else "Gagal terkirim. Cek kabel USB-C dan Jetson sudah menyala.")


def unggah_esp32():
    """Unggah program ke ESP32-C6"""
    p, j = esp32()
    if not p: return print("ESP32 tidak ditemukan. Pakai kabel USB data. Bila masih tidak muncul: tahan tombol BOOT, colokkan kabel, lalu lepas tombolnya.")
    print(f"ESP32 di {p}"); r = subprocess.run([sys.executable, "-m", "esptool", "--chip", "esp32c6", "--port", p, "write-flash", "0x0", f"esp32_ppm/esp32_ppm_{j}.bin"]); print("Selesai. Cabut dan colok lagi kabelnya." if r.returncode == 0 else "Gagal. Tutup program lain yang memakai port itu, lalu coba lagi.")


def ukuran():
    """Ganti ukuran drone: 2 payload (baru atau lama) atau 3 payload"""
    d = {"2": "rekaman", "3": "tiga"}.get(input("1 drone baru 2 payload, 2 drone lama (yang ada di rekaman FPV), 3 drone 3 payload [1]: ").strip(), "v17"); subprocess.run([sys.executable, "-X", "utf8", "sim.py", "pasang", d])
    if input("Ganti juga di Jetson? (y/t): ").lower() == "y": subprocess.run(["ssh", JETSON, f"cd {DI_JETSON} && python3 sim.py pasang {d}"])
    print("Ulangi kalibrasi roda dan bay sesudah ini.")


def cek():
    """Periksa pemasangan dan kecepatan komputer"""
    import cv2, numpy as np; from concurrent.futures import ThreadPoolExecutor; from bentuk import Bentuk; from detector import Detektor; from kamera import Kamera, Odometri; from kendali import baca_config; from sim import KameraSim
    cfg = baca_config(); S, det, bentuk, odo, P, T = KameraSim(cfg, "beanbag"), Detektor(), Bentuk(), Odometri(Kamera(cfg), cfg["kamera"]["stik_px"]), ThreadPoolExecutor(1), []
    for i in range(80):
        _, im = S.ambil(); t = time.perf_counter(); g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY); g.astype(np.float32); c = P.submit(det, im); odo(cv2.resize(g, (640, 360), interpolation=cv2.INTER_AREA), []); [bentuk(im, k["q"]) for k in c.result()[:1]]; T.append(time.perf_counter() - t)
    f = 1 / np.median(T[20:]); print(f"Kecepatan: sekitar {f:.0f} gambar per detik ({det.nama}).", "Cukup untuk misi." if f >= 15 else "Pas-pasan. Tutup program lain sebelum misi." if f >= 12 else "TERLALU LAMBAT untuk misi (minimal 12). Simulasi tetap bisa, misi sebaiknya lewat Jetson.")
    r = subprocess.run([sys.executable, "-X", "utf8", "sim.py", "cek"], capture_output=True, text=True, encoding="utf-8"); print("Program simulasi dan pengendali: baik." if r.returncode == 0 else r.stdout + r.stderr); p, _ = esp32(); print(f"ESP32: {p or 'tidak tercolok (hanya perlu saat misi)'}"); return r.returncode


def simulator():
    """Simulator pilot, payload diambil program ini"""
    kosong = None
    for port in range(8080, 8090):                                 # 8080 bisa sedang dipakai simulasi, misi, atau program lain: pakai nomor berikutnya
        try: socket.create_server(("127.0.0.1", port)).close(); kosong = kosong or port; continue
        except OSError: pass
        try:
            with urlopen(f"http://127.0.0.1:{port}/simulator", timeout=2) as r:
                if b"window.PICKUP" in r.read(4000): webbrowser.open(r.url); print("Simulatornya sudah berjalan. Halamannya dibuka lagi."); return 0
        except (OSError, HTTPException): pass
    if not kosong: print("Port 8080 sampai 8089 semuanya terpakai. Tutup program lain, lalu coba lagi."); return 1
    return pickup("--simulator", *filter(None, [os.environ.get("SIMULATOR_HTML")]), jalur="simulator", port=kosong)


MENU = [simulasi, misi, misi_jetson, kirim_jetson, unggah_esp32, ukuran, cek, simulator]

if __name__ == "__main__":
    a = sys.argv[1:]
    if a: sys.exit(({f.__name__: f for f in MENU} | {str(i): f for i, f in enumerate(MENU, 1)})[a[0]]())
    while True:
        print("\n  PICKUP PAYLOAD SAFMC\n"); [print(f"  {i}  {f.__doc__}") for i, f in enumerate(MENU, 1)]; print("  0  Selesai\n")
        try: n = input("Pilih nomor: ").strip()
        except (EOFError, KeyboardInterrupt): break
        if n == "0": break
        if n in map(str, range(1, len(MENU) + 1)):
            try: MENU[int(n) - 1]()
            except KeyboardInterrupt: pass
