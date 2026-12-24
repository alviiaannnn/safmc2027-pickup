"""Cek seluruh alur lewat halaman web, tanpa alat: menjalankan `pickup.py --sim`, lalu memilih, membatalkan, menutup halaman, dan kalibrasi.

  py -3.11 cek_alur.py              sekitar 1 menit
  py -3.11 cek_alur.py beanbag      juga menguji perintah suara, bila ada contoh di suara/
"""
import glob, http.client, json, os, subprocess, sys, time
import numpy as np
from suara import SR, baca as baca_wav, geser

DIR = os.path.dirname(os.path.abspath(__file__)); PORT = 8099


def kirim(jalur, isi=None, kepala={"X-Pickup": "1"}, mentah=None):
    c = http.client.HTTPConnection("127.0.0.1", PORT, timeout=3); c.request("POST", "/" + jalur, mentah or json.dumps(isi or {}), kepala); return c.getresponse().status


class Halaman:
    def __init__(s): s.c = http.client.HTTPConnection("127.0.0.1", PORT, timeout=5); s.c.request("GET", "/aliran"); s.r = s.c.getresponse(); s.baca()
    def baca(s):
        while not (b := s.r.readline()).startswith(b"data: "): pass
        s.d = json.loads(b[6:]); s.d.pop("img", None); return s.d
    def sampai(s, syarat, batas=65.):
        t = time.monotonic()
        while not syarat(s.baca()): assert time.monotonic() - t < batas, f"terlalu lama; terakhir: {s.d['pesan']}"
        return s.d
    def pilih(s): k = next(k for k in s.sampai(lambda d: any(k["saran"] for k in d["kotak"]))["kotak"] if k["saran"]); kirim("pilih", {"id": k["id"]}); return s.sampai(lambda d: d["langkah"] == "DEKATI", 3)
    def tutup(s): s.r.close(); s.c.close()
    def ucap(s, x):                                              # seperti mikrofon di halaman web: 0,25 detik suara tiap 0,25 detik
        x = (np.concatenate([x[:4000], x[:4000], x] + [x[-4000:]] * 4) * 32767).astype(np.int16); t = time.monotonic()
        for i in range(0, len(x), 4000):
            assert kirim("suara", mentah=x[i:i + 4000].tobytes()) == 204
            while time.monotonic() - t < i / SR + .25: s.baca()


p = subprocess.Popen([sys.executable, "-B", os.path.join(DIR, "pickup.py"), "--sim", "--port", str(PORT), "--jenis", (sys.argv + ["kubus"])[1]], stdout=subprocess.DEVNULL)
try:
    for _ in range(100):
        try: http.client.HTTPConnection("127.0.0.1", PORT, timeout=1).connect(); break
        except OSError: time.sleep(.1)
    h = Halaman(); siaga = lambda d: d["langkah"] == "SIAGA"
    assert (kirim("batal", kepala={}), kirim("lain"), kirim("pilih", mentah="{"), kirim("pilih", [1]), kirim("pilih", mentah="x" * 2000)) == (403, 404, 400, 404, 403); [kirim("pilih", {"id": v}) for v in ("1", None, 999, -1, 1.5)]; kirim("bay", {"sisi": "atas"}); kirim("kalibrasi", {"jenis": "x"}); time.sleep(.3); assert siaga(h.baca()); print("permintaan yang salah ditolak")

    h.pilih(); h.sampai(lambda d: any(d["roda"]), 3); kirim("batal"); d = h.sampai(siaga, 1); assert d["roda"] == [0, 0]; print("batal:", d["pesan"])
    h.pilih(); h.sampai(lambda d: any(d["roda"]), 3); h.tutup(); time.sleep(4.); h = Halaman(); assert siaga(h.d) and h.d["roda"] == [0, 0], h.d; print("halaman ditutup saat bergerak:", h.d["pesan"])
    kirim("kalibrasi", {"jenis": "roda"}); h.sampai(lambda d: d["pesan"].startswith("Kalibrasi roda"), 2); h.tutup(); time.sleep(3.); h = Halaman(); h.sampai(lambda d: d["pesan"] == "Halaman web tertutup" and d["roda"] == [0, 0], 1); print("halaman ditutup saat kalibrasi: berhenti")
    F = sorted(glob.glob(os.path.join(DIR, "suara", "kiri-*_1.wav")))
    if "beanbag" in sys.argv and F:
        h.sampai(lambda d: d["suara"].get("siap"), 60); x = baca_wav(F[0]); h.ucap(geser(x, 1.3)); d = h.sampai(lambda d: d["suara"].get("tolak"), 6); assert siaga(d); print("suara orang lain ditolak:", d["suara"]["tolak"])
        h.ucap(x); d = h.sampai(lambda d: any(k["pilih"] for k in d["kotak"]), 8); s, w = d["suara"]["rencana"][0]; assert next(k["warna"] for k in d["kotak"] if k["pilih"]) == w and d["pesan"].endswith(s), d; kirim("batal"); h.sampai(siaga, 1); print("suara pilot:", d["suara"]["teks"], "-> payload", w, "|", d["pesan"])
    kirim("kalibrasi", {"jenis": "roda"}); h.sampai(lambda d: d["pesan"].startswith("Kalibrasi roda"), 2); d = h.sampai(lambda d: not d["pesan"].startswith("Kalibrasi roda"), 20); print("kalibrasi:", d["pesan"]); assert "Tersimpan" in d["pesan"]
    kirim("kalibrasi", {"jenis": "kiri"}); h.sampai(lambda d: d["pesan"].startswith("Kalibrasi bay"), 2); d = h.sampai(lambda d: not d["pesan"].startswith("Kalibrasi bay"), 20); print("kalibrasi bay tanpa payload:", d["pesan"]); assert "gagal" in d["pesan"]
    n = coba = 0
    while n < 2 and coba < 4: t = time.monotonic(); h.pilih(); d = h.sampai(siaga); coba += 1; n = sum(d["bay"].values()); print(f"pickup {coba}: {d['pesan']} ({time.monotonic() - t:.1f} s)")
    assert n == 2; kirim("pilih", {"id": 1}); time.sleep(.3); d = h.baca(); assert siaga(d) and not any(k["saran"] for k in d["kotak"])
    for n in d["bay"]: kirim("bay", {"sisi": n, "isi": False})
    h.sampai(lambda d: not any(d["bay"].values()), 2); h.pilih(); d = h.sampai(siaga); print("sesudah kedua bay dikosongkan:", d["pesan"], f"| {d['fps']} fps, proses {d['ms']} ms"); assert p.poll() is None; print("cek alur lulus")
finally: p.terminate()
