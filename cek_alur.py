"""Cek seluruh alur lewat halaman web, tanpa alat: menjalankan `pickup.py --sim`, lalu memilih, membatalkan, menutup halaman, mengisi kombinasi meja saji, kalibrasi, dan menjalankan misinya dengan trainer. Setelannya memakai salinan config.json.

  py -3.11 cek_alur.py            sekitar 1,5 menit
  py -3.11 cek_alur.py suara      juga menguji perintah suara, bila ada contoh di suara/
"""
import glob, http.client, json, os, shutil, subprocess, sys, tempfile, time
import numpy as np
from types import SimpleNamespace as Tiruan
from pickup import Tugas
from suara import SR, baca as baca_wav, geser

DIR = os.path.dirname(os.path.abspath(__file__)); PORT = 8099; TMP = tempfile.TemporaryDirectory(); CONFIG = shutil.copy(os.path.join(DIR, "config.json"), TMP.name)


def kirim(jalur, isi=None, kepala={"X-Pickup": "1"}, mentah=None):
    c = http.client.HTTPConnection("127.0.0.1", PORT, timeout=3); c.request("POST", "/" + jalur, mentah or json.dumps(isi or {}), kepala); return c.getresponse().status


def lihat(jalur): c = http.client.HTTPConnection("127.0.0.1", PORT, timeout=3); c.request("GET", "/" + jalur); r = c.getresponse(); return r.status, r.read()
def setelan():
    with open(CONFIG) as f: return json.load(f)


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


P = []; G = Tugas(Tiruan(langkah="CARI", batal=P.append), None, Tiruan(awas=lambda z: z and "Salah tempat")); G.mulai([("hijau", "kiri")]); G.jawab(0.); assert not P
G.zona = "kubus"; G.jawab(.1); assert P and not G.rencana; print("di depan hanya tatakan kosong, lalu terlihat payload yang salah: berhenti dan diperingatkan")

RUSAK = os.path.join(TMP.name, "rusak")                         # bila berkas ini ada, program mendapat satu galat buatan
SISIP = """import os, runpy, sys, kendali
rusak, asal = sys.argv[1], kendali.Kendali.step; del sys.argv[:2]
def step(s, *a):
    if os.path.exists(rusak): os.remove(rusak); raise RuntimeError("galat buatan cek_alur.py")
    return asal(s, *a)
kendali.Kendali.step = step; runpy.run_path(sys.argv[0], run_name="__main__")"""
p = subprocess.Popen([sys.executable, "-B", "-X", "utf8", "-c", SISIP, RUSAK, os.path.join(DIR, "pickup.py"), "--sim", "--port", str(PORT)], stdout=subprocess.DEVNULL, cwd=DIR, env={**os.environ, "PICKUP_CONFIG": CONFIG})
try:
    for _ in range(100):
        try: http.client.HTTPConnection("127.0.0.1", PORT, timeout=1).connect(); break
        except OSError: time.sleep(.1)
    h = Halaman(); siaga = lambda d: d["langkah"] == "SIAGA"
    assert (kirim("batal", kepala={}), kirim("lain"), kirim("pilih", mentah="{"), kirim("pilih", [1]), kirim("pilih", mentah="x" * 2000)) == (403, 404, 400, 404, 403); [kirim("pilih", {"id": v}) for v in ("1", None, 999, -1, 1.5)]; kirim("bay", {"sisi": "atas"}); kirim("kalibrasi", {"jenis": "x"}); time.sleep(.3); assert siaga(h.baca()); print("permintaan yang salah ditolak")
    oto = lambda: json.loads(lihat("oto")[1]); c = setelan(); MEJA = ["merah", "hijau", "merah", "merah", "hijau", "hijau"]; assert lihat("atur")[0] == 200 == kirim("atur", {"meja": MEJA, "bola": "hijau", "kanan": "merah", "ke": 0}); lama = oto(); b = setelan(); assert b.pop("misi")["meja"] == MEJA and b == {k: v for k, v in c.items() if k != "misi"} and lama["pasangan"] == [["merah"] * 2, ["hijau"] * 2, ["merah", "hijau"]] and lama["arahan"] == "Ambil 2 beanbag merah", lama
    assert (kirim("atur", kepala={}), kirim("atur", [1]), *(kirim("atur", d) for d in ({"meja": ["biru"]}, {"meja": 3}, {"bola": "kubus"}, {"tahap": {"atas": 1}}, {"ke": 99})), kirim("ronda", {"latihan": ["x"]})) == (403, 404, 400, 400, 400, 400, 400, 400) and oto() == lama; print("kombinasi meja: yang salah ditolak, yang benar tersimpan tanpa mengubah isi config.json lainnya")

    h.pilih(); h.sampai(lambda d: any(d["roda"]), 3); kirim("batal"); d = h.sampai(siaga, 1); assert d["roda"] == [0, 0]; print("batal:", d["pesan"])
    h.pilih(); h.sampai(lambda d: any(d["roda"]), 3); h.tutup(); time.sleep(4.); h = Halaman(); assert siaga(h.d) and h.d["roda"] == [0, 0], h.d; print("halaman ditutup saat bergerak:", h.d["pesan"])
    h.pilih(); h.sampai(lambda d: any(d["roda"]), 3); open(RUSAK, "w").close(); d = h.sampai(lambda d: d["pesan"].startswith("Ada galat"), 5); assert siaga(d) and d["roda"] == [0, 0], d; h.pilih(); kirim("batal"); h.sampai(siaga, 1); print("galat di tengah jalan:", d["pesan"])
    kirim("kalibrasi", {"jenis": "roda"}); h.sampai(lambda d: d["pesan"].startswith("Kalibrasi roda"), 2); h.tutup(); time.sleep(3.); h = Halaman(); h.sampai(lambda d: d["pesan"] == "Halaman web tertutup" and d["roda"] == [0, 0], 1); print("halaman ditutup saat kalibrasi: berhenti")
    F = sorted(glob.glob(os.path.join(DIR, "suara", "kiri-*_1.wav")))
    if "suara" in sys.argv and F:
        h.sampai(lambda d: d["suara"].get("siap"), 60); x = baca_wav(F[0]); h.ucap(geser(x, 1.3)); d = h.sampai(lambda d: d["suara"].get("tolak"), 6); assert siaga(d); print("suara orang lain ditolak:", d["suara"]["tolak"])
        h.ucap(x); d = h.sampai(lambda d: any(k["pilih"] for k in d["kotak"]), 8); s, w = d["suara"]["rencana"][0]; assert next(k["warna"] for k in d["kotak"] if k["pilih"]) == w and d["pesan"].endswith(s), d; kirim("batal"); h.sampai(siaga, 1); print("suara pilot:", d["suara"]["teks"], "-> payload", w, "|", d["pesan"])
    kirim("kalibrasi", {"jenis": "roda"}); h.sampai(lambda d: d["pesan"].startswith("Kalibrasi roda"), 2); d = h.sampai(lambda d: not d["pesan"].startswith("Kalibrasi roda"), 20); print("kalibrasi:", d["pesan"]); assert "Tersimpan" in d["pesan"]
    kirim("kalibrasi", {"jenis": "kiri"}); h.sampai(lambda d: d["pesan"].startswith("Kalibrasi bay"), 2); d = h.sampai(lambda d: not d["pesan"].startswith("Kalibrasi bay"), 20); print("kalibrasi bay tanpa payload:", d["pesan"]); assert "gagal" in d["pesan"]
    n = coba = 0
    while n < 2 and coba < 4: t = time.monotonic(); h.pilih(); d = h.sampai(siaga); coba += 1; n = sum(d["bay"].values()); print(f"pickup {coba}: {d['pesan']} ({time.monotonic() - t:.1f} s)")
    assert n == 2; kirim("pilih", {"id": 1}); time.sleep(.3); d = h.baca(); assert siaga(d) and not any(k["saran"] for k in d["kotak"]) and d["oto"]["arahan"] == "Jatuhkan 2 beanbag merah", d
    for n in d["bay"]: kirim("bay", {"sisi": n, "isi": False})
    h.sampai(lambda d: d["oto"]["arahan"] == "Ambil 2 kubus", 2); t = time.monotonic(); h.sampai(lambda d: time.monotonic() - t > 3.5); h.sampai(lambda d: any(k["saran"] for k in d["kotak"]))          # beanbagnya sudah dijatuhkan: drone terbang ke tempat kubus
    kirim("trainer", {"nyala": True}); h.sampai(lambda d: any(d["roda"]), 5); kirim("trainer", {"nyala": False}); d = h.sampai(siaga, 1); assert d["roda"] == [0, 0] and not any(d["bay"].values()), d; print("trainer dimatikan di tengah jalan:", d["pesan"])
    t = time.monotonic(); kirim("trainer", {"nyala": True}); h.sampai(lambda d: not siaga(d), 3); d = h.sampai(siaga, 90); print(f"trainer: {d['pesan']} ({time.monotonic() - t:.1f} s) | {d['fps']} fps, proses {d['ms']} ms"); assert all(d["bay"].values()) and d["pesan"].count("kubus di bay") == 2 and d["oto"]["arahan"] == "Jatuhkan 2 kubus", d
    kirim("atur", {"ke": 1}); d = h.sampai(lambda d: d["oto"]["awas"], 8); kirim("trainer", {"nyala": True}); d = h.sampai(lambda d: d["pesan"].startswith("Salah tempat: ini kubus. Misi sekarang mengambil 2 beanbag hijau"), 3); time.sleep(.5); d = h.baca(); assert siaga(d) and d["roda"] == [0, 0], d; print("salah tempat:", d["pesan"]); assert p.poll() is None; print("cek alur lulus")
finally: p.terminate(); p.wait(); TMP.cleanup()
