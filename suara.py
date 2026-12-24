"""Perintah suara pilot. "kiri merah kanan hijau": beanbag merah ke bay kiri dulu, lalu beanbag hijau ke bay kanan.

Sisi pertama mendapat warna pertama, jadi "kiri kanan merah hijau" artinya sama. Sisi yang disebut dulu diambil dulu. "batal" menghentikan, bila contohnya ada.
Contoh suara pilot ada di folder suara/: satu wav per ucapan, nama berkas = kata-katanya. Model dilatih dari situ setiap program mulai, tanpa internet.
Suara orang lain ditolak karena tidak cocok dengan contoh itu. Pakai mikrofon yang sama dengan saat merekam contoh, dekat mulut.

  py -3.11 suara.py daftar rekaman.m4a "kiri merah kanan hijau" "kiri kanan merah merah"     potong ucapan terakhir di rekaman menjadi contoh (butuh ffmpeg)
  py -3.11 suara.py coba rekaman.m4a                                                         apa yang terdengar di sebuah rekaman
  py -3.11 suara.py cek                                                                      uji dengan contoh yang ada
"""
import glob, multiprocessing, os, queue, subprocess, sys, threading, time, wave
import numpy as np

mp = multiprocessing.get_context("spawn")                          # bukan fork: program misi sudah memakai GPU dan beberapa utas

DIR = os.path.dirname(os.path.abspath(__file__)); CONTOH = os.path.join(DIR, "suara"); SR = 16000; NS = 8      # NS: keadaan per kata
SISI, WARNA = ("kiri", "kanan"), ("merah", "hijau"); DIAM = 60                                                  # ucapan selesai sesudah diam 0,6 detik
URUT = [(a, c, b, d) for a, b in (SISI, SISI[::-1]) for c in WARNA for d in WARNA]; URUT += [(a, b, c, d) for a, c, b, d in URUT]
BACAAN = ["kiri merah kanan hijau", "kiri hijau kanan merah", "kanan merah kiri hijau", "kanan hijau kiri merah", "kiri kanan merah hijau", "kiri kanan hijau merah", "kiri merah kanan merah", "kiri hijau kanan hijau", "batal", "batal"] * 2      # yang dibaca pilot saat merekam contoh di halaman web


# -------------------------------------------------------------------- suara -> ciri
def _mel(n=26, a=100., b=7000., N=512):
    f = 700 * (10 ** (np.linspace(*(2595 * np.log10(1 + np.array([a, b]) / 700)), n + 2) / 2595) - 1); k = np.arange(N // 2 + 1) * SR / N
    return np.array([np.clip(np.minimum((k - f[i]) / (f[i + 1] - f[i]), (f[i + 2] - k) / (f[i + 2] - f[i + 1])), 0, None) for i in range(n)]).T


MEL, HAM = _mel(), np.hamming(400); DCT = np.cos(np.pi / 26 * (np.arange(26) + .5)[:, None] * np.arange(1, 13)) * (2 / 26) ** .5


def ciri(x):
    """Per 10 ms: 12 angka bentuk suara, dan kekuatannya terhadap derau ruangan (dB). Yang 30 dB di bawah puncak dianggap diam, supaya derau kecil tidak berpengaruh."""
    x = np.append(x[0], x[1:] - .97 * x[:-1]); P = np.abs(np.fft.rfft(np.lib.stride_tricks.sliding_window_view(x, 400)[::160] * HAM, 512)) ** 2 @ MEL
    E = np.sort(10 * np.log10((P + 1e-9) / np.maximum(np.percentile(P, 15, 0), 1e-6)), 1)[:, -10:].mean(1); E = np.convolve(np.pad(E, 3, "edge"), np.ones(7) / 7, "valid")
    return np.log(P + 1e-3 * np.percentile(P.max(1), 98) + 1e-9) @ DCT, E


def ucapan(E, diam=DIAM):
    """Bagian yang jelas lebih keras daripada derau: [(mulai, akhir)] dalam satuan 10 ms. Jeda yang lebih pendek dari `diam` tidak memotong ucapan."""
    i = np.flatnonzero(E > 9.); p = np.flatnonzero(np.diff(i) > diam); return [(a, b + 1) for a, b in zip(i[np.r_[0, p + 1]], i[np.r_[p, len(i) - 1]]) if b - a > 15] if len(i) else []


def siap(x):
    """Satu ucapan (dengan sedikit diam di depan dan belakang) -> masukan model, atau None."""
    if len(x) < SR // 2: return None
    C, E = ciri(x); S = ucapan(E)
    if not S: return None
    a, b = max(0, S[0][0] - 10), min(len(E), S[-1][1] + 10); C, E = C[a:b], E[a:b]; C = (C - C[E > 9.].mean(0)) / 2; e = np.clip((E - np.percentile(E, 98)) / 10, -5, 0)[:, None]
    d = lambda q: (lambda p: (p[3:-1] - p[1:-3] + 2 * (p[4:] - p[:-4])) / 10)(np.pad(q, ((2, 2), (0, 0)), "edge")); return np.hstack([C, e, 2 * d(C), 2 * d(e)])


# -------------------------------------------------------------------- model kata: HMM kiri ke kanan, satu Gauss per keadaan
class Model:
    def __init__(s, X, T, putar=8):
        """X: masukan tiap contoh, T: kata-katanya."""
        s.kata = sorted({w for t in T for w in t}); s.urut = [u for u in [*URUT, ("batal",)] if set(u) <= set(s.kata)]; s.vg = np.vstack(X).var(0) + 1e-3; Z = []
        for x, t in zip(X, T):                                    # awal: ucapan dibagi rata ke kata-katanya
            z = np.full(len(x), -1); z[8:-8] = (np.arange(len(x) - 16) * len(t) * NS // (len(x) - 16)); Z.append(np.where(z < 0, -1, np.array([s.kata.index(w) for w in t])[z // NS] * NS + z % NS))
        for i in range(putar + 1):
            s._taksir(np.vstack(X), np.concatenate(Z))
            if i < putar: Z = [s._jalur(s._cocok(x), [t])[0][2] for x, t in zip(X, T)]

    def _taksir(s, X, Z):
        N = len(s.kata) * NS; s.mu = np.tile(X.mean(0), (N + 1, 1)); v = np.tile(s.vg, (N + 1, 1))         # keadaan terakhir (indeks -1) = diam
        for i in range(-1, N):
            q = X[Z == i]
            if len(q): s.mu[i] = q.mean(0); v[i] = (len(q) * q.var(0) + 1.5 * s.vg) / (len(q) + 3)
        s.v = np.maximum(v, .08 * s.vg); s.c = -.5 * np.log(2 * np.pi * s.v).sum(1)

    def _cocok(s, x): return s.c - .5 * ((x[:, None] - s.mu) ** 2 / s.v).sum(2)

    def _jalur(s, B, urut):
        """Viterbi untuk beberapa urutan kata yang sama panjang. Diam boleh ada di awal, di akhir, dan di antara kata. Hasil: [(nilai, urutan, keadaan tiap 10 ms)]"""
        q = np.array([sum(([*range(k := s.kata.index(w) * NS, k + NS), -1] for w in u), [-1]) for u in urut]); n, J = q.shape; b = B[:, q]; lewati = np.zeros((n, J), bool); lewati[:, 2:] = q[:, 1:-1] == -1
        d = np.full((n, J), -1e9); d[:, :2] = b[0, :, :2]; A = np.zeros((len(B), n, J), np.int8); g = np.full((n, 2), -1e9)
        for t in range(1, len(B)):
            c = np.stack([d - .3, np.hstack([g[:, :1], d[:, :-1]]) - 1.2, np.where(lewati, np.hstack([g, d[:, :-2]]), -1e9) - 1.5]); A[t] = c.argmax(0); d = c.max(0) + b[t]
        H = []
        for i in range(n):
            j = J - 1 if d[i, -1] >= d[i, -2] else J - 2; l = d[i, j]; z = np.zeros(len(B), int)
            for t in range(len(B) - 1, -1, -1): z[t] = q[i, j]; j -= A[t, i, j]
            H.append((l, urut[i], z))
        return H

    def nilai(s, x):
        """(kata-kata, cocok dengan suara pilot, cocok urutannya, beda dari arti lain). Semakin besar semakin yakin; 0 = sempurna untuk urutan."""
        B = s._cocok(x); H = sorted((h for n in {len(u) for u in s.urut} for h in s._jalur(B, [u for u in s.urut if len(u) == n])), key=lambda h: -h[0]); l, u, z = H[0]; on = z >= 0; n = max(1, on.sum()); p = B[on, z[on]]
        return u, p.sum() / n, (p - B[on].max(1)).sum() / n, (l - next((h[0] for h in H if arti(h[1]) != arti(u)), -1e9)) / n


def geser(x, k): return np.interp(np.arange(int(len(x) / k)) * k, np.arange(len(x)), x)      # suara k kali lebih tinggi


def arti(u): return tuple(zip([w for w in u if w in SISI], [w for w in u if w in WARNA])) or u


class Pilot:
    """Model dari semua contoh, dengan batas yang diukur dari contoh yang disisihkan. Pembanding: contoh yang sama dengan suara dibuat lebih rendah dan lebih tinggi, seperti orang lain."""

    def __init__(s, dari=CONTOH):
        F = sorted(glob.glob(os.path.join(dari, "*.wav"))); W = [(baca(f), tuple(os.path.basename(f)[:-4].split("_")[0].split("-"))) for f in F]; D = [(q, t) for x, t in W if (q := siap(x)) is not None]; s.D, s.m, s.uji = D, None, []
        if len(D) < 5: return
        k = min(len(D), 8)
        for i in range(k):                                        # tiap contoh dinilai oleh model yang tidak pernah mendengarnya
            L = [d for j, d in enumerate(D) if j % k != i]
            if {w for _, t in L for w in t} >= {w for _, t in D for w in t}: m = Model(*zip(*L)); s.uji += [(t, *m.nilai(x)) for j, (x, t) in enumerate(D) if j % k == i]
        s.lain = [Model(*zip(*[(q, t) for x, t in W for k in K if (q := siap(geser(x, k))) is not None])) for K in ((.78, .86), (1.16, 1.28))]; s.m = Model(*zip(*D)); a, b = np.array([(q[2], q[3]) for q in s.uji if arti(q[1]) == arti(q[0])] or [(-6., -2.)]).T; s.batas = a.mean() - 4 * max(a.std(), 2.2), b.mean() - 3 * max(b.std(), .8), .4, 1.

    def dengar(s, x):
        """x: suara yang memuat satu ucapan. Hasil: dict(teks, rencana=[(sisi, warna), ...] atau batal=True) bila diterima, dict(tolak=alasan) bila tidak."""
        x = siap(x)
        if x is None or not 50 < len(x) < 400: return dict(tolak="bukan perintah")
        u, a, b, c = s.m.nilai(x); d = a - max(m.nilai(x)[1] for m in s.lain); h = dict(teks=" ".join(u), nilai=[round(float(v), 1) for v in (a, b, c, d)])
        if b < s.batas[1]: return {**h, "tolak": "bukan perintah"}
        if a < s.batas[0] or d < s.batas[3]: return {**h, "tolak": "bukan suara pilot"}
        if c < s.batas[2]: return {**h, "tolak": "kurang jelas, ulangi"}
        return {**h, **(dict(batal=True) if u == ("batal",) else dict(rencana=arti(u)))}


def baca(f):
    with wave.open(f) as w: return np.frombuffer(w.readframes(w.getnframes()), np.int16) / 32768.


def simpan(x, kata):
    os.makedirs(CONTOH, exist_ok=True); n = 1; nama = "-".join(kata)
    while os.path.exists(f := os.path.join(CONTOH, f"{nama}_{n}.wav")): n += 1
    with wave.open(f, "wb") as w: w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR); w.writeframes((np.clip(x, -1, 1) * 32767).astype(np.int16).tobytes())
    return f


# -------------------------------------------------------------------- mendengarkan terus, di proses sendiri supaya tidak mengganggu kendali
class Potong:
    """Suara yang datang sedikit demi sedikit -> satu potongan per ucapan."""

    def __init__(s): s.b = np.zeros(0)
    def __call__(s, x):
        s.b = np.append(s.b, x)
        if len(s.b) < SR: return None
        S = ucapan(ciri(s.b)[1]); n = len(s.b) // 160
        if S and S[0][1] < n - DIAM: a, b = S[0]; q = s.b[max(0, a - 40) * 160:(b + 45) * 160]; s.b = s.b[(b + 20) * 160:]; return q
        if len(s.b) > 6 * SR: s.b = s.b[-SR if not S else -2 * SR:]          # hanya derau, atau suara yang tidak putus-putus
        return None


def _proses(masuk, keluar):
    P = Pilot(); potong = Potong(); keluar.put(dict(siap=P.m is not None, contoh=len(P.D))); bacaan = None
    while True:
        try: x = masuk.get(timeout=2)
        except queue.Empty:
            if multiprocessing.parent_process().is_alive(): continue
            return                                                # program misi sudah mati: jangan tertinggal
        if x == "rekam": bacaan = list(BACAAN); potong = Potong(); keluar.put(dict(baca=bacaan[0], sisa=len(bacaan))); continue
        if x == "selesai":
            bacaan = None; keluar.put(dict(info="Menyiapkan suara pilot…")); P = Pilot(); keluar.put(dict(siap=P.m is not None, contoh=len(P.D))); continue
        q = potong(np.frombuffer(x, np.int16) / 32768.)
        if q is None: continue
        if bacaan is not None:
            if siap(q) is not None and .35 * SR < len(q) - .85 * SR < 3.5 * SR: simpan(q, bacaan.pop(0).split())
            if bacaan: keluar.put(dict(baca=bacaan[0], sisa=len(bacaan)))
            else: masuk.put("selesai")
        elif P.m is not None: keluar.put(P.dengar(q))


class Telinga:
    """telinga(potongan suara 16 bit 16 kHz) dari halaman web; hasilnya dikirim ke `lapor(dict)`."""

    def __init__(s, lapor):
        s.masuk, s.keluar = mp.Queue(40), mp.Queue(); mp.Process(target=_proses, args=(s.masuk, s.keluar), daemon=True).start()
        def terus():
            while True: lapor(s.keluar.get())
        threading.Thread(target=terus, daemon=True).start()

    def __call__(s, x):
        try: s.masuk.put_nowait(x)
        except queue.Full: pass                                   # proses suara tertinggal: buang, jangan menahan halaman web


# -------------------------------------------------------------------- perintah baris
def rekaman(f): return np.frombuffer(subprocess.run(["ffmpeg", "-loglevel", "error", "-i", f, "-ac", "1", "-ar", str(SR), "-f", "s16le", "-"], capture_output=True, check=True).stdout, np.int16) / 32768.


def semua(x):
    b = x[:len(x) // 4000 * 4000].reshape(-1, 4000); x = np.append(x, np.tile(b[(b ** 2).mean(1).argmin()], 4)); p = Potong()          # ditutup 1 detik suara ruangan paling sepi, supaya ucapan terakhir ikut selesai
    return [q for i in range(0, len(x), SR // 4) if (q := p(x[i:i + SR // 4])) is not None and len(q) > 1.2 * SR]


def cek():
    P = Pilot(); g = np.random.default_rng(0); assert P.m, "contoh suara kurang dari 5"; print(len(P.D), "contoh, batas", [round(float(v), 1) for v in P.batas])
    lolos = lambda q: all(v >= t for v, t in zip(q[2:], P.batas)); benar = sum(arti(q[1]) == arti(q[0]) and lolos(q) for q in P.uji); salah = sum(arti(q[1]) != arti(q[0]) and lolos(q) for q in P.uji); print(f"contoh yang disisihkan: {benar} dari {len(P.uji)} diterima dengan benar, {salah} salah arti")
    for q in P.uji:
        if arti(q[1]) != arti(q[0]): print("   dengarkan lagi, mungkin salah baca:", "-".join(q[0]), "terdengar", " ".join(q[1]))
    X = [baca(f) for f in sorted(glob.glob(os.path.join(CONTOH, "*.wav")))]
    lain = [P.dengar(geser(x, k)) for x in X for k in (.75, .82, 1.2, 1.3)]; print(f"suara yang diubah tingginya: {sum('tolak' in h for h in lain)} dari {len(lain)} ditolak")
    derau = sum("tolak" not in P.dengar(q) for q in semua(.02 * g.standard_normal(20 * SR) * (1 + np.sin(np.arange(20 * SR) / 4000)))); print("derau 20 detik:", derau, "perintah palsu"); assert salah == 0 and benar >= .7 * len(P.uji) and all("tolak" in h for h in lain) and derau == 0; print("cek lulus")


if __name__ == "__main__":
    a = sys.argv[1:] or ["cek"]
    if a[0] == "daftar":
        Q = semua(rekaman(a[1])); T = [t.split() for t in a[2:]]; print(len(Q), "ucapan di rekaman; dipakai yang terakhir:", len(T)); assert len(Q) >= len(T) and all(set(t) <= {*SISI, *WARNA, "batal"} for t in T)
        for q, t in zip(Q[-len(T):], T): print(f"{len(q) / SR:.1f} detik", os.path.basename(simpan(q, t)))
    elif a[0] == "coba": P = Pilot(); t = time.time(); [print(P.dengar(q)) for q in semua(rekaman(a[1]))]; print(f"{time.time() - t:.1f} s")
    else: cek()
