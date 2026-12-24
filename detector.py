"""Detektor muka binder clip: gambar FPV -> daftar clip (4 sudut, skor, menghadap depan atau samping).

  py -3.11 detector.py latih [menit]     latih dari dataset/ lalu simpan clip.onnx
  py -3.11 detector.py uji               ukur pada rekaman yang tidak dipakai latihan

Dipakai lewat kelas Detektor: di Jetson lewat TensorRT (GPU), di laptop lewat OpenCV (CPU). PyTorch hanya perlu saat latihan.
Urutan sudut: kiri-atas, kanan-atas, kanan-bawah, kiri-bawah, dalam piksel gambar 1280x720.
"""
import json, os, sys, time, zlib
import cv2, numpy as np

DIR = os.path.dirname(os.path.abspath(__file__))
W, H, S = 640, 352, 8                       # ukuran masukan jaringan dan ukuran satu sel
SX, SY = 1280 / W, 720 / H                  # masukan -> piksel 1280x720
NORM = 32.                                  # satuan keluaran sudut (piksel masukan)


def blob(im):                               # BGR 1280x720 -> masukan jaringan
    if im.shape[:2] != (H, W): im = cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA)
    return im.astype(np.float32).transpose(2, 0, 1)[None] / 255.


def decode(o, thr=.35):
    """o: (10, H/8, W/8) = skor depan, skor samping, 8 selisih sudut. Hasil diurutkan dari skor tertinggi."""
    p = 1 / (1 + np.exp(-o[:2])); h = p.max(0); out = []
    peak = (h >= thr) & (h >= cv2.dilate(h, np.ones((3, 3), np.uint8)))
    for i, j in np.argwhere(peak):
        q = (o[2:, i, j].reshape(4, 2) * NORM + [(j + .5) * S, (i + .5) * S]) * [SX, SY]
        out.append(dict(q=q, skor=float(h[i, j]), depan=float(p[0, i, j] / (p[0, i, j] + p[1, i, j] + 1e-6))))
    out.sort(key=lambda d: -d["skor"]); keep = []
    for d in out:                           # dua puncak untuk clip yang sama: simpan yang skornya tertinggi
        c, r = d["q"].mean(0), .5 * np.linalg.norm(d["q"][0] - d["q"][3])
        if all(np.linalg.norm(c - k["q"].mean(0)) > max(12., .7 * r, .35 * np.linalg.norm(k["q"][0] - k["q"][3])) for k in keep): keep.append(d)
    return keep


class Detektor:
    def __init__(self, onnx=os.path.join(DIR, "clip.onnx"), thr=.35):
        self.thr = thr
        try: self.f = self._trt(onnx); self.nama = "TensorRT"
        except ImportError:
            net = cv2.dnn.readNetFromONNX(onnx); self.nama = "OpenCV CPU"
            def f(x): net.setInput(x); return net.forward()
            self.f = f

    def _trt(self, onnx):
        import ctypes, tensorrt as trt      # sudah terpasang di JetPack; tidak butuh PyTorch
        with open(onnx, "rb") as f: isi = f.read()
        eng = f"{onnx[:-5]}-{zlib.crc32(isi):08x}.engine"; cu = ctypes.CDLL("libcudart.so"); log = trt.Logger(trt.Logger.ERROR)
        if not os.path.exists(eng):         # sekali saja per model; nama berkas memuat sidik jari model, karena jam Jetson bisa mundur
            b = trt.Builder(log); n = b.create_network(); ps = trt.OnnxParser(n, log)
            if not ps.parse(isi): raise RuntimeError("clip.onnx tidak terbaca TensorRT")
            s = b.build_serialized_network(n, b.create_builder_config())
            with open(eng, "wb") as f: f.write(s)
        e = trt.Runtime(log).deserialize_cuda_engine(open(eng, "rb").read()); ctx = e.create_execution_context(); arr = []
        for i in range(e.num_io_tensors):   # memori bersama CPU-GPU, jadi tidak perlu menyalin
            nm = e.get_tensor_name(i); sh = tuple(e.get_tensor_shape(nm)); p = ctypes.c_void_p()
            if cu.cudaMallocManaged(ctypes.byref(p), ctypes.c_size_t(int(np.prod(sh)) * 4), 1): raise RuntimeError("memori GPU gagal")
            ctx.set_tensor_address(nm, p.value); arr.append(np.ctypeslib.as_array(ctypes.cast(p, ctypes.POINTER(ctypes.c_float)), sh))
        self._simpan = (e, ctx, log)
        def f(x):
            cu.cudaSetDevice(0); arr[0][:] = x                                  # GPU harus dikaitkan ke utas yang memanggil; tanpa ini gambar pertama gagal
            if not ctx.execute_async_v3(0) or cu.cudaStreamSynchronize(ctypes.c_void_p(0)): raise RuntimeError("GPU gagal menghitung")
            return arr[1]
        return f

    def __call__(self, im): return decode(np.array(self.f(blob(im))[0]), self.thr)


# ---------------------------------------------------------------- latihan (hanya di sini PyTorch dipakai)
def buat_net():
    import torch.nn as nn, torch
    def cb(a, b, s=1, d=1): return nn.Sequential(nn.Conv2d(a, b, 3, s, d, d, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True))
    class Res(nn.Module):
        def __init__(s, c, d=1): super().__init__(); s.a = cb(c, c, 1, d); s.b = nn.Sequential(nn.Conv2d(c, c, 3, 1, 1, bias=False), nn.BatchNorm2d(c))
        def forward(s, x): return torch.relu(x + s.b(s.a(x)))
    class Net(nn.Module):
        def __init__(s):
            super().__init__()
            s.a = nn.Sequential(cb(3, 16, 2), cb(16, 24, 2), Res(24), cb(24, 48, 2), Res(48), Res(48))
            s.b = nn.Sequential(cb(48, 96, 2), Res(96), Res(96, 2), Res(96), nn.Conv2d(96, 48, 1))
            s.up = nn.Upsample(scale_factor=2, mode="nearest"); s.c = nn.Sequential(cb(48, 64), Res(64)); s.o = nn.Conv2d(64, 10, 1)
            nn.init.constant_(s.o.bias[:2], -4.); nn.init.constant_(s.o.bias[2:], 0.)
        def forward(s, x): f = s.a(x); return s.o(s.c(f + s.up(s.b(f))))
    return Net()


def muat(dirs, bagian):
    """bagian: 'latih' atau 'uji'. Label: {frame: {"clip": [{"q": 4 sudut, "depan": 0/1}], "abaikan": [[x0,y0,x1,y1]], "uji": 0/1}}"""
    L = json.load(open(os.path.join(dirs, "label.json"))); X = []
    for k, d in L.items():
        if bool(d.get("uji")) != (bagian == "uji"): continue
        im = cv2.resize(cv2.imread(os.path.join(dirs, d.get("file", k + ".jpg"))), (W, H), interpolation=cv2.INTER_AREA)
        ig = np.zeros((H, W), np.uint8)
        for x0, y0, x1, y1 in d.get("abaikan", []): ig[int(y0 / SY):int(y1 / SY) + 1, int(x0 / SX):int(x1 / SX) + 1] = 1
        X.append((k, im, [(np.array(c["q"], np.float32) / [SX, SY], int(c.get("depan", 1))) for c in d["clip"]], ig))
    return X


def contoh(X, r, cw=320, ch=224):
    """Satu potongan latihan acak beserta targetnya."""
    k, im, C, ig = X[r.integers(len(X))]
    if C and r.random() < .85: q = C[r.integers(len(C))][0]; c = q.mean(0); h = np.linalg.norm(q[0] - q[3])
    else: c = np.array([r.uniform(0, W), r.uniform(0, H)]); h = 40.
    s = np.exp(r.uniform(np.log(.6), np.log(1.7))); s = min(s, 190 / max(h, 1.)); a = np.radians(r.normal(0, 4)); f = -1. if r.random() < .5 else 1.
    R = s * np.array([[f * np.cos(a), -np.sin(a)], [f * np.sin(a), np.cos(a)]]); t = np.array([r.uniform(.12, .88) * cw, r.uniform(.12, .88) * ch]) - R @ c; M = np.c_[R, t]
    y = cv2.warpAffine(im, M, (cw, ch), flags=cv2.INTER_LINEAR if s > .8 else cv2.INTER_AREA, borderMode=cv2.BORDER_CONSTANT, borderValue=tuple(int(v) for v in r.integers(0, 255, 3)))
    g = cv2.warpAffine(ig, M, (cw, ch), flags=cv2.INTER_NEAREST, borderValue=0); g = cv2.dilate(g, np.ones((9, 9), np.uint8))[S // 2::S, S // 2::S]
    # warna: terang/gelap, kontras, warna mat (kadang diputar jauh supaya mat biru juga dikenali)
    hsv = cv2.cvtColor(y, cv2.COLOR_BGR2HSV).astype(np.float32); hsv[..., 0] = (hsv[..., 0] + (r.uniform(0, 180) if r.random() < .35 else r.normal(0, 5))) % 180
    hsv[..., 1] = np.clip(hsv[..., 1] * r.uniform(.5, 1.25), 0, 255); y = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR).astype(np.float32)
    y = 255 * (np.clip(y / 255, 0, 1) ** np.exp(r.normal(0, .25))) * r.uniform(.65, 1.3) + r.normal(0, 10)
    if r.random() < .3: n = int(r.integers(2, 8)); K = np.zeros((9, 9), np.float32); d = r.uniform(0, np.pi); cv2.line(K, *[tuple(int(round(4 + z * n / 2 * v)) for v in (np.cos(d), np.sin(d))) for z in (-1, 1)], 1); y = cv2.filter2D(y, -1, K / K.sum())   # kabur gerak
    if r.random() < .3: b = int(r.integers(2, 4)); y = cv2.resize(cv2.resize(y, (cw // b, ch // b), interpolation=cv2.INTER_AREA), (cw, ch), interpolation=cv2.INTER_LINEAR)
    y += r.normal(0, r.uniform(0, 7), y.shape); y = np.clip(y, 0, 255).astype(np.uint8)
    if r.random() < .4: y = cv2.imdecode(cv2.imencode(".jpg", y, [cv2.IMWRITE_JPEG_QUALITY, int(r.integers(25, 80))])[1], 1)
    gh, gw = ch // S, cw // S; T = np.zeros((2, gh, gw), np.float32); Q = np.zeros((8, gh, gw), np.float32); QW = np.zeros((gh, gw), np.float32); V = 1. - g.astype(np.float32)
    gy, gx = np.mgrid[0:gh, 0:gw]
    for q, dp in C:
        u = q @ M[:, :2].T + M[:, 2]
        if f < 0: u = u[[1, 0, 3, 2]]
        cc = u.mean(0); hh = max(np.linalg.norm(u[0] - u[3]), np.linalg.norm(u[1] - u[2])); i, j = int(cc[1] // S), int(cc[0] // S)
        if not (-hh < cc[0] < cw + hh and -hh < cc[1] < ch + hh): continue
        inside = np.mean((u[:, 0] > 0) & (u[:, 0] < cw) & (u[:, 1] > 0) & (u[:, 1] < ch))
        if not (0 <= i < gh and 0 <= j < gw) or inside < .5:                    # terpotong tepi: jangan dihitung benar maupun salah
            V[max(0, int((cc[1] - hh) // S)):max(0, int((cc[1] + hh) // S) + 1), max(0, int((cc[0] - hh) // S)):max(0, int((cc[0] + hh) // S) + 1)] = 0; continue
        sg = max(.6, .10 * hh / S); G = np.exp(-((gx + .5 - cc[0] / S) ** 2 + (gy + .5 - cc[1] / S) ** 2) / (2 * sg * sg)); G[i, j] = 1.
        V[max(0, i - 1):i + 2, max(0, j - 1):j + 2] = 1.; T[1 - dp] = np.maximum(T[1 - dp], G)
        for ii in range(max(0, i - 1), min(gh, i + 2)):
            for jj in range(max(0, j - 1), min(gw, j + 2)):
                w = (1. if (ii, jj) == (i, j) else .3) * 32 / max(hh, 12.)
                if w > QW[ii, jj]: QW[ii, jj] = w; Q[:, ii, jj] = ((u - [(jj + .5) * S, (ii + .5) * S]) / NORM).ravel()
    return y.transpose(2, 0, 1), T, Q, QW, V


def latih(data, keluar, menit=20., awal=None, bs=16):
    import torch, torch.nn.functional as Fn, threading, queue
    torch.manual_seed(0); X = muat(data, "latih"); net = buat_net().to(memory_format=torch.channels_last)
    if awal: net.load_state_dict(torch.load(awal))
    print(f"{len(X)} frame, {sum(len(x[2]) for x in X)} clip, {sum(p.numel() for p in net.parameters())/1e6:.2f} juta parameter", flush=True)
    opt = torch.optim.AdamW(net.parameters(), 1e-7, weight_decay=1e-3); qu = queue.Queue(6); stop = []
    def isi(seed):
        r = np.random.default_rng(seed)
        while not stop: qu.put([torch.from_numpy(np.stack(z)) for z in zip(*[contoh(X, r) for _ in range(bs)])])
    for s in (1, 2): threading.Thread(target=isi, args=(s,), daemon=True).start()
    t0 = time.time(); T = menit * 60; it = 0; av = np.zeros(2); lr0 = 2e-3 if not awal else 1e-3; ema = {k: v.clone() for k, v in net.state_dict().items()}
    while (f := (time.time() - t0) / T) < 1:
        for g in opt.param_groups: g["lr"] = lr0 * min(1, (it + 1) / 100) * (.5 + .5 * np.cos(np.pi * f)) + 1e-6
        x, t, q, qw, v = qu.get(); x = (x.float() / 255.).contiguous(memory_format=torch.channels_last); o = net(x); p = torch.sigmoid(o[:, :2]).clamp(1e-4, 1 - 1e-4); pos = (t > .999).float(); v = v[:, None]
        lh = -(v * (pos * (1 - p) ** 2 * p.log() + (1 - pos) * (1 - t) ** 4 * p ** 2 * (1 - p).log())).sum() / pos.sum().clamp(min=1); lq = ((o[:, 2:] - q).abs().sum(1) * qw).sum() / qw.sum().clamp(min=1)
        opt.zero_grad(); (lh + lq).backward(); torch.nn.utils.clip_grad_norm_(net.parameters(), 5.); opt.step(); av = .98 * av + .02 * np.array([lh.item(), lq.item()]); it += 1
        dec = min(.995, it / (it + 20.))
        with torch.no_grad():
            for k, z in net.state_dict().items(): ema[k].mul_(dec).add_(z, alpha=1 - dec) if z.is_floating_point() else ema[k].copy_(z)
        if it % 100 == 0: print(f"  langkah {it:5d} | {100*f:3.0f}% | rugi peta {av[0]:.3f} sudut {av[1]:.3f}", flush=True)
    stop.append(1); net.load_state_dict(ema); net.eval(); torch.save(net.state_dict(), keluar[:-5] + ".pt"); ekspor(net, keluar)


def ekspor(net, keluar):
    import torch, torch.onnx
    try: import onnx                        # noqa: F401
    except ImportError:                     # paket onnx hanya dipakai PyTorch untuk fungsi tambahan yang tidak ada di jaringan ini
        from torch.onnx._internal import onnx_proto_utils as u; u._add_onnxscript_fn = lambda b, c: b
    torch.onnx.export(net.to(memory_format=torch.contiguous_format), torch.zeros(1, 3, H, W), keluar, opset_version=11, input_names=["gambar"], output_names=["peta"], dynamo=False)
    print("tersimpan", keluar, f"{os.path.getsize(keluar)/1e6:.1f} MB")


def uji(data, onnx, thr=.35):
    D = Detektor(onnx, thr); L = json.load(open(os.path.join(data, "label.json"))); n = hit = fp = near = nearhit = 0; E, Fr, dt, arah = [], [], [], []
    for k, d in L.items():
        if not d.get("uji"): continue
        im = cv2.imread(os.path.join(data, d.get("file", k + ".jpg"))); t = time.perf_counter(); R = D(im); dt.append(time.perf_counter() - t); G = [np.array(c["q"]) for c in d["clip"]]; used = set(); Fr.append(k)
        for gi, g in sorted(enumerate(G), key=lambda z: -np.linalg.norm(z[1][0] - z[1][3])):
            h = np.linalg.norm(g[0] - g[3]); best = min(((np.linalg.norm(r["q"].mean(0) - g.mean(0)), i) for i, r in enumerate(R) if i not in used), default=(1e9, -1)); ok = best[0] < max(8, .3 * h); n += 1; hit += ok
            if gi == max(range(len(G)), key=lambda z: np.linalg.norm(G[z][0] - G[z][3])): near += 1; nearhit += ok
            if ok:
                used.add(best[1]); arah.append((R[best[1]]["depan"] > .5) == bool(d["clip"][gi].get("depan", 1)))
                if d["clip"][gi].get("depan", 1): E.append((h, np.linalg.norm(R[best[1]]["q"] - g, axis=1).mean() / h))
        ab = d.get("abaikan", []); fp += sum(not any(x0 - 6 <= r["q"][:, 0].mean() <= x1 + 6 and y0 - 6 <= r["q"][:, 1].mean() <= y1 + 6 for x0, y0, x1, y1 in ab) for i, r in enumerate(R) if i not in used)
    E = np.array(E); print(f"{len(Fr)} frame uji | clip ketemu {hit}/{n} = {100*hit/max(n,1):.1f}% | clip terbesar per frame {100*nearhit/max(near,1):.1f}% | kotak salah {fp/max(len(Fr),1):.3f} per frame | depan/samping benar {100*np.mean(arah):.1f}% | galat sudut median {100*np.median(E[:,1]):.1f}% dan p90 {100*np.percentile(E[:,1],90):.1f}% dari tinggi clip | {1e3*np.median(dt):.0f} ms per frame ({D.nama})")


if __name__ == "__main__":
    a = sys.argv[1:] or ["uji"]; data = os.environ.get("CLIP_DATA", os.path.join(DIR, "dataset")); keluar = os.environ.get("CLIP_ONNX", os.path.join(DIR, "clip.onnx")); pt = os.path.join(DIR, "clip.pt")
    if a[0] == "latih": latih(data, keluar, float(a[1]) if len(a) > 1 else 20., os.environ.get("CLIP_AWAL", pt if os.path.exists(pt) else None))      # lanjut dari hasil terakhir
    if a[0] in ("latih", "uji"): uji(data, keluar)
