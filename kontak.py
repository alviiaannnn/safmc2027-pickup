"""Kontak payload dengan bay (tampak atas, 2D): payload didorong masuk, lalu drone mundur. Hasilnya kontak.json, dipakai sim.py.

  py -3.11 kontak.py        hitung ulang semua tabel (sekitar 3 menit)

Desain drone berubah: ganti angka di DESAIN, jalankan berkas ini, `sim.py pasang v17`, lalu `sim.py uji`.

x = jarak dari dinding magnet ke depan, y = ke kiri dari titik bidik bay kiri (meter). Bay kanan adalah cerminannya. Clip dan alas payload diukur dari video.
Asumsi yang belum diukur: jenis magnet (N35), massa payload + tatakan, gesekan karpet 0,4-0,7. Ubah angka DESAIN dan PAY bila sudah ditimbang.
ponytail: batang penuntun di depan bay tidak dihitung. Dicek terpisah: batas bola dengan batang justru lebih longgar (+-15 mm), jadi tabel ini sisi amannya.
"""
import json, os, sys
from multiprocessing import Pool
import numpy as np

# Semua mm, bay kiri. bay: tepi dalam sekat tengah dan panel samping dari garis tengah drone; dalam: mulut bay ke dinding magnet; magnet: tengah magnet dari garis tengah;
# tinggi: tengah magnet dari lantai; ukuran: magnet terlemah dan terkuat yang muat (lebar, tinggi, tebal); celah: muka clip ke magnet; dinding, kamera: jarak dari poros roda;
# roda: jarak antara tengah kedua ban; laju: kecepatan dibanding drone di rekaman = gigi motor / gigi roda x diameter ban / 30; bidik: letak clip yang dituju dari garis tengah
# dinding, kamera, roda, dan laju tidak mengubah hitungan kontak: sesudah menggantinya cukup `sim.py pasang v17`
DESAIN = dict(
    v17=dict(bay=(1.2, 96.), dalam=92.7, magnet=53.45, tinggi=72.35, ukuran=((20, 10, 3), (20, 10, 10)), celah=4.3, dinding=21.8, kamera=122., roda=182., laju=20/24*35/30, bidik=48.6),        # Fusion "SAFMC 2027" versi 18, 24 Desember 2026: v17 dengan gigi roda 20:24
    rekaman=dict(bay=(1.5, 97.), dalam=92.1, magnet=49.25, tinggi=78., ukuran=((20, 10, 3), (20, 20, 10)), celah=4., dinding=20.4, kamera=120., roda=232., laju=1., bidik=49.25))             # STL di folder Meknisme 2027, drone di rekaman 23 Desember 2026

u0 = 4e-7*np.pi; Ms = 1.6e6; T = .45e-3
def B(x, y, z, a, b, c, Br):
    def sh(X):
        o = [0,0,0]
        for i, yy in ((1,y+a/2),(-1,y-a/2)):
            for j, zz in ((1,z+b/2),(-1,z-b/2)): r = np.sqrt(X*X+yy*yy+zz*zz); o[0] = o[0]+i*j*np.arctan2(yy*zz,X*r); o[1] = o[1]-i*j*np.log(zz+r+1e-12); o[2] = o[2]-i*j*np.log(yy+r+1e-12)
        return o
    return [Br/(4*np.pi)*(m-n) for m, n in zip(sh(x), sh(x+c))]
def circ(r, a0, a1, n, cx=0): a = np.linspace(a0, a1, n); return [(cx+r*np.cos(t), r*np.sin(t)) for t in a]
# garis luar di atas 13 mm (yang bisa kena panel), relatif pusat clip; x ke belakang. massa kg, tinggi sisi bawah dan atas clip dari lantai
front = [(.029,-.033),(.034,-.040),(.044,-.0454),(.064,-.0472)]
PAY = {"kubus":dict(P=[(.025,-.032),(.088,-.032),(.088,.032),(.025,.032)], m=.075, clip=(.030,.081), base=[(.025,-.032),(.088,-.032),(.088,.032),(.025,.032)]),
 "bola":dict(P=front+[(x,y) for x,y in circ(.0472,-np.pi/2,np.pi/2,9,.074)]+[(x,-y) for x,y in front[::-1]], m=.107, clip=(.051,.102), base=[(.03,-.045),(.119,-.045),(.119,.045),(.03,.045)]),
 "beanbag":dict(P=[(.006,-.0185),(.12,-.0185),(.12,.0185),(.006,.0185)], m=.155, clip=(.042,.092), base=[(.002,-.0185),(.11,-.0185),(.11,.0185),(.002,.0185)])}
def table(mag, zr, celah):
    g = np.linspace(0, .06, 121); y = np.linspace(-.05, .05, 101); z = np.linspace(*zr, 31); G, Y, Z = np.meshgrid(g+celah, y, z, indexing="ij"); bx, by, bz = B(G, Y, Z, *mag, 1.2); bt = np.hypot(by, bz)
    U = -T*np.mean(bx**2/(2*u0)+Ms*np.minimum(bt,1.), axis=2)*(zr[1]-zr[0]); return -np.gradient(U, g, axis=0), -np.gradient(U, y, axis=1)     # gaya per meter lebar
def run(ds, pay, mag, e, th, mu_mat=.5, mu_c=.3, v=.15, L0=.12, push=.17, back=.07, dt=5e-4, offc=0.):
    q = PAY[pay]; P = np.array(q["P"]); Bs = np.array(q["base"]); W = q["m"]*9.81; n = len(e); D = DESAIN[ds]; HB, LB = (D["bay"][1]-D["bay"][0])/2e3, D["dalam"]/1e3; yb, ym = (sum(D["bay"])/2-D["bidik"])/1e3, (D["magnet"]-D["bidik"])/1e3; FX, FY = table([v/1e3 for v in D["ukuran"][mag]], [v-D["tinggi"]/1e3 for v in q["clip"]], D["celah"]/1e3); P = P+[0,offc]; Bs = Bs+[0,offc]
    cen = P.mean(0); I = q["m"]*((P-cen)**2).sum(1).mean(); face = np.c_[np.zeros(9), np.linspace(-.0105,.0105,9)]; V = np.vstack([P, face[[0,-1]]]); nV = len(V)
    A_ = P; E = np.roll(P,-1,0)-P; Ln = np.linalg.norm(E,axis=1); No = np.c_[E[:,1],-E[:,0]]/Ln[:,None]                      # normal keluar poligon cembung (urut CCW)
    if ((P-cen)*No).sum(1).mean() < 0: No = -No
    X = np.c_[np.full(n,L0), e].astype(float); a = th.astype(float).copy(); u = np.zeros((n,2)); w = np.zeros(n); k, cd = 4000., 6.; end = np.array([[LB-.0015, yb+HB+.0015],[LB-.0015, yb-HB-.0015]])
    N1 = int(push/v/dt); N2 = int(back/v/dt); stick = None
    for i in range(N1+N2):
        vm = np.array([-v if i < N1 else v, 0.]); c, s = np.cos(a), np.sin(a); F = np.zeros((n,2)); M = np.zeros(n); rc = np.c_[c*cen[0]-s*cen[1], s*cen[0]+c*cen[1]]
        def R(p): return np.stack([c[:,None]*p[:,0]-s[:,None]*p[:,1], s[:,None]*p[:,0]+c[:,None]*p[:,1]], 2)           # relatif pusat clip
        def add(r, f):
            nonlocal F, M; F = F+f.sum(1); d = r-rc[:,None]; M = M+(d[...,0]*f[...,1]-d[...,1]*f[...,0]).sum(1)
        def vel(r): d = r-rc[:,None]; return u[:,None]+np.stack([-w[:,None]*d[...,1], w[:,None]*d[...,0]],2)
        def con(r, pen, nr):                                                                                     # pegas + redam + gesek Coulomb
            vv = vel(r); vn = (vv*nr).sum(2); f = np.where(pen > 0, np.maximum(k*pen-cd*vn,0), 0); t = np.stack([-nr[...,1], nr[...,0]],2); vt = (vv*t).sum(2); add(r, f[...,None]*nr-(mu_c*f*vt/(np.abs(vt)+.004))[...,None]*t)
        r = R(V); Y = X[:,None]+r
        con(r, -Y[...,0], np.broadcast_to([1.,0.], r.shape))                                                      # dinding magnet
        yy = Y[...,1]-yb; ins = (Y[...,0] < LB-.0015) & (np.abs(yy) < HB+.012); nr = np.zeros_like(r); nr[...,1] = -np.sign(yy); con(r, np.where(ins, np.abs(yy)-HB, 0), nr)   # sisi dalam panel
        d = end[None]-X[:,None]; loc = np.stack([c[:,None]*d[...,0]+s[:,None]*d[...,1], -s[:,None]*d[...,0]+c[:,None]*d[...,1]],2)  # ujung panel (lingkaran r=1.5 mm) thd poligon
        sd = np.einsum("nkj,ej->nke", loc, No)-(A_*No).sum(1); j = sd.argmax(2); best = np.take_along_axis(sd, j[...,None], 2)[...,0]; nl = No[j]
        tt = np.clip(((loc-A_[j])*E[j]).sum(2)/Ln[j]**2, 0, 1); cl = A_[j]+tt[...,None]*E[j]; dv = loc-cl; dist = np.linalg.norm(dv,axis=2); out = best > 0; nl = np.where(out[...,None], dv/np.maximum(dist,1e-9)[...,None], nl); g = np.where(out, dist, best)
        rr = np.stack([c[:,None]*cl[...,0]-s[:,None]*cl[...,1], s[:,None]*cl[...,0]+c[:,None]*cl[...,1]],2); nw = -np.stack([c[:,None]*nl[...,0]-s[:,None]*nl[...,1], s[:,None]*nl[...,0]+c[:,None]*nl[...,1]],2); con(rr, .0015-g, nw)
        r = R(face); Y = X[:,None]+r; gi = np.clip(Y[...,0]/.0005,0,119.99); yi = np.clip((Y[...,1]-ym+.05)/.001,0,99.99); g0, y0 = gi.astype(int), yi.astype(int); fg, fy = gi-g0, yi-y0
        bl = lambda Q: (Q[g0,y0]*(1-fg)*(1-fy)+Q[g0+1,y0]*fg*(1-fy)+Q[g0,y0+1]*(1-fg)*fy+Q[g0+1,y0+1]*fg*fy)*.021/9; far = Y[...,0] < .0595; add(r, np.stack([bl(FX)*far, bl(FY)*far],2))    # magnet
        r = R(Bs); vr = vel(r)-vm; add(r, -mu_mat*W/len(Bs)*vr/(np.linalg.norm(vr,axis=2,keepdims=True)+.004))                       # gesek karpet
        u = u+dt*F/q["m"]; w = w+dt*M/I; w = np.clip(w,-40,40); u = np.clip(u,-1,1); a = a+dt*w; X = X+dt*(u-np.stack([-w*rc[:,1], w*rc[:,0]],1))
        if i == N1-1: stick = (X[:,0].copy(), X[:,1].copy(), np.degrees(a))
    return X[:,0] < .006, stick
ES, TS = np.arange(-25, 25.1, 2.5), np.arange(-40, 40.1, 5)          # baris: meleset mm; kolom: sudut derajat


def satu(a):
    ds, pay, mag, mu = a; E, A = np.meshgrid(ES, TS, indexing="ij"); ok, (x, y, d) = run(ds, pay, mag, E.ravel() * 1e-3, np.radians(A.ravel()), mu_mat=mu); r = lambda v, n=0: np.round(v, n).reshape(E.shape).astype(int if n == 0 else float).tolist()
    return ds, pay, f"{('kecil', 'besar')[mag]} {mu}", dict(ikut=r(ok * 1), dx=r(x * 1e3), dy=r(y * 1e3, 1), da=r(d))


def rentang(v, X, i):                                            # sejauh mana masih menempel tanpa putus dari tengah
    a = b = i
    while a > 0 and v[a - 1]: a -= 1
    while b < len(v) - 1 and v[b + 1]: b += 1
    return f"{X[a]:+.1f} s/d {X[b]:+.1f}"


if __name__ == "__main__":
    H = {}
    with Pool(int(sys.argv[1]) if len(sys.argv) > 1 else None) as P:
        for ds, pay, k, t in P.imap_unordered(satu, [(d, p, m, u) for d in DESAIN for p in PAY for m in (0, 1) for u in (.4, .7)]): H.setdefault(ds, {}).setdefault(pay, {})[k] = t
    for ds in DESAIN:
        for pay in PAY:
            n = np.array([t["ikut"] for t in H[ds][pay].values()]).all(0); assert n[10, 8] and not n.all(), "payload yang tepat di titik bidik harus menempel, yang di pojok peta tidak"
            print(f"{ds:8s} {pay:8s}: menempel di semua kondisi untuk {100*n.mean():.0f}% peta; bila lurus {rentang(n[:, 8], ES, 10)} mm, bila tepat {rentang(n[10], TS, 8)} derajat")
    json.dump({"ukuran": DESAIN, **H}, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "kontak.json"), "w"), separators=(",", ":"))
