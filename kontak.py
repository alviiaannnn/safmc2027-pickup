"""Kontak payload dengan bay (tampak atas, 2D): roda mendorong drone ke payload yang duduk di tatakannya. Hasilnya kontak.json, dipakai sim.py.

  py -3.11 kontak.py        hitung ulang semua tabel (sekitar 4 menit)

Desain drone berubah: ganti angka di DESAIN, jalankan berkas ini, `sim.py pasang v17`, lalu `sim.py uji`.

x = jarak dari dinding magnet ke depan, y = ke kiri dari titik bidik bay kiri (meter). Bay kanan adalah cerminannya. Clip dan tatakan diukur dari video dan STL.
Tatakan diam di lantai (di rekaman 23 Desember 2026, payload yang didorong bergeser kurang dari 1 cm), jadi yang bergeser dan menoleh adalah drone. Yang terbawa hanya payload dan clip.
Belum diukur: berat drone, tenaga motor roda, gesekan, dan tarikan magnet (N52 dari tim). Karena itu dihitung dua kali, "wajar" dan "lemah".
ponytail: payload dianggap pas di tatakannya, dan penopang depan drone tanpa gesekan. Dibandingkan dengan simulator pilot (3D): 8 dari 10 titik sama, bedanya di tepi daerah menempel.
"""
import json, os, sys
from multiprocessing import Pool
import numpy as np

# Semua mm, bay kiri. bay: tepi dalam sekat tengah dan panel samping dari garis tengah drone; dalam: mulut bay ke dinding magnet; magnet: tengah magnet dari garis tengah;
# tinggi: tengah magnet dari lantai; ukuran: magnet (lebar, tinggi, tebal); celah: muka clip ke magnet; batang: batang samping dari garis tengah, setengah tebalnya, dan ujungnya dari dinding magnet;
# dinding, kamera: jarak dari poros roda; roda: jarak antara tengah kedua ban; laju: kecepatan dibanding drone di rekaman = gigi motor / gigi roda x diameter ban / 30; bidik: letak clip yang dituju dari garis tengah
# hanya di drone 3 payload: batang_dalam: batang di sisi dalam bay (di drone lain di garis tengah); batang_z: tinggi sisi bawah batang penuntun dari lantai; naik: rangka dan kameranya lebih tinggi dari v17; tengah: ukuran bay tengahnya
# kamera, naik, dan laju tidak mengubah hitungan kontak: sesudah menggantinya cukup `sim.py pasang v17`
DESAIN = dict(
    v17=dict(bay=(1.2, 96.), dalam=92.7, magnet=53.45, tinggi=72.35, ukuran=(20, 10, 10), celah=4.3, batang=(98.5, 3.5, 198.), dinding=21.8, kamera=122., roda=182., laju=20/24*35/30, bidik=48.6),        # Fusion "SAFMC 2027" versi 18, 24 Desember 2026: v17 dengan gigi roda 20:24
    rekaman=dict(bay=(1.5, 97.), dalam=92.1, magnet=49.25, tinggi=78., ukuran=(20, 10, 10), celah=4., batang=(98.5, 3.5, 198.), dinding=20.4, kamera=120., roda=232., laju=1., bidik=49.25),              # STL di folder Meknisme 2027, drone di rekaman 23 Desember 2026
    tiga=dict(bay=(51.5, 151.5), dalam=92.7, magnet=104., tinggi=72., ukuran=(20, 10, 10), celah=2.7, batang=(153., 1.5, 157.7), batang_dalam=51.4, batang_z=86.2, dinding=21.8, kamera=122., naik=12.6, roda=182., laju=20/24*35/30, bidik=101.5, tengah="tiga_tengah"))       # pickup-safmc-2027-tiga-payload.step. Belum ada di STEP, jadi dianggap sama dengan v17: gigi roda, dan letak maju-mundur kamera
DESAIN["tiga_tengah"] = {**DESAIN["tiga"], "bay": (-47.5, 47.5), "magnet": 0., "bidik": 0., "batang": (51.4, 1.5, 157.7), "batang_dalam": -51.4}; del DESAIN["tiga_tengah"]["tengah"]
SISTEM = {2: "v17", 3: "tiga"}                                  # banyaknya payload yang dibawa -> desain yang dipakai saat diganti dari halaman web atau simulator
KONDISI = dict(wajar=dict(dorong=2.5, gesek=.3, magnet=1.), lemah=dict(dorong=1.5, gesek=.45, magnet=.5))                      # gaya tiap roda saat macet (N, motor N20), gesekan bay ke payload, pengali tarikan magnet
BERAT, INERSIA, TITIK, TAPAK = 1.3, .0085, .0212, 3.8           # drone: kg, kg m2, titik berat di depan dinding magnet (m), beban tiap roda (N)

u0 = 4e-7*np.pi; Ms = 1.6e6; T = .45e-3
def B(x, y, z, a, b, c, Br):
    def sh(X):
        o = [0,0,0]
        for i, yy in ((1,y+a/2),(-1,y-a/2)):
            for j, zz in ((1,z+b/2),(-1,z-b/2)): r = np.sqrt(X*X+yy*yy+zz*zz); o[0] = o[0]+i*j*np.arctan2(yy*zz,X*r); o[1] = o[1]-i*j*np.log(zz+r+1e-12); o[2] = o[2]-i*j*np.log(yy+r+1e-12)
        return o
    return [Br/(4*np.pi)*(m-n) for m, n in zip(sh(x), sh(x+c))]
circ = lambda r, a0, a1, n: [(.074+r*np.cos(t), r*np.sin(t)) for t in np.linspace(a0, a1, n)]
kotak = lambda x0, x1, y: [(x0,-y),(x1,-y),(x1,y),(x0,y)]
def bola(r, *depan): return dict(P=[*depan]+circ(r,-np.pi/2,np.pi/2,11)+[(x,-y) for x, y in depan[::-1]], A=circ(.037,-np.pi,np.pi,17)[:-1], m=.062, clip=(.051,.102))
# garis luar dilihat dari atas, relatif pusat clip, x ke belakang. P: tatakan dan payload, yang kena panel bay. A: setinggi batang penuntun (71 mm). m: payload dan clip tanpa tatakan, kg. clip: tinggi sisi bawah dan atas dari lantai
PAY = dict(kubus=dict(P=kotak(.025,.089,.032), A=kotak(.026,.087,.029), m=.05, clip=(.030,.081)), beanbag=dict(P=kotak(.012,.118,.0185), A=kotak(.012,.116,.0155), m=.105, clip=(.042,.092)),
    bola=bola(.0455, (.029,-.0395), (.034,-.0443), (.044,-.0455)),                # dinding samping tatakan dipotong di tinggi 34 mm: lebar 91 mm
    bola_asli=bola(.0472, (.029,-.033), (.034,-.040), (.044,-.0454)))             # tatakan sekarang, 94,4 mm, hanya 0,4 mm lebih sempit daripada bay
def table(mag, zr, celah):
    g = np.linspace(0, .06, 121); y = np.linspace(-.05, .05, 101); z = np.linspace(*zr, 31); G, Y, Z = np.meshgrid(g+celah, y, z, indexing="ij"); bx, by, bz = B(G, Y, Z, *mag, 1.45); bt = np.hypot(by, bz)
    U = -T*np.mean(bx**2/(2*u0)+Ms*np.minimum(bt,1.), axis=2)*(zr[1]-zr[0]); return -np.gradient(U, g, axis=0), -np.gradient(U, y, axis=1)     # gaya per meter lebar
def poli(P): P = np.array(P); E = np.roll(P,-1,0)-P; L = np.linalg.norm(E,axis=1); N = np.c_[E[:,1],-E[:,0]]/L[:,None]; return P, E, L, N        # sudut, sisi, panjang, normal keluar (urut berlawanan jarum jam)
def run(ds, pay, kond, e, th, stik=1., laju=.28, L0=.12, lebih=.6, dt=5e-4, k=2e4, cd=40.):
    """Clip mulai L0 di depan dinding magnet, meleset e dan miring th terhadap bay. Drone maju lurus dengan stik penuh sampai `lebih` detik sesudah seharusnya mentok. -> (menempel, letak clip terhadap bay: x, y, sudut)."""
    q, D = PAY[pay], DESAIN[ds]; n = len(e); mu, m_ = kond["gesek"], [v/1e3 for v in D["ukuran"]]; b, LB = D["bidik"]/1e3, D["dalam"]/1e3; y0, y1 = (v/1e3-b for v in D["bay"]); st, hs, LS = (v/1e3 for v in D["batang"]); ym = D["magnet"]/1e3-b; FX, FY = table(m_, [v-D["tinggi"]/1e3 for v in q["clip"]], D["celah"]/1e3)
    atas = D.get("batang_z", 71.) > 80; bd = D.get("batang_dalam", 0.)/1e3      # batang yang tinggi lewat di atas kubus, dan hanya mengenai puncak bola
    PP, PA = poli(q["P"]), poli(circ(.02, -np.pi, np.pi, 17)[:-1] if atas and pay.startswith("bola") else q["A"]); face = np.c_[np.zeros(9), np.linspace(-.0105,.0105,9)]; cg = np.array([TITIK,-b]); roda = [np.array([-D["dinding"]/1e3, s*D["roda"]/2e3-b]) for s in (1,-1)]
    sisi = [(PP, 0., LB-.0015, y0, y1), (PA, LB, LS-hs, bd+hs-b, st-hs-b)][:1 if atas and pay == "kubus" else 2]; ujung = [(PP, np.array([[LB-.0015,y0-.0015],[LB-.0015,y1+.0015]]), .0015), (PA, np.array([[LS-hs,bd-b],[LS-hs,st-b]]), hs)][:len(sisi)]                  # panel bay, lalu batang penuntun
    X = np.c_[np.full(n,L0), e].astype(float); a = th.astype(float).copy(); u = np.c_[np.full(n,laju*stik), np.zeros(n)]; w = np.zeros(n)                       # X, a: clip dilihat dari bay. u, w: kecepatan titik berat drone di kerangkanya sendiri
    for i in range(int((L0/laju/stik+lebih)/dt)):
        c, s = np.cos(a), np.sin(a); F = np.zeros((n,2)); M = np.zeros(n)
        R = lambda p: X[:,None]+np.stack([c[:,None]*p[:,0]-s[:,None]*p[:,1], s[:,None]*p[:,0]+c[:,None]*p[:,1]], 2)
        def add(Y, f):                                           # f: gaya pada payload di titik Y; drone mendapat kebalikannya
            nonlocal F, M; F = F-f.sum(1); d = Y-cg; M = M-(d[...,0]*f[...,1]-d[...,1]*f[...,0]).sum(1)
        def con(Y, pen, nr):                                     # pegas + redam + gesek Coulomb
            d = Y-cg; vv = -(u[:,None]+np.stack([-w[:,None]*d[...,1], w[:,None]*d[...,0]],2)); vn = (vv*nr).sum(2); f = np.where(pen > 0, np.maximum(k*pen-cd*vn,0), 0); t = np.stack([-nr[...,1], nr[...,0]],2); vt = (vv*t).sum(2); add(Y, f[...,None]*nr-(mu*f*vt/(np.abs(vt)+.004))[...,None]*t)
        Y = R(np.vstack([PP[0], face[[0,-1]]])); con(Y, -Y[...,0], np.broadcast_to([1.,0.], Y.shape))                 # dinding magnet
        for (P,_,_,_), x0, x1, a0, a1 in sisi:                   # sisi dalam panel dan batang
            Y = R(P); y = Y[...,1]; kiri = y > (a0+a1)/2; pen = np.where(kiri, y-a1, a0-y); nr = np.zeros_like(Y); nr[...,1] = np.where(kiri,-1.,1.); con(Y, np.where((Y[...,0] > x0) & (Y[...,0] < x1) & (pen < .012), pen, 0), nr)
        for (P,E,L,N), end, r0 in ujung:                         # ujung panel dan batang (lingkaran) terhadap garis luar payload
            d = end[None]-X[:,None]; loc = np.stack([c[:,None]*d[...,0]+s[:,None]*d[...,1], -s[:,None]*d[...,0]+c[:,None]*d[...,1]],2); sd = np.einsum("nkj,ej->nke", loc, N)-(P*N).sum(1); j = sd.argmax(2); best = np.take_along_axis(sd, j[...,None], 2)[...,0]; nl = N[j]
            tt = np.clip(((loc-P[j])*E[j]).sum(2)/L[j]**2, 0, 1); cl = P[j]+tt[...,None]*E[j]; dv = loc-cl; dist = np.linalg.norm(dv,axis=2); out = best > 0; nl = np.where(out[...,None], dv/np.maximum(dist,1e-9)[...,None], nl); g = np.where(out, dist, best)
            nw = -np.stack([c[:,None]*nl[...,0]-s[:,None]*nl[...,1], s[:,None]*nl[...,0]+c[:,None]*nl[...,1]],2); con(X[:,None]+np.stack([c[:,None]*cl[...,0]-s[:,None]*cl[...,1], s[:,None]*cl[...,0]+c[:,None]*cl[...,1]],2), r0-g, nw)
        Y = R(face); gi = np.clip(Y[...,0]/.0005,0,119.99); yi = np.clip((Y[...,1]-ym+.05)/.001,0,99.99); g0, i0 = gi.astype(int), yi.astype(int); fg, fy = gi-g0, yi-i0
        bl = lambda Q: (Q[g0,i0]*(1-fg)*(1-fy)+Q[g0+1,i0]*fg*(1-fy)+Q[g0,i0+1]*(1-fg)*fy+Q[g0+1,i0+1]*fg*fy)*(Y[...,0] < .0595)*kond["magnet"]*.021/9; tarik = np.stack([bl(FX), bl(FY)],2); add(Y, tarik)
        for p in roda:                                           # tenaga motor terbatas, dan ban hanya bergeser ke samping bila gesekannya kalah
            d = p-cg; fx = kond["dorong"]*(stik-(u[:,0]-w*d[1])/laju); vy = u[:,1]+w*d[0]; fy = -.8*TAPAK*vy/(np.abs(vy)+.01); h = np.minimum(1, .8*TAPAK/np.maximum(np.hypot(fx,fy),1e-9)); F = F+np.stack([fx*h,fy*h],1); M = M+(d[0]*fy-d[1]*fx)*h
        u = u+dt*(F/BERAT+np.stack([w*u[:,1],-w*u[:,0]],1)); w = w+dt*M/INERSIA; X = X-dt*(u+np.stack([w*(cg[1]-X[:,1]), -w*(cg[0]-X[:,0])],1)); a = a-dt*w
    return -tarik[...,0].sum(1) > q["m"]*9.81, X[:,0], X[:,1], np.degrees(a)      # menempel: tarikan magnet 2x gesekan payload di tatakannya (0,5 x berat)
ES, TS = np.arange(-25, 25.1, 2.5), np.arange(-40, 40.1, 5)          # baris: meleset mm; kolom: sudut derajat


def satu(a):
    ds, pay, k = a; E, A = np.meshgrid(ES, TS, indexing="ij"); ok, x, y, d = run(ds, pay, KONDISI[k], E.ravel() * 1e-3, np.radians(A.ravel())); r = lambda v, n=0: np.round(v, n).reshape(E.shape).astype(int if n == 0 else float).tolist()
    return ds, pay, k, dict(ikut=r(ok * 1), dx=r(x * 1e3), dy=r(y * 1e3, 1), da=r(d))


def rentang(v, X, i):                                            # sejauh mana masih menempel tanpa putus dari tengah
    a = b = i
    while a > 0 and v[a - 1]: a -= 1
    while b < len(v) - 1 and v[b + 1]: b += 1
    return f"{X[a]:+.1f} s/d {X[b]:+.1f}"


if __name__ == "__main__":
    H = {}
    with Pool(int(sys.argv[1]) if len(sys.argv) > 1 else None) as P:
        for ds, pay, k, t in P.imap_unordered(satu, [(d, p, k) for d in DESAIN for p in PAY for k in KONDISI]): H.setdefault(ds, {}).setdefault(pay, {})[k] = t
    for ds in DESAIN:
        for pay in PAY:
            n = np.array([t["ikut"] for t in H[ds][pay].values()]).all(0); assert n[10, 8] and not n.all(), "payload yang tepat di titik bidik harus menempel, yang di pojok peta tidak"
            print(f"{ds:11s} {pay:9s}: menempel di semua kondisi untuk {100*n.mean():.0f}% peta; bila lurus {rentang(n[:, 8], ES, 10)} mm, bila tepat {rentang(n[10], TS, 8)} derajat")
    json.dump({"ukuran": DESAIN, **H}, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "kontak.json"), "w"), separators=(",", ":"))
