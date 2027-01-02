# Pickup payload semi-otonom, SAFMC 2027

Drone mendarat di mat, lalu rodanya dikemudikan program sampai clip payload menempel di magnet. Di awal ronda tim mengisi kombinasi meja saji, dan program menyusun misinya sendiri. Sejak itu, di tiap zona pickup pilot cukup menekan trainer: dua payload yang diminta misi diambil berturut-turut, atau tiga di drone 3 payload. Kalau tempatnya salah, drone diam dan peringatannya muncul. Pilot tetap memegang kendali dan bisa mengambil alih kapan saja.

[![Video tutorial](docs/sampul.jpg)](https://github.com/alviiaannnn/safmc2027-pickup/raw/main/docs/tutorial.mp4)

**Video tutorial, 2,5 menit:** [unduh](https://github.com/alviiaannnn/safmc2027-pickup/raw/main/docs/tutorial.mp4), atau buka `docs/tutorial.mp4` di folder ini. Video dibuat sebelum ada trainer dan misi otomatis, dan geraknya masih lebih lambat daripada sekarang · **Setup lengkap dari drone ke sistem:** [docs/SETUP.md](docs/SETUP.md) · **Catatan teknis dan hasil uji:** [docs/TEKNIS.md](docs/TEKNIS.md) · **Latihan terbang dan pickup manual:** [simulator pilot](https://github.com/alviiaannnn/safmc2027-simulator)

> **Status:** lulus di simulasi, di rekaman kamera drone, dan di Jetson. **Belum pernah dicoba di drone asli.** Uji pertama selalu dengan **baling-baling dilepas**.

## Mau dipakai untuk apa?

| Untuk | Yang dibuka |
|---|---|
| **Latihan di simulator 3D**, payload diambil program ini | `MULAI-SIMULATOR.bat` di folder [simulator pilot](https://github.com/alviiaannnn/safmc2027-simulator#b-simulator--pickup-otonom). Ikuti langkah pasang di sana; yang di bawah ini tidak perlu |
| **Drone asli** | `jalankan.bat` di folder ini. Pasang dengan langkah di bawah, lalu [docs/SETUP.md](docs/SETUP.md) |

Programnya sama, setelannya terpisah: latihan tidak pernah mengubah `config.json` milik drone asli.

## Pasang di laptop Windows

Cukup sekali per laptop, sekitar 5 menit; lebih lama bila internetnya lambat (unduhannya 60 MB). Butuh Windows 10 atau 11 64-bit.

1. Klik tombol hijau **Code → Download ZIP** di halaman ini, lalu ekstrak.
2. Klik dua kali **`pasang.bat`**. Python dan semua paketnya dipasang sendiri. Bila Windows bertanya, pilih *More info → Run anyway*.
3. Klik dua kali **`jalankan.bat`**, lalu pilih nomor di menu.

| Menu | Gunanya |
|---|---|
| 1 Simulasi | Mencoba semuanya tanpa alat. **Mulai dari sini** |
| 2 Misi di komputer ini | Hawkeye Box dan ESP32 dicolok ke laptop |
| 3 Misi di Jetson | Hawkeye Box dan ESP32 dicolok ke Jetson, laptop hanya menampilkan halaman |
| 4 Kirim program ke Jetson | Sesudah memasang atau memperbarui |
| 5 Unggah program ESP32 | Sekali per papan, tidak perlu Arduino IDE |
| 6 Ganti ukuran drone | Drone 2 payload (baru atau lama), atau drone 3 payload |
| 7 Periksa pemasangan | Mengecek program dan kecepatan laptop |
| 8 Simulator pilot | Terbang di simulator 3D, lalu program ini yang mengambil payload di sana. [Caranya](#latihan-bersama-simulator-pilot) |

Laptop untuk misi: minimal setara Intel Core i3 generasi 11 dengan RAM 8 GB, dan program lain ditutup. Menu 7 memberi tahu bila laptopnya terlalu lambat. Simulasi jalan di laptop apa pun.

### Memperbarui dari versi sebelumnya

1. Unduh ZIP-nya lagi dan ekstrak ke **folder baru**, lalu klik dua kali `pasang.bat`.
2. Jangan menyalin `config.json` yang lama. Folder `suara/` (contoh suara pilot) boleh disalin.
3. Bila memakai Jetson, pilih menu 4. Angka pengemudi di Jetson ikut diperbarui.
4. Kalibrasi roda dan bay sekali lagi. Program yang baru juga mengukur seberapa menyerong drone dan seberapa cepat rodanya menyusul perintah, jadi hasil kalibrasi lama tidak cukup.

## Memakainya

1. Pilih menu 1. Halaman web terbuka sendiri.
2. **Tekan T**, atau tombol **T: ambil**. Drone mengambil dua payload yang diminta misi berturut-turut, dan mencari jalurnya sendiri. Yang terbawa hanya payload dan clip-nya; tatakannya tetap di mat.
3. Klik **Bay kiri** dan **Bay kanan** supaya kembali "kosong". Artinya payload sudah dijatuhkan, jadi misinya maju ke tahap berikutnya. Di simulasi ini drone lalu berpindah sendiri ke tempat payload berikutnya.
4. Ingin satu payload saja? **Klik kotaknya**, atau tekan nomornya.
5. **Batal** kapan saja: tekan T lagi, Esc, Spasi, atau tombol Batal.

### Misi ronda

Semuanya ada di panel samping halaman web, tombol **Misi**.

1. **Isi kombinasi meja saji** begitu diumumkan di awal ronda: tekan **Merah** atau **Hijau** enam kali, atau ketik M dan H. Meja yang salah ditekan untuk diganti.
2. **Misinya tersusun sendiri.** Dua meja dikerjakan bersamaan, yang sewarna dulu. Kombinasi M H M M H H menjadi MM, lalu HH, lalu MH.
3. **Tiap pasangan punya empat tahap:** ambil beanbag, jatuhkan, ambil lanjutannya, lalu taruh di meja saji. Tahapnya maju sendiri. Sesudah satu pasangan selesai, pasangan berikutnya dimulai, sampai keenam meja terisi.

| Pasangan | Diambil pertama | Sesudah dijatuhkan |
|---|---|---|
| MM | 2 beanbag merah | 2 kubus |
| HH | 2 beanbag hijau | 2 bola |
| MH | beanbag merah di bay kanan, hijau di bay kiri | bay kanan yang kosong: kubus. Bay kiri yang kosong: bola |

**Drone 3 payload.** Programnya punya sistem untuk drone 2 payload dan 3 payload. Di simulator pilot ia mengikuti drone yang dipilih di halaman Drone. Di drone asli, pilih di panel Misi, bagian **Mekanisme di drone**, lalu kalibrasi bay-nya. Tiga meja dikerjakan sekaligus: tiga yang sewarna dulu, lalu sisanya yang campur. M H M H H H menjadi HHH, lalu MMH. Kalau campur, merah ke bay kanan, hijau ke bay kiri, sisanya ke bay tengah. Perintah suara belum mengenal bay tengah.

**Merah lalu kubus, hijau lalu bola** itu menurut buku aturan 2027 v2.1 halaman 10 dan 12. Kalau panitia membaliknya, ganti **Lanjutan tiap beanbag** di panel yang sama. Bay untuk pasangan merah dan hijau juga bisa ditukar di situ.

**Kalau salah tempat.** Kamera mengenali beanbag, bola, dan kubus dari bentuknya. Kalau yang terlihat bukan yang diminta misi, peringatan merah muncul di atas video, dan T tidak menjalankan drone. Tekan T sekali lagi dalam 8 detik kalau tetap mau diambil.

**Kapan payload dianggap sudah dijatuhkan.** Kamera tidak bisa melihat isi bay, jadi program mengetahuinya dari salah satu ini:

- **Radio tersambung USB ke laptop** (paling pasti). Begitu sakelar magnet digeser, bay itu dicatat kosong. [Caranya](docs/SETUP.md#radio-ke-laptop-lewat-usb).
- **Operator** menekan tombol bay di halaman web.
- **Tanpa keduanya, dari tempat mendaratnya.** Mendarat di tempat bola berarti beanbag hijau sudah dijatuhkan, dan seterusnya. Kalau keliru, tekan tahap yang benar di panel.

Payload yang belum terlihat dicari dengan berputar di tempat. Bila tetap tidak ada, payload itu dilewati.

### Lewat suara

Di Chrome atau Edge, klik "Mikrofon", lalu ucapkan "kanan merah kiri hijau". Artinya beanbag merah diambil dulu ke bay kanan, lalu yang hijau ke bay kiri. Yang diucapkan selalu diikuti, walaupun berbeda dari misinya. Suara pilot harus direkam dulu: "Kalibrasi dan suara" → "Rekam contoh suara". Suara orang lain ditolak.

## Latihan bersama simulator pilot

Pilot terbang di [simulator pilot](https://github.com/alviiaannnn/safmc2027-simulator). Program ini melihat gambar FPV-nya dan mengemudikan rodanya, sama seperti di drone asli. Drone, ESP32, dan Hawkeye Box tidak dipakai. Pilot memakai radio lewat USB atau keyboard.

1. Pasang simulator dan program ini bersebelahan, [langkahnya di sini](https://github.com/alviiaannnn/safmc2027-simulator#b-simulator--pickup-otonom).
2. Klik dua kali `MULAI-SIMULATOR.bat` di folder simulator. Simulatornya terbuka sendiri di browser. Menu 8 di sini melakukan hal yang sama, asal [SIMULATOR.html](https://github.com/alviiaannnn/safmc2027-simulator/releases/latest/download/SIMULATOR.html) ada di folder Unduhan (Downloads) atau di folder ini.
3. Pilih **Misi 15 menit**, lalu tekan **Terbang**. Arahan misinya muncul bersama panel misi yang sudah terisi kombinasi ronda itu. Ingin kombinasi lain? Ganti di panel itu sebelum menekan **Mulai**; kombinasinya dipakai terus sampai diganti. Ingin yang baru tiap misi? Centang **Kejutan** di menu, lalu pilih yang diacak: arena, kotak drop, atau meja saji.
4. Terbang, lalu mendarat di dekat payload. Yang harus diambil atau dijatuhkan tertulis di kanan atas.
5. **Tekan T**, atau nyalakan saklar trainer di radio (CH10). Program mengambil payload yang diminta misi, lalu pilot terbang lagi. Dengan radio, matikan arm dulu; di keyboard motor mati sendiri. Satu payload saja: klik kotaknya, atau tekan nomornya.
6. **Ambil alih** kapan saja: tekan X atau T, matikan saklar trainer, atau gerakkan kendali roda (tombol I K J L, atau di radio).

Panel misinya juga ada di halaman **Pickup** di menu simulator, dan di layar jeda (Esc). Latihan yang payload-nya hanya satu jenis selalu mengambil jenis itu, tanpa memakai misi. Kalau pesanan meja harus dilihat sendiri, kombinasinya baru masuk sesudah keenam meja terlihat kamera.

Bedanya dengan drone asli:

- Di drone asli, mengambil alih berarti mematikan sakelar trainer.
- Di simulator, payload yang dijatuhkan selalu tercatat sendiri. Di drone asli, lewat kabel USB radio atau [cara lain](#misi-ronda).
- Latihan dan drone asli terpisah. Hasil kalibrasi di mode ini tidak disimpan, dan kombinasi meja yang diisi saat latihan (menu 1 dan 8) masuk ke `config.latihan.json`. `config.json` hanya untuk drone asli.
- Selama program mengemudi, waktu di simulator menunggu programnya. Di laptop yang lambat drone hanya bergerak lebih pelan, tidak lepas kendali.

Untuk memakai perintah suara, buka <http://127.0.0.1:8080> di jendela kedua di samping simulator, lalu nyalakan mikrofonnya di sana. Setelan radio dan nilai latihan di mode ini terpisah dari `SIMULATOR.html` yang dibuka langsung.

## Misi di lab

Ikuti [docs/SETUP.md](docs/SETUP.md) dari awal sampai akhir untuk pertama kali. Sesudah itu, tiap kali mulai:

1. Baling-baling dilepas, drone disarm, sakelar trainer mati.
2. Colokkan Hawkeye Box, ESP32, dan [kabel USB radio](docs/SETUP.md#radio-ke-laptop-lewat-usb), nyalakan radio dan drone.
3. `jalankan.bat` → 2 (atau 3 untuk Jetson).
4. Di halaman harus tertulis **ESP32 aktif** atau **netral**, dan videonya bergerak.
5. Di panel **Misi**, tekan **Ronda baru**, lalu isi kombinasi meja saji.
6. Saat tertulis **Siap**, nyalakan sakelar trainer: payload yang diminta misi diambil berturut-turut. Matikan lagi sesudah selesai. Tulisan itu muncul sesudah drone terbang, atau [dibawa berkeliling](docs/SETUP.md#8-coba-pickup), lalu diam di depan payload.

## Keselamatan

- **Baling-baling dilepas** untuk semua uji roda.
- Sakelar trainer dimatikan = pilot langsung memegang kendali.
- **Matikan sakelar trainer sesudah selesai.** Bila dibiarkan nyala, di pendaratan berikutnya drone bergerak sendiri begitu motor mati dan payload terlihat.
- Program menghentikan roda bila video hilang atau membeku, halaman ditutup, clip hilang, atau programnya sendiri bermasalah.
- Throttle, arm, dan kill switch tidak pernah disentuh program.

## Bila bermasalah

| Gejala | Coba ini |
|---|---|
| `pasang.bat` gagal di langkah 1 | Pasang Python 3.11 64-bit dari python.org, lalu ulangi |
| "Video tidak masuk" | Cek Hawkeye Box di aplikasi Kamera Windows, tutup aplikasinya, lalu ulangi |
| "ESP32 tidak tersambung" | Pakai kabel USB data. Unggah programnya lewat menu 5 |
| TR1 dan TR2 di radio kosong | Trainer mode harus *Master/Jack*. Lihat gambar kabel di SETUP.md |
| Roda tidak bergerak | Sakelar trainer menyala? Drone disarm? |
| Tulisan "Siap" tidak muncul | Kalibrasi roda sudah? Drone harus terbang atau dibawa berkeliling lebih dari 3 detik tanpa payload di depan kamera, lalu diam di depan payload |
| "Isi dulu kombinasi meja saji" | Isi keenam warnanya di panel **Misi** |
| "Salah tempat: ini …" | Pindah ke tempat payload yang diminta. Kalau tahapnya yang keliru, tekan tahap yang benar di panel **Misi**. Kalau tetap mau diambil, tekan T sekali lagi |
| T ditekan, tertulis "Jatuhkan …" | Menurut program kedua bay masih terisi. Klik tombol bay yang sebenarnya sudah kosong |
| Payload lepas di jalan | Ambil lagi: tekan tahap **Ambil** untuk bay itu di panel **Misi** |
| "Ada galat, program mulai lagi" | Program pulih sendiri dan tahap misinya tetap. Cocokkan sebentar di panel **Misi**, lalu lanjutkan. Simpan tulisan galat di jendela programnya supaya bisa diperbaiki |
| "Program ini masih berjalan di jendela lain" | Muncul di menu 1 sampai 3. Tutup jendela hitam yang lama, lalu pilih menunya lagi. Simulator (menu 8) memilih port kosong sendiri |
| Roda berputar terbalik | Tukar dua kabel motornya, atau balik arah kanalnya di radio |
| Bola macet di mulut bay | Tatakan lama lebarnya 94,4 mm, hampir selebar bay, jadi terjepit bila drone miring. Luruskan drone, atau cetak tatakan baru yang bulat 91 mm: [unduh Tatakan_bola_91.stl](https://github.com/alviiaannnn/safmc2027-pickup/raw/main/Tatakan_bola_91.stl) |
| Kubus terdorong jatuh dari tatakannya | Ulangi kalibrasi posisi bay, lalu letakkan drone lebih lurus ke kubusnya |
| Tertulis "Berhasil", tetapi payload-nya tertinggal | Biasanya kubus atau bola yang terguling, karena clip-nya tidak terlihat. Lihat videonya sebelum terbang. Tekan tahap **Ambil** untuk bay itu di panel **Misi**, lalu tekan T lagi |
| "Gambar terlalu jarang" saat kalibrasi | Tutup program lain, lalu ulangi |
| Menu 8: "versi lama, belum bisa disambung" | Unduh lagi `SIMULATOR.html`, lalu ganti berkas yang lama |
| Menu 8: gambar patah-patah, atau "Laptop tertinggal" | Simulator dan program ini berbagi laptop. Tutup program lain, lalu pilih mutu Rendah di halaman Layar simulator |
| Suara pilot sering ditolak | Pakai headset dekat mulut, dan rekam contoh dengan headset itu |

## Isi folder

| Berkas | Isi |
|---|---|
| `pasang.bat`, `jalankan.bat`, `mulai.py` | Pemasang dan menu |
| `pickup.py`, `index.html`, `atur.html` | Program misi, halaman web, dan panel misi |
| `detector.py`, `clip.onnx` | Pengenal clip dari gambar |
| `bentuk.py`, `bentuk.onnx` | Pengenal bentuk payload: beanbag, bola, atau kubus |
| `kendali.py`, `kamera.py` | Menyusun misi dan mengemudikan roda, mengukur posisi dari kamera |
| `suara.py` | Perintah suara pilot |
| `sim.py`, `kontak.py` | Simulasi, latihan, dan uji |
| `esp32_ppm/` | Program ESP32-C6, sumber dan yang siap diunggah |
| `Tatakan_bola_91.stl` | Tatakan bola untuk dicetak: alas rata di bawah, tanpa support, layer 0,2 mm, 3 dinding, infill 15%. Baru diuji di simulator, belum di drone asli |
| `simulasi_dari_atas.html`, `proses_belajar.html` | Contoh pickup dilihat dari atas, dan cara simulasi melatih geraknya. Buka di browser |

Rekaman kamera, gambar latihan, dan contoh suara pilot **tidak ada di sini** karena memuat orang. Jangan menambahkannya ke repository ini. Hasil kalibrasi tersimpan di `config.json` di komputer masing-masing; jangan ikut di-commit. Setelan latihan ada di `config.latihan.json`, yang memang tidak ikut terunggah.
