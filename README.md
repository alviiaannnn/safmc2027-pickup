# Pickup payload semi-otonom, SAFMC 2027

Drone mendarat di mat, lalu rodanya dikemudikan program sampai clip payload menempel di magnet. Pilot tetap memegang kendali: ia memilih payload lewat klik atau suara, dan bisa mengambil alih kapan saja.

[![Video tutorial](docs/sampul.jpg)](https://github.com/alviiaannnn/safmc2027-pickup/raw/main/docs/tutorial.mp4)

**Video tutorial, 2,5 menit:** [unduh](https://github.com/alviiaannnn/safmc2027-pickup/raw/main/docs/tutorial.mp4), atau buka `docs/tutorial.mp4` di folder ini. Gerak drone di video masih versi lama; sekarang lebih cepat · **Setup lengkap dari drone ke sistem:** [docs/SETUP.md](docs/SETUP.md) · **Catatan teknis dan hasil uji:** [docs/TEKNIS.md](docs/TEKNIS.md) · **Latihan terbang dan pickup manual:** [simulator pilot](https://github.com/alviiaannnn/safmc2027-simulator)

> **Status:** lulus di simulasi, di rekaman kamera drone, dan di Jetson. **Belum pernah dicoba di drone asli.** Uji pertama selalu dengan **baling-baling dilepas**.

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
| 6 Ganti ukuran drone | Drone baru atau drone lama |
| 7 Periksa pemasangan | Mengecek program dan kecepatan laptop |
| 8 Simulator pilot | Terbang di simulator 3D, lalu program ini yang mengambil payload di sana. [Caranya](#latihan-bersama-simulator-pilot) |

Laptop untuk misi: minimal setara Intel Core i3 generasi 11 dengan RAM 8 GB, dan program lain ditutup. Menu 7 memberi tahu bila laptopnya terlalu lambat. Simulasi jalan di laptop apa pun.

### Memperbarui dari versi sebelumnya

1. Unduh ZIP-nya lagi dan ekstrak ke **folder baru**, lalu klik dua kali `pasang.bat`.
2. Jangan menyalin `config.json` yang lama. Folder `suara/` (contoh suara pilot) boleh disalin.
3. Bila memakai Jetson, pilih menu 4. Angka pengemudi di Jetson ikut diperbarui.
4. Kalibrasi roda dan bay sekali lagi. Program yang baru juga mengukur seberapa menyerong drone, jadi hasil kalibrasi lama tidak cukup.

## Memakainya

1. Pilih menu 1. Halaman web terbuka sendiri.
2. **Klik kotak** pada payload, atau tekan nomornya. Drone bergerak sendiri sampai payload menempel. Yang terbawa hanya payload dan clip-nya; tatakannya tetap di mat.
3. **Batal** kapan saja dengan tombol Batal, Esc, atau Spasi.
4. Sesudah payload dijatuhkan, klik tombol bay supaya kembali "kosong".

**Lewat suara** (Chrome atau Edge): klik "Mikrofon", lalu ucapkan "kiri merah kanan hijau". Artinya beanbag merah diambil dulu ke bay kiri, lalu yang hijau ke bay kanan. Suara pilot harus direkam dulu: "Kalibrasi dan suara" → "Rekam contoh suara". Suara orang lain ditolak.

## Latihan bersama simulator pilot

Pilot terbang di [simulator pilot](https://github.com/alviiaannnn/safmc2027-simulator). Program ini melihat gambar FPV-nya dan mengemudikan rodanya, sama seperti di drone asli. Drone, ESP32, dan Hawkeye Box tidak dipakai. Pilot memakai radio lewat USB atau keyboard.

1. [Unduh SIMULATOR.html](https://github.com/alviiaannnn/safmc2027-simulator/releases/latest/download/SIMULATOR.html). Biarkan di folder Unduhan (Downloads), atau taruh di folder ini.
2. Pilih menu 8. Simulatornya terbuka sendiri di browser.
3. Pilih latihan atau misi, terbang, lalu mendarat di dekat payload.
4. **Klik kotaknya**, atau tekan nomornya. Program mengemudikan roda sampai payload menempel, lalu pilot terbang lagi. Dengan radio, matikan arm dulu; di keyboard motor mati sendiri.
5. **Ambil alih** kapan saja: tekan X, atau gerakkan kendali roda (tombol I K J L, atau di radio).

Bedanya dengan drone asli:

- Di drone asli, mengambil alih berarti mematikan sakelar trainer.
- Di simulator, tanda bay terisi atau kosong diperbarui sendiri. Di drone asli, klik tombol bay sesudah payload dijatuhkan.
- Hasil kalibrasi di mode ini tidak disimpan, supaya angka drone asli tidak tertimpa.

Untuk memakai perintah suara, buka <http://127.0.0.1:8080> di jendela kedua di samping simulator, lalu nyalakan mikrofonnya di sana. Setelan radio dan nilai latihan di mode ini terpisah dari `SIMULATOR.html` yang dibuka langsung.

## Misi di lab

Ikuti [docs/SETUP.md](docs/SETUP.md) dari awal sampai akhir untuk pertama kali. Sesudah itu, tiap kali mulai:

1. Baling-baling dilepas, drone disarm, sakelar trainer mati.
2. Colokkan Hawkeye Box dan ESP32, nyalakan radio dan drone.
3. `jalankan.bat` → 2 (atau 3 untuk Jetson).
4. Di halaman harus tertulis **ESP32 aktif** atau **netral**, dan videonya bergerak.
5. Nyalakan sakelar trainer, lalu pilih payload.

## Keselamatan

- **Baling-baling dilepas** untuk semua uji roda.
- Sakelar trainer dimatikan = pilot langsung memegang kendali.
- Program menghentikan roda bila video hilang atau membeku, halaman ditutup, atau clip hilang.
- Throttle, arm, dan kill switch tidak pernah disentuh program.

## Bila bermasalah

| Gejala | Coba ini |
|---|---|
| `pasang.bat` gagal di langkah 1 | Pasang Python 3.11 64-bit dari python.org, lalu ulangi |
| "Video tidak masuk" | Cek Hawkeye Box di aplikasi Kamera Windows, tutup aplikasinya, lalu ulangi |
| "ESP32 tidak tersambung" | Pakai kabel USB data. Unggah programnya lewat menu 5 |
| TR1 dan TR2 di radio kosong | Trainer mode harus *Master/Jack*. Lihat gambar kabel di SETUP.md |
| Roda tidak bergerak | Sakelar trainer menyala? Drone disarm? |
| Roda berputar terbalik | Tukar dua kabel motornya, atau balik arah kanalnya di radio |
| Bola macet di mulut bay | Tatakan lama lebarnya 94,4 mm, hampir selebar bay, jadi terjepit bila drone miring. Luruskan drone, atau cetak tatakan baru yang bulat 91 mm: [unduh Tatakan_bola_91.stl](https://github.com/alviiaannnn/safmc2027-pickup/raw/main/Tatakan_bola_91.stl) |
| Kubus terdorong jatuh dari tatakannya | Ulangi kalibrasi posisi bay, lalu letakkan drone lebih lurus ke kubusnya |
| Tertulis "Berhasil", tetapi payload-nya tertinggal | Biasanya kubus atau bola yang terguling, karena clip-nya tidak terlihat. Lihat videonya sebelum terbang. Klik tombol bay supaya kembali "kosong", lalu pilih payload-nya lagi |
| "Gambar terlalu jarang" saat kalibrasi | Tutup program lain, lalu ulangi |
| Menu 8: "versi lama, belum bisa disambung" | Unduh lagi `SIMULATOR.html`, lalu ganti berkas yang lama |
| Menu 8: gambar patah-patah, atau kotaknya terlambat | Simulator dan program ini berbagi laptop. Tutup program lain, lalu pilih mutu Rendah di halaman Layar simulator |
| Suara pilot sering ditolak | Pakai headset dekat mulut, dan rekam contoh dengan headset itu |

## Isi folder

| Berkas | Isi |
|---|---|
| `pasang.bat`, `jalankan.bat`, `mulai.py` | Pemasang dan menu |
| `pickup.py`, `index.html` | Program misi dan halaman web |
| `detector.py`, `clip.onnx` | Pengenal clip dari gambar |
| `kendali.py`, `kamera.py` | Mengemudikan roda, mengukur posisi dari kamera |
| `suara.py` | Perintah suara pilot |
| `sim.py`, `kontak.py` | Simulasi, latihan, dan uji |
| `esp32_ppm/` | Program ESP32-C6, sumber dan yang siap diunggah |
| `Tatakan_bola_91.stl` | Tatakan bola untuk dicetak: alas rata di bawah, tanpa support, layer 0,2 mm, 3 dinding, infill 15%. Baru diuji di simulator, belum di drone asli |
| `simulasi_dari_atas.html`, `proses_belajar.html` | Contoh pickup dilihat dari atas, dan cara simulasi melatih geraknya. Buka di browser |

Rekaman kamera, gambar latihan, dan contoh suara pilot **tidak ada di sini** karena memuat orang. Jangan menambahkannya ke repository ini. Hasil kalibrasi tersimpan di `config.json` di komputer masing-masing; jangan ikut di-commit.
