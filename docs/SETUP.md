# Setup dari drone ke sistem

Panduan memasang semuanya pertama kali di lab, sekitar satu jam. **Baling-baling dilepas sampai panduan ini selesai.**

![Susunan alat](susunan.svg)

Singkatnya: kamera drone mengirim gambar ke komputer. Program di komputer mencari clip hitam di payload dan menghitung gerak roda. Perintahnya lewat ESP32 masuk ke radio pilot, dan radio meneruskannya ke roda drone lewat kanal 6 dan 7.

## Yang dibutuhkan

| Alat | Catatan |
|---|---|
| Drone dengan mekanisme roda | Roda sudah bisa digerakkan pilot: kanal 6 maju dan mundur, kanal 7 kiri dan kanan |
| Caddx Polar + Vista | Sudah terpasang di drone |
| Hawkeye HD Box + kabel USB | Penerima video |
| Laptop Windows, atau Jetson Orin Nano Super + laptop | Syarat laptop ada di [README](../README.md) |
| ESP32-C6 + kabel USB **data** | Kabel yang hanya untuk mengisi daya tidak bisa dipakai |
| Resistor 1k, kabel, jack 3,5 mm | Untuk sambungan ke radio |
| RadioMaster Pocket, EdgeTX 2.11 | Radio pilot |
| Kabel USB-C **data** untuk radio | Dari RadioMaster Pocket ke laptop, supaya program tahu payload mana yang sudah dijatuhkan |
| Mat bertekstur dan payload dengan clip hitam | Clip Joyko No. 260, menghadap drone |
| Headset berkabel | Hanya bila memakai perintah suara |

## 1. Program

1. Pasang di laptop: klik dua kali `pasang.bat`, lalu coba simulasinya lewat `jalankan.bat` → 1. Pastikan ini berhasil sebelum menyambung alat.
2. Bila memakai Jetson: sambungkan USB-C Jetson ke laptop, lalu `jalankan.bat` → 4. Ketik kata sandi Jetson bila diminta. Jetson yang baru butuh paket ini, sekali saja, dengan internet: `sudo apt install python3-opencv python3-numpy python3-serial`. Sesudah itu pilih 4 sekali lagi.
3. Drone yang dipakai drone lama? `jalankan.bat` → 6 → 2. Drone 3 payload? `jalankan.bat` → 6 → 3.

## 2. ESP32-C6

1. Colokkan ESP32-C6 ke laptop.
2. `jalankan.bat` → 5. Port dan jenis papannya dikenali sendiri.
3. Bila papannya tidak ditemukan: tahan tombol BOOT, colokkan kabel, lepas tombolnya, lalu ulangi.

## 3. Kabel ke radio

![Kabel ESP32 ke jack trainer](kabel.svg)

| ESP32-C6 | Jack 3,5 mm |
|---|---|
| GPIO 4, lewat resistor 1k | Ujung |
| GND | Badan |

Colokkan jack ke lubang trainer RadioMaster Pocket.

## 4. RadioMaster Pocket

Sekali saja, di model drone ini:

1. **Model Setup → Trainer mode:** *Master/Jack*.
2. **Logical Switches → L01:** fungsi *AND*, V1 = sakelar yang akan dipakai sebagai sakelar trainer (posisi nyala), V2 = sakelar arm di posisi **disarm**. Artinya program hanya bisa menggerakkan roda saat motor terbang mati.
3. **Mixes → CH6:** tambah satu baris. Source *TR1*, weight *100*, switch *L01*, multiplex *Replace*.
4. **Mixes → CH7:** sama, dengan source *TR2*. Panduan lama memakai CH9 dan CH10. Bila kedua baris itu sudah pernah dibuat, hapus, karena CH9 sekarang dipakai magnet.
5. **Jangan** memakai Special Function *Trainer* untuk semua kanal, karena throttle dan arm ikut tertimpa.

**Sakelar atau tombol?** Yang paling mudah sakelar dua posisi: SA atau SD di Pocket. Geser sekali, lalu drone mengambil dua payload. SE adalah tombol yang kembali sendiri. Bila ingin memakai SE, pilih salah satu:

- **Ditahan.** Isi V1 di L01 dengan SE. Tahan selama drone mengambil, sekitar 15 sampai 25 detik. Dilepas berarti pilot mengambil alih.
- **Sekali tekan.** L02: fungsi *OR*, V1 = SE, V2 = sakelar arm di posisi **arm**. L03: fungsi *Sticky*, V1 = SE, V2 = L02. Lalu isi V1 di L01 dengan L03. Tekan untuk mulai, tekan lagi untuk berhenti; saat motor di-arm, trainernya mati sendiri. Cek di halaman **Logical Switches**: L01 menyala saat SE ditekan dan motor disarm, lalu mati saat SE ditekan lagi.

**Matikan trainer begitu kedua payload terambil.** Bila dibiarkan nyala, di pendaratan berikutnya drone bergerak sendiri begitu motor mati dan payload terlihat.

Cek kanalnya: buka **Channel Monitor** di radio, lalu jalankan roda lurus ke depan dengan tangan. Hanya CH6 yang boleh bergerak. Bila CH7 ikut bergerak, berarti radio yang mencampur maju dan belok. Beri CH6 dan CH7 masing-masing dua baris: *TR1* dengan *Replace*, lalu *TR2* dengan *Add*, dan di salah satu kanal weight *TR2*-nya *-100*.

### Radio ke laptop lewat USB

Kamera tidak bisa melihat isi bay. Lewat kabel ini halaman web membaca sakelar magnet di radio, jadi program tahu payload mana yang sudah dijatuhkan dan memajukan misinya sendiri.

1. Colokkan radio ke **laptop yang membuka halaman web**, juga bila programnya berjalan di Jetson. Pilih **USB Joystick** di layar radio. Radio tetap memancar ke drone.
2. Buka halaman web, lalu gerakkan satu stik supaya radionya terbaca.
3. Letakkan payload di kedua bay dan tekan kedua tombol bay supaya tertulis "terisi". Geser sakelar magnet kiri: **Bay kiri** harus menjadi "kosong". Ulangi untuk yang kanan.
4. **Belum dicoba di radio asli:** kabel USB dan kabel jack trainer terpasang bersamaan. Selagi keduanya tersambung, pastikan drone masih menurut stik, dan TR1 dan TR2 di halaman **SYS → Trainer** masih terisi saat program mengemudikan roda. Bila tidak, cabut kabel USB-nya.

Yang dibaca: arm di CH5, magnet kiri di CH8, magnet kanan di CH9, dan magnet tengah di CH11 (hanya drone 3 payload). Kalau urutan kanal di radio berbeda, buka simulator pilot lewat menu 8, lalu di halaman **Radio** tekan **Kenali stik satu per satu**. Hasilnya dipakai juga di sini, asal browsernya sama.

Sakelar yang digeser selagi drone di lantai dengan motor mati dianggap membatalkan: payload itu diambil lagi. Tanpa kabel ini misinya tetap jalan, lihat [Misi ronda](../README.md#misi-ronda).

Cek sambungan trainernya: buka halaman **SYS → Trainer**. Saat program berjalan (langkah 6), TR1 dan TR2 harus terisi. Bila tidak 0 saat roda seharusnya diam, tekan *Cal* di halaman itu.

## 5. Video

1. Nyalakan drone dan Hawkeye HD Box. Setel daya pemancar video ke **25 mW**; aturan lomba membatasi 100 mW.
2. Colokkan USB Hawkeye Box ke komputer yang menjalankan program (laptop, atau Jetson).
3. Di Windows, cek dulu lewat aplikasi **Kamera**, lalu **tutup** aplikasinya.

## 6. Jalankan dan uji amannya

`jalankan.bat` → 2 (laptop) atau 3 (Jetson). Halaman web terbuka sendiri. Bila ada beberapa kamera, tekan nomor gambar yang menampilkan kamera drone.

Angkat drone supaya rodanya tidak menyentuh lantai, lalu cek satu per satu:

| Yang dilakukan | Yang harus terjadi |
|---|---|
| Lihat baris bawah halaman | Tertulis "ESP32 aktif" atau "netral", dan fps 15 atau lebih |
| Nyalakan sakelar trainer tanpa payload di depan kamera | Roda diam |
| Arahkan kamera ke payload, klik kotaknya | Roda berputar |
| Klik Batal | Roda berhenti di bawah 0,5 detik |
| Pilih lagi, lalu matikan sakelar trainer | Roda langsung kembali ke pilot |
| Pilih lagi, lalu cabut USB ESP32 | Roda berhenti, dan kendali kembali ke pilot di bawah 1,5 detik |
| Pilih lagi, lalu tutup halaman web | Roda berhenti |
| Geser sakelar magnet saat bay tertulis "terisi" | Tombol bay itu berubah menjadi "kosong", bila radionya tersambung USB |

Jangan lanjut bila salah satu gagal.

## 7. Kalibrasi

Letakkan drone di mat, buka **Kalibrasi dan suara** di halaman web.

1. **Roda dan latensi.** Sediakan ruang kosong 40 cm di depan dan belakang. Drone bergerak sendiri 11 detik. Yang diukur: kecepatan maju, kecepatan putar, keterlambatan video, seberapa cepat roda menyusul perintah, dan seberapa menyerong drone saat diminta lurus.
2. **Posisi bay kiri.** Dorong payload **bola** bersama tatakannya ke bay kiri sampai clip-nya mentok di dinding magnet. Lepas magnetnya, lalu klik. Drone mundur 25 cm dan payload-nya tertinggal.
3. **Posisi bay kanan.** Sama, untuk bay kanan.
4. **Posisi bay tengah**, hanya di drone 3 payload. Sama, untuk bay tengah.

Hasilnya tersimpan sendiri. Ulangi bila roda, ban, gigi, kamera, atau bay diganti.

## 8. Coba pickup

1. Letakkan satu payload sekitar 60 cm di depan drone, clip menghadap kamera.
2. Klik kotaknya. Drone mengambil posisi, maju, dan mendorong sampai tertahan payload. Lalu ia mundur untuk memeriksa. Tatakannya tetap di mat.
3. Ulangi 10 kali untuk tiap jenis payload dan catat berapa yang menempel.
4. Coba juga payload di pojok gambar. Payload boleh keluar dari gambar sebentar saat drone mengambil posisi; itu normal. Sediakan ruang kosong 25 cm di belakang drone, karena kadang drone mundur dulu.

**Dua payload sekaligus dengan trainer**, sesudah satu payload lancar:

1. Di panel **Misi**, tekan **Ronda baru**, lalu isi kombinasi meja saji. Untuk mencoba tiap jenis payload, tekan pasangan dan tahapnya di daftar misi. Pasangan merah dan hijau selalu merah ke bay kanan, hijau ke bay kiri.
2. Matikan sakelar trainer. Angkat drone, bawa berkeliling sekitar 5 detik tanpa payload di depan kamera, lalu letakkan di antara payload dan jangan disentuh lagi. Program mengira drone baru mendarat; di misi, terbang menggantikan langkah ini.
3. Tunggu tulisan **"Siap. Nyalakan trainer untuk mengambil …"**, lalu nyalakan sakelar trainer. Drone mengambil keduanya berturut-turut, dan berputar mencari bila yang kedua belum terlihat.
4. Matikan sakelar trainer. Tahap misinya maju sendiri. Ulangi 10 kali dan catat berapa kali keduanya terambil.
5. **Uji peringatannya.** Letakkan drone di depan payload yang bukan giliran misinya. Harus muncul **"Salah tempat: ini …"**, dan drone diam walaupun sakelar trainer dinyalakan. Coba untuk beanbag, bola, dan kubus, masing-masing 10 kali. Kalau bola atau kubus lomba bentuk atau warnanya berbeda dari yang ada di rekaman tim, uji ini yang paling penting.

Tulisan "Siap" baru muncul sesudah kalibrasi roda. Bila operator yang harus memulai, bukan pilot, matikan centang **Drone langsung mengambil begitu sakelar trainer dinyalakan** di panel itu; lalu pilot menyalakan sakelar trainer dan operator menekan **T**.

Catat hasilnya dan bandingkan dengan syarat lulus di [TEKNIS](TEKNIS.md#syarat-lulus-di-lab).

## 9. Suara pilot (boleh dilewati)

1. Pakai headset, buka halaman di Chrome atau Edge.
2. **Kalibrasi dan suara → Rekam contoh suara**, lalu baca 20 kalimat yang muncul, sekitar 1,5 menit. Hanya pilot yang bicara.
3. Ucapkan salah satu perintah di bawah.
4. Minta dua atau tiga anggota tim mengucapkan perintah yang sama. Semuanya harus ditolak.

| Ucapan | Yang terjadi |
|---|---|
| "kanan merah kiri hijau" | Beanbag merah diambil dulu ke bay kanan, lalu yang hijau ke bay kiri |
| "kanan kiri merah hijau" | Sama. Sisi pertama mendapat warna pertama |
| "kiri hijau kanan merah" | Bay kiri dulu dengan yang hijau, lalu bay kanan dengan yang merah |
| "batal" | Berhenti. Baru aktif sesudah contohnya direkam |

Yang diucapkan selalu diikuti, walaupun berbeda dari misinya.

Bila payload kedua tidak terlihat, arahkan drone lalu ucapkan lagi perintah yang sama; bay yang sudah terisi dilewati.

Contoh suara tersimpan di folder `suara/` di komputer itu saja.

## Bila drone tidak bisa diam di tempatnya

Matikan sakelar trainer. Itu selalu mengembalikan kendali ke pilot, apa pun yang terjadi pada komputer, kabel, atau program.
