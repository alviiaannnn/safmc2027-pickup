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
| Mat bertekstur dan payload dengan clip hitam | Clip Joyko No. 260, menghadap drone |
| Headset berkabel | Hanya bila memakai perintah suara |

## 1. Program

1. Pasang di laptop: klik dua kali `pasang.bat`, lalu coba simulasinya lewat `jalankan.bat` → 1. Pastikan ini berhasil sebelum menyambung alat.
2. Bila memakai Jetson: sambungkan USB-C Jetson ke laptop, lalu `jalankan.bat` → 4. Ketik kata sandi Jetson bila diminta. Jetson yang baru butuh paket ini, sekali saja, dengan internet: `sudo apt install python3-opencv python3-numpy python3-serial`. Sesudah itu pilih 4 sekali lagi.
3. Drone yang dipakai drone lama? `jalankan.bat` → 6 → 2.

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

Cek kanalnya: buka **Channel Monitor** di radio, lalu jalankan roda lurus ke depan dengan tangan. Hanya CH6 yang boleh bergerak. Bila CH7 ikut bergerak, berarti radio yang mencampur maju dan belok. Beri CH6 dan CH7 masing-masing dua baris: *TR1* dengan *Replace*, lalu *TR2* dengan *Add*, dan di salah satu kanal weight *TR2*-nya *-100*.

Cek sambungannya: buka halaman **SYS → Trainer**. Saat program berjalan (langkah 6), TR1 dan TR2 harus terisi. Bila tidak 0 saat roda seharusnya diam, tekan *Cal* di halaman itu.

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
| Nyalakan sakelar trainer tanpa memilih payload | Roda diam |
| Arahkan kamera ke payload, klik kotaknya | Roda berputar |
| Klik Batal | Roda berhenti di bawah 0,5 detik |
| Pilih lagi, lalu matikan sakelar trainer | Roda langsung kembali ke pilot |
| Pilih lagi, lalu cabut USB ESP32 | Roda berhenti, dan kendali kembali ke pilot di bawah 1,5 detik |
| Pilih lagi, lalu tutup halaman web | Roda berhenti |

Jangan lanjut bila salah satu gagal.

## 7. Kalibrasi

Letakkan drone di mat, buka **Kalibrasi dan suara** di halaman web.

1. **Roda dan latensi.** Sediakan ruang kosong 40 cm di depan dan belakang. Drone bergerak sendiri 11 detik. Yang diukur: kecepatan maju, kecepatan putar, keterlambatan video, dan seberapa menyerong drone saat diminta lurus.
2. **Posisi bay kiri.** Dorong payload **bola** bersama tatakannya ke bay kiri sampai clip-nya mentok di dinding magnet. Lepas magnetnya, lalu klik. Drone mundur 25 cm dan payload-nya tertinggal.
3. **Posisi bay kanan.** Sama, untuk bay kanan.

Hasilnya tersimpan sendiri. Ulangi bila roda, ban, gigi, kamera, atau bay diganti.

## 8. Coba pickup

1. Letakkan satu payload sekitar 60 cm di depan drone, clip menghadap kamera.
2. Klik kotaknya. Drone mengambil posisi, maju, dan mendorong sampai tertahan payload. Lalu ia mundur untuk memeriksa. Tatakannya tetap di mat.
3. Ulangi 10 kali untuk tiap jenis payload dan catat berapa yang menempel.
4. Coba juga payload di pojok gambar. Payload boleh keluar dari gambar sebentar saat drone mengambil posisi; itu normal. Sediakan ruang kosong 25 cm di belakang drone, karena kadang drone mundur dulu.

Catat hasilnya dan bandingkan dengan syarat lulus di [TEKNIS](TEKNIS.md#syarat-lulus-di-lab).

## 9. Suara pilot (boleh dilewati)

1. Pakai headset, buka halaman di Chrome atau Edge.
2. **Kalibrasi dan suara → Rekam contoh suara**, lalu baca 20 kalimat yang muncul, sekitar 1,5 menit. Hanya pilot yang bicara.
3. Ucapkan salah satu perintah di bawah.
4. Minta dua atau tiga anggota tim mengucapkan perintah yang sama. Semuanya harus ditolak.

| Ucapan | Yang terjadi |
|---|---|
| "kiri merah kanan hijau" | Beanbag merah diambil dulu ke bay kiri, lalu yang hijau ke bay kanan |
| "kiri kanan merah hijau" | Sama. Sisi pertama mendapat warna pertama |
| "kanan hijau kiri merah" | Bay kanan dulu dengan yang hijau, lalu bay kiri dengan yang merah |
| "batal" | Berhenti. Baru aktif sesudah contohnya direkam |

Bila payload kedua tidak terlihat, arahkan drone lalu ucapkan lagi perintah yang sama; bay yang sudah terisi dilewati.

Contoh suara tersimpan di folder `suara/` di komputer itu saja.

## Bila drone tidak bisa diam di tempatnya

Matikan sakelar trainer. Itu selalu mengembalikan kendali ke pilot, apa pun yang terjadi pada komputer, kabel, atau program.
