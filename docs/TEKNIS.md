# Catatan teknis

Untuk yang ingin memahami, menguji, atau mengembangkan programnya. Cara memasang ada di [README](../README.md), cara menyambung alat di [SETUP](SETUP.md).

## Cara kerjanya

| Bagian | Tugas | Dilatih dengan |
|---|---|---|
| Detektor clip (`detector.py`): jaringan kecil khusus, 0,76 juta parameter | Menemukan binder clip dan 4 sudutnya | 2.875 gambar dari kamera drone tim dan rekaman arena 2026. Sebagian lantainya digambar ulang menjadi karpet dengan silang lakban, sebagian diberi tatakan kosong |
| Pengukur posisi (`kamera.py`) | Mengubah 4 sudut menjadi jarak, simpangan (mm), dan kemiringan (derajat). Gerak drone dibaca dari tekstur lantai | Tidak dilatih, dihitung dari ukuran clip dan kamera |
| Pengemudi (`kendali.py`), 19 angka | Memilih jalur dan mengemudikan roda sampai clip lurus dengan magnet | Simulasi dengan kondisi acak (`sim.py`) |
| Warna payload | Membedakan hijau dan merah dari kain di sekitar clip | Tidak dilatih, batasnya diukur dari 1.734 clip beanbag |
| Pengenal suara (`suara.py`) | Mengenali perintah pilot dan menolak suara lain, tanpa internet | Contoh suara pilot sendiri |

Pengemudi di simulasi dan di drone adalah **berkas yang sama**.

**Urutan satu pickup:**

1. **Rencanakan.** Program menghitung apakah langsung maju akan berakhir lurus, dengan batas yang lebih ketat daripada di gerbang (langkah 3). Bila tidak, ia membandingkan sampai 40 jalur: mundur sedikit atau tidak, putar, jalan ke titik di depan clip, luruskan arah, lalu maju. Jalur yang menyenggol payload mana pun dibuang, lalu yang tercepat dipakai.
2. **Ambil posisi.** Payload boleh keluar dari gambar. Posisinya tetap diikuti dari gerak lantai.
3. **Gerbang.** Tepat sebelum clip hilang di bawah kamera, program memperkirakan posisi saat menyentuh. Ia hanya mendorong bila clip-nya terlihat lagi sesudah mengambil posisi, dan perkiraannya meleset kurang dari 10 mm dan 17°. Ia juga menghitung letaknya saat ujung batang penuntun baru sampai di payload, 17 cm sebelum dinding magnet: di situ kubus bisa tersenggol jatuh dari tatakannya. Bila tidak lurus, ia mengambil posisi lagi tanpa menyentuh.
4. **Dorong** sampai drone tertahan, tanpa melihat clip. Tatakannya diam di mat, jadi begitu payload mentok ke dinding magnet, drone tidak bisa maju lagi. Bila gerak lantai tidak terbaca atau tatakannya ikut terdorong, dorongan berhenti sekitar 6 cm sesudah perkiraan titik sentuh.
5. **Periksa.** Mundur sampai payload yang tertinggal pasti terlihat. Payload dan clip ikut drone, tatakannya tetap di mat. Bila clip masih terlihat di sebagian besar gambar selama mundur, ulangi, maksimal 3 sentuhan. Sekali dua kali terlihat belum dihitung: lengan silang lakban dan bagian dalam tatakan kosong sesekali mirip clip. Kubus atau bola yang terguling sampai clip-nya tertutup tidak ketahuan, jadi lihat videonya sebelum terbang.

Roda berhenti sendiri bila gambar hilang atau membeku, halaman web ditutup, clip hilang 0,5 detik, roda tidak bergerak 1 detik, atau 60 detik terlewati.

## Hasil uji

Semua ini hasil simulasi, rekaman, dan uji meja, **bukan janji hasil di lapangan**. Kekuatan magnet, massa payload, tenaga roda, dan gesekan masih anggapan. Tatakan yang diam di mat dan kecepatan roda diambil dari rekaman kamera drone lama.

**Pengemudi**, 300 misi acak per baris (`sim.py uji`). "Sekali jalan" berarti menempel di sentuhan pertama tanpa mengulang:

| Kondisi | Sekali jalan | Berhasil | Menyenggol payload | Waktu tengah | 90% selesai dalam |
|---|---|---|---|---|---|
| Dasar (payload acak) | 99% | 100% | 0% | 6,5 s | 8,1 s |
| Beanbag | 100% | 100% | 0% | 6,2 s | 7,6 s |
| Bola | 100% | 100% | 0% | 6,2 s | 7,2 s |
| Kubus | 100% | 100% | 1% | 7,2 s | 8,6 s |
| **Payload di pojok gambar** | 99% | 100% | 0% | 6,7 s | 8,3 s |
| **Payload di pojok, drone sudah dekat** | 98% | 98% | 4% | 7,0 s | 8,9 s |
| Dua payload berturut-turut | 98% | 99% | 1% | 7,1 s | 9,3 s |
| Payload lebih miring (sebaran 15°) | 99% | 99% | 1% | 6,7 s | 8,5 s |
| Mendarat meleset 25 cm | 99% | 100% | 0% | 6,6 s | 8,4 s |
| Beanbag, sudut terbaca 3x lebih goyang | 99% | 100% | 2% | 6,7 s | 8,9 s |
| Batas magnet 3/4 dari hitungan | 96% | 100% | 1% | 6,6 s | 8,4 s |
| Batas magnet separuh hitungan | 90% | 98% | 1% | 6,6 s | 9,1 s |
| Tatakan licin, ikut terdorong | 99% | 100% | 0% | 6,8 s | 8,5 s |
| Bola di tatakan tim yang sekarang, 94,4 mm | 97% | 100% | 0% | 6,2 s | 7,4 s |
| Lantai polos, 80% gerak lantai tidak terbaca | 99% | 100% | 1% | 6,8 s | 8,4 s |
| Roda hanya bisa nyala/mati | 96% | 97% | 4% | 6,5 s | 8,1 s |
| ELRS mode Hybrid (kanal hanya 7 tingkat) | 97% | 98% | 4% | 6,4 s | 8,2 s |
| Keterlambatan 0,4–0,6 s | 96% | 98% | 4% | 7,0 s | 8,8 s |
| Roda separuh lebih lambat | 99% | 100% | 2% | 11,0 s | 15,3 s |
| Roda 1,5x lebih cepat | 99% | 100% | 1% | 6,0 s | 7,2 s |
| Roda seret, perintah kecil tidak menggerakkan drone | 97% | 98% | 0% | 6,6 s | 8,2 s |
| **Roda belum dikalibrasi** | 79% | 80% | 32% | 6,8 s | 10,8 s |
| Drone lama (`rekaman`) | 100% | 100% | 0% | 6,4 s | 8,1 s |

Semua baris dihitung sesudah kalibrasi roda, kecuali **Roda belum dikalibrasi**. Baris itu yang paling jelek, jadi kalibrasi dulu; halaman web mengingatkan bila belum. Kalibrasi juga mengukur seberapa menyerong drone saat diminta lurus, lalu program mengoreksinya.

Payload biasa: drone tidak mundur melewati tempat mendaratnya. Payload di pojok: kadang ia mundur dulu, paling jauh 20 cm.

**Lewat gambar dan program misi yang sebenarnya** (`sim.py mata 6`), termasuk kalibrasi roda lebih dulu, 10–12 pickup per baris:

| Payload | Sekali jalan | Berhasil | Menyenggol payload | Waktu tengah | 90% selesai dalam |
|---|---|---|---|---|---|
| Kubus | 100% | 100% | 0% | 7,0 s | 10,5 s |
| Bola | 100% | 100% | 0% | 7,0 s | 8,8 s |
| Beanbag | 92% | 100% | 8% | 6,2 s | 9,1 s |
| Kubus di pojok | 100% | 100% | 0% | 7,0 s | 10,5 s |
| Bola di pojok | 100% | 100% | 0% | 7,0 s | 9,2 s |
| Beanbag di pojok | 100% | 100% | 0% | 7,3 s | 8,3 s |

**Di simulator pilot 3D**, lewat menu 8. Program melihat gambar FPV dari [simulator pilot](https://github.com/alviiaannnn/safmc2027-simulator), lengkap dengan silang lakban di bawah payload, lalu mengemudikan rodanya. Gambar dari simulator tidak pernah dipakai melatih detektor atau pengemudi. Tiap baris 18 pickup dari tiga tempat mendarat, di laptop i3 generasi 11 yang sekaligus menjalankan simulatornya (6–13 gambar per detik):

| Payload | Sekali jalan | Berhasil | Waktu tengah | 90% selesai dalam |
|---|---|---|---|---|
| Kubus | 83% | 100% | 6,2 s | 14,2 s |
| Bola | 89% | 100% | 6,0 s | 10,7 s |
| Beanbag | 100% | 100% | 6,3 s | 12,8 s |

- Dari 5 yang tidak sekali jalan, 4 karena program menilai dronenya belum lurus, lalu mengambil posisi lagi tanpa menyentuh. Satu kubus baru menempel di sentuhan kedua.
- **Detektor versi sebelumnya** tidak mengenali clip di atas silang lakban: 0 dari 12 berhasil.
- **Dengan magnet dimatikan**, payload pasti tertinggal. Beanbag selalu dilaporkan tertinggal (6 dari 6 dorongan). Kubus dan bola sering terguling sampai clip-nya tertutup, lalu dilaporkan berhasil.
- **Bola** juga masuk dengan tatakan tim yang sekarang, karena program datang cukup lurus. Tatakan itu terjepit bila drone miring lebih dari sekitar 10°, misalnya saat pilot mengambil sendiri. Tatakan bulat 91 mm masuk sampai ±20°.
- **Payload kedua**, dengan satu bay sudah terisi, sama berhasilnya dengan yang pertama.

**Kecepatan gambar**, 23–24 pickup per baris, separuhnya payload di pojok, juga lewat gambar dan sesudah kalibrasi roda. Sampai 12 gambar per detik hasilnya sama. Pada 10, ada yang tidak selesai mengambil posisi, lalu kendalinya dikembalikan ke pilot:

| Gambar per detik | Sekali jalan | Berhasil | Menyenggol payload | Waktu tengah |
|---|---|---|---|---|
| 18 | 100% | 100% | 0% | 6,8 s |
| 15 | 100% | 100% | 0% | 7,7 s |
| 12 | 100% | 100% | 0% | 7,2 s |
| 10 | 92% | 92% | 0% | 7,1 s |

Untuk misi tetap usahakan 15 atau lebih, supaya masih ada sisa bila komputernya tersendat.

**Detektor**, diuji dengan gambar yang tidak dipakai melatih. Arena 2026 berlantai karpet, dan payload-nya di atas silang lakban:

| Ukuran | Rekaman tim, 375 gambar | Arena 2026, 48 gambar |
|---|---|---|
| Clip ketemu | 98% (520 dari 530) | 99% (103 dari 104) |
| Clip terbesar di gambar ketemu | 97% | 100% |
| Clip yang menghadap kamera dikenali "depan" | 93% | 76% |
| Kotak yang bukan clip | 17 dari 100 gambar | 4 dari 100 gambar |
| Versi sebelumnya: clip ketemu | 99% | 46% |
| Versi sebelumnya: kotak yang bukan clip | 14 dari 100 gambar | 13 dari 100 gambar |

Waktu per gambar 14 ms di Jetson, 22–34 ms di laptop i3 generasi 11. Kotak yang bukan clip dihitung mulai skor 0,35. Kotak baru di layar butuh skor 0,45, jadi yang muncul lebih sedikit: 12 dan 2 dari 100 gambar.

Yang terlewat kebanyakan clip yang terlihat sangat miring. Kotak yang salah hampir selalu di papan gelap beanbag yang terlihat dari samping, dan garisnya **putus-putus**; jangan dipilih kalau bukan clip.

**Alur dan alat:**

| Yang diuji | Hasil |
|---|---|
| Halaman web dari awal sampai dua payload, di laptop dan di Jetson | Lulus |
| Misi penuh lewat perintah suara (hasil pengenal disuntikkan), 12 misi dua beanbag | 12 dari 12 warna dan bay-nya benar. Tujuh kali pilot perlu mengarahkan drone lalu mengulang perintah |
| Batal, halaman ditutup saat bergerak, permintaan yang salah | Roda netral, lulus |
| Gambar kamera membeku saat roda bergerak | Roda netral dalam 0,3 s |
| Rekaman kamera drone di Jetson | 26–30 gambar per detik |
| Rekaman kamera drone di laptop i3 generasi 11 | 18–20 gambar per detik |
| Program ESP32 dengan papan tiruan (kode yang sama, tanpa alat) | Program macet: roda netral 0,29 s. Data USB berhenti: netral 0,18 s, lalu kendali kembali ke pilot pada detik ke-1 |
| Warna beanbag, 1.734 clip di rekaman | 99% benar per gambar |
| Perintah suara pilot, ucapan yang tidak dipakai melatih | 6 dari 7 langsung diterima, 1 diminta ulang, tidak ada yang salah arti |
| Suara lain: 192 ucapan dari 4 suara buatan, dan 7 menit suara video | Semua ditolak |

**Belum diuji:** drone asli, papan ESP32 asli, radio, Hawkeye Box, dan orang lain yang sungguh mengucapkan perintah pilot.

## Dari mana angka mm dan derajat

**Meleset (mm)** = jarak ke samping antara garis tengah clip dan titik bidik bay saat clip menyentuh dinding bay. **Sudut (derajat)** = kemiringan muka clip terhadap dinding bay; menempel rata = 0°.

| Angka | Drone baru (`v17`) | Drone lama (`rekaman`) | Sumber |
|---|---|---|---|
| Titik bidik, yaitu tengah bay, dari garis tengah drone | ±48,6 mm | ±49,25 mm | CAD |
| Tengah magnet dari garis tengah drone | ±53,45 mm | ±49,25 mm | CAD |
| Jarak magnet ke clip | 4,3 mm | 4 mm | CAD |
| Dinding magnet di belakang kamera | 100,2 mm | 99,6 mm | CAD |
| Titik putar di belakang kamera | 122 mm | 120 mm | CAD |
| Jarak roda kiri dan kanan | 182 mm | 232 mm | CAD |
| Kecepatan roda penuh | Sekitar 272 mm/s, putar 74°/s (hitungan dari drone lama, gigi 20:24, ban 35 mm) | Sekitar 280 mm/s (210–340), putar 40–58°/s | Gerak lantai di rekaman drone lama. Kalibrasi roda mengukurnya lagi |
| Kamera | Sama | Tinggi 136 mm, tunduk 21,4°, sudut pandang 138° | CAD, rekaman |
| Muka clip Joyko No. 260 | Sama | 21 × 51 mm | Foto |
| Ketelitian posisi dari kamera | Sama | Jarak 5–10 mm, sudut 2–4,5° (beanbag jarak dekat: 6–10°) | Rekaman |

Batas supaya payload masih menempel, **hasil hitungan** kontak dan gaya magnet (`kontak.py`):

| Payload | Drone | Meleset saja | Sudut saja | Keduanya sekaligus |
|---|---|---|---|---|
| Kubus | baru | ±25 mm | −40° sampai +20° | ±15 mm dan ±15° |
| | lama | ±25 mm | −40° sampai +30° | ±20 mm dan ±20° |
| Bola | baru | ±25 mm | ±10° | ±7,5 mm dan ±10° |
| | lama | ±25 mm | ±15° | ±10 mm dan ±10° |
| Beanbag | baru | −7,5 sampai +25 mm | −40° sampai +15° | ±5 mm dan ±10° |
| | lama | −15 sampai +25 mm | ±20° | ±10 mm dan ±15° |

Tanda + berarti ke arah luar drone, untuk bay kiri maupun kanan. ±25 mm adalah tepi peta yang dihitung. Bola perlu didorong sekitar 0,25 detik sesudah mentok supaya duduk di magnet. Hitungan bola memakai tatakan bersisi lurus selebar 91 mm. Yang bulat, seperti di simulator pilot, lebih longgar: masuk sampai ±20°.

**Cara memastikannya dengan tangan** (drone mati): letakkan payload di tatakannya di mat, dorong dronenya sampai mentok, tahan sebentar, lalu tarik mundur. Ulangi dengan meleset 0, 5, 10, 15 mm, lalu dengan sudut 10, 20, 30°, masing-masing 3 kali. Catat nilai terbesar yang masih menempel 3 dari 3. Bila jauh lebih kecil dari tabel, latih ulang dengan angka asli.

## Syarat lulus di lab

| Tahap | Syarat |
|---|---|
| Sambung alat dan kalibrasi | Masing-masing 20 kali tanpa gagal: program dihentikan, roda diam di bawah 0,5 s. USB dicabut, kendali kembali ke pilot di bawah 1,5 s. Trainer dimatikan, pilot langsung memegang kendali. Kill switch menghentikan semua |
| Uji di mat, baling-baling dilepas | 27 dari 30 berhasil per jenis payload, tanpa sentuhan tangan |
| Misi penuh | Rata-rata 15 detik atau kurang per payload |

## Bila drone diubah

Ukuran drone ada di `DESAIN`, di awal `kontak.py`; arti tiap angka tertulis di atasnya.

| Perubahan | Yang dilakukan |
|---|---|
| Kecil: tengah bay bergeser sampai 5 mm, dinding magnet atau kamera sampai 15 mm, jarak roda tetap di 150–240 mm | Cukup kalibrasi roda dan bay |
| Gigi atau ban | Ganti `laju`, lalu `python sim.py pasang v17`, lalu kalibrasi roda |
| Lebih besar, jarak roda, atau magnetnya diganti | 1. Ganti angkanya |
| | 2. `python kontak.py` menghitung ulang batas menempel, sekitar 1 menit |
| | 3. `python sim.py pasang v17`, lalu `python sim.py uji` |
| | 4. Bila baris "dasar" di bawah 95%, jalankan `python sim.py latih` |

Sesudah itu kirim ke Jetson lewat `jalankan.bat` → 4. Angka pengemudi di Jetson ikut diganti, hasil kalibrasinya tidak. Jadi bila melatih ulang di Jetson, salin dulu `config.json`-nya ke laptop.

## Perintah untuk pengembang

Jalankan dari folder ini dengan Python yang dipasang `pasang.bat`: `.venv\Scripts\python`.

| Perintah | Gunanya |
|---|---|
| `python sim.py cek` | Cek cepat, beberapa detik. Jalankan sesudah mengubah program |
| `python cek_alur.py beanbag` | Cek halaman web, keamanan, dan suara, sekitar 1,5 menit. Perlu contoh suara pilot |
| `python sim.py uji` | Tabel 23 kondisi di atas, sekitar 2 menit |
| `python sim.py mata 4` | Uji lewat gambar. Lama, sebaiknya di Jetson |
| `python sim.py latih 4` | Latih ulang pengemudi 4 menit, sebaiknya di Jetson |
| `python suara.py cek` | Cek pengenal suara dengan contoh yang ada |
| `python pickup.py --video rekaman.mp4` | Lihat deteksi di rekaman kamera drone |
| `python pickup.py --simulator` | Payload di simulator pilot diambil program ini, sama dengan menu 8 |

**Cara `sim.py latih` belajar:**

1. Coba 56 set angka pada 35 misi. Tiga dari lima misi menaruh payload di pojok.
2. Beri nilai: rata-rata detik per payload, ditambah 6 detik tiap mengulang atau menyenggol. Yang gagal dihitung 60 detik.
3. Simpan yang terbaik, buat 28 set baru yang mirip, coba pada 60 misi lain. Ulangi sampai waktunya habis.
4. Pilih pemenang dari 300 misi baru.

Posisi mendarat, arah payload, kecepatan dan selisih roda, selip, keterlambatan video, kesalahan kamera, kuat magnet, dan gesekan lantai diacak tiap misi, supaya angkanya tetap cocok walau drone asli sedikit berbeda. `proses_belajar.html` memperlihatkan prosesnya dari nol.

Melatih ulang detektor (`detector.py latih`) butuh PyTorch dan gambar berlabel, yang tidak ada di sini karena memuat orang.

**Radio ELRS:** kanal 6 dan 7 dikirim bergiliran dengan kanal lain. Mode Hybrid hanya punya 6 tingkat nilai ditambah titik tengah, mode Wide 64 tingkat. Keduanya lulus di simulasi; Wide lebih halus. Mode hanya bisa diganti saat receiver mati.
