# Catatan teknis

Untuk yang ingin memahami, menguji, atau mengembangkan programnya. Cara memasang ada di [README](../README.md), cara menyambung alat di [SETUP](SETUP.md).

## Cara kerjanya

| Bagian | Tugas | Dilatih dengan |
|---|---|---|
| Detektor clip (`detector.py`): jaringan kecil khusus, 0,76 juta parameter | Menemukan binder clip dan 4 sudutnya | 2.875 gambar dari kamera drone tim dan rekaman arena 2026. Sebagian lantainya digambar ulang menjadi karpet dengan silang lakban, sebagian diberi tatakan kosong |
| Pengukur posisi (`kamera.py`) | Mengubah 4 sudut menjadi jarak, simpangan (mm), dan kemiringan (derajat). Gerak drone dibaca dari tekstur lantai, juga saat drone sedikit terangkat atau miring. Yang tidak dipakai karena jaraknya bisa meleset 30%: clip yang terpotong tepi kiri atau kanan gambar, dan hitungan yang clip-nya condong lebih dari 15° | Tidak dilatih, dihitung dari ukuran clip dan kamera |
| Pengemudi (`kendali.py`), 19 angka | Memilih jalur dan mengemudikan roda sampai clip lurus dengan magnet | Simulasi dengan kondisi acak (`sim.py`) |
| Warna payload | Membedakan hijau dan merah dari kain tepat di bawah clip. Lantai merah di kiri dan kanannya diperhitungkan | Tidak dilatih, batasnya diukur dari foto arena 2026 dan rekaman tim |
| Pengenal bentuk (`bentuk.py`) | Membedakan beanbag, bola, dan kubus di belakang clip, supaya pilot yang mendarat di tempat yang salah diperingatkan | Potongan rekaman tim, dan gambar buatan dengan warna, bungkus, cahaya, dan latar acak. Gambar dari simulator pilot tidak ikut dilatihkan |
| Misi (`kendali.py`, `atur.html`) | Menyusun urutan dari kombinasi meja saji, menentukan dua payload berikutnya dan bay-nya, dan mencatat mana yang sudah dijatuhkan | Tidak dilatih. Kombinasinya diisi tim di awal ronda |
| Pengenal suara (`suara.py`) | Mengenali perintah pilot dan menolak suara lain, tanpa internet | Contoh suara pilot sendiri |

Pengemudi di simulasi dan di drone adalah **berkas yang sama**.

**Sekali trainer, dua payload:**

1. **Baca misinya.** Dua meja dikerjakan bersamaan, yang sewarna dulu. Tiap bay punya tahapnya sendiri: ambil beanbag, jatuhkan, ambil lanjutannya (kubus atau bola), taruh di meja saji. Yang diambil sekarang mengikuti tahap bay yang kosong.
2. **Periksa tempatnya.** Bentuk payload di depan drone dikenali dari beberapa gambar, biasanya 2–3. Bila bukan yang diminta misi, drone tidak bergerak dan pilot diperingatkan. Trainer yang ditekan lagi dalam 8 detik tetap mengambilnya. Bila bentuknya belum jelas sesudah 1,5 detik (3 detik bila drone baru saja mendarat), drone mulai mendekat sambil terus memeriksa.
3. **Pilih payload dan jalurnya.** Program menghitung jalur tiap payload yang terlihat, lalu jalur payload kedua dari tempat drone berada sesudah yang pertama, dengan tatakan yang sudah kosong sebagai halangan. Yang dipakai pasangan dengan jumlah waktu paling singkat.
4. **Cari dulu bila belum semuanya terlihat.** Drone berputar di tempat mendarat, paling lama satu putaran. Payload yang keluar dari gambar tetap diingat letaknya dari gerak lantai. Yang tidak ditemukan dilewati. Bila yang terlihat ternyata bukan yang diminta misi, drone berhenti dan pilot diperingatkan.
5. **Ambil berurutan** dengan langkah di bawah. Payload kedua hanya menyusul bila yang pertama berhasil. Beanbag yang warnanya lain tidak pernah menjadi sasaran, hanya halangan.
6. **Majukan tahapnya** begitu payloadnya dilepas di udara. Yang dilepas selagi drone di lantai harus diambil lagi. Sesudah kedua bay selesai, pasangan meja berikutnya dimulai.

**Bay mana yang sudah kosong** tidak terlihat oleh kamera: bola dan kubus yang menempel ada di luar gambarnya, beanbag hanya kadang tampak. Jadi program mengetahuinya dari sakelar magnet, lewat simulator atau radio yang tersambung USB ke laptop. Tanpa itu ia menebak dari tempat drone mendarat berikutnya, dan tombol tahap di panel **Misi** untuk membetulkannya.

**Radio asli.** Sambungannya satu arah, jadi program tidak tahu letak sakelar trainer. Drone dianggap baru mendarat bila lantai di gambar bergerak lebih dari 3 detik tanpa perintah roda dan tanpa payload terlihat, lalu diam di depan payload. Sejak itu perintah roda dikirim terus, dan radio baru meneruskannya saat sakelar dinyalakan. Bila gerak drone tidak lagi cocok dengan perintahnya, berarti pilot mengambil alih, lalu program berhenti. Cara ini bisa dimatikan di panel **Misi**.

**Urutan satu pickup:**

1. **Rencanakan.** Program menghitung apakah langsung maju akan berakhir lurus, dengan batas yang lebih ketat daripada di gerbang (langkah 3). Bila tidak, ia membandingkan sampai 40 jalur: mundur sedikit atau tidak, putar, jalan ke titik di depan clip, luruskan arah, lalu maju. Jalur yang menyenggol payload mana pun dibuang, lalu yang tercepat dipakai.
2. **Ambil posisi.** Payload boleh keluar dari gambar. Posisinya tetap diikuti dari gerak lantai.
3. **Gerbang.** Tepat sebelum clip hilang di bawah kamera, program memperkirakan posisi saat menyentuh. Ia hanya mendorong bila clip-nya terlihat lagi sesudah mengambil posisi, dan perkiraannya meleset kurang dari 10 mm dan 17°. Ia juga menghitung letaknya saat ujung batang penuntun baru sampai di payload, 17 cm sebelum dinding magnet: di situ kubus bisa tersenggol jatuh dari tatakannya. Bila tidak lurus, ia mengambil posisi lagi tanpa menyentuh.
4. **Dorong** sampai drone tertahan, tanpa melihat clip. Tatakannya diam di mat, jadi begitu payload mentok ke dinding magnet, drone tidak bisa maju lagi. Bila gerak lantai tidak terbaca atau tatakannya ikut terdorong, dorongan berhenti sekitar 6 cm sesudah perkiraan titik sentuh.
5. **Periksa.** Mundur sampai payload yang tertinggal pasti terlihat. Payload dan clip ikut drone, tatakannya tetap di mat. Bila clip masih terlihat di sebagian besar gambar selama mundur, ulangi, maksimal 3 sentuhan. Yang dihitung hanya kotak yang warnanya sama dengan clip yang tadi dituju, karena bagian dalam tatakan kosong kadang mirip clip. Sekali dua kali terlihat juga belum dihitung, misalnya lengan silang lakban. Kubus atau bola yang terguling sampai clip-nya tertutup tidak ketahuan, jadi lihat videonya sebelum terbang.

Roda berhenti sendiri bila gambar hilang atau membeku, halaman web ditutup, clip hilang 0,5 detik, roda tidak bergerak 1 detik, atau 60 detik terlewati.

## Hasil uji

Semua ini hasil simulasi, rekaman, dan uji meja, **bukan janji hasil di lapangan**. Kekuatan magnet, massa payload, tenaga roda, dan gesekan masih anggapan. Tatakan yang diam di mat dan kecepatan roda diambil dari rekaman kamera drone lama.

**Pengemudi**, 300 misi acak per baris (`sim.py uji`). "Sekali jalan" berarti menempel di sentuhan pertama tanpa mengulang:

| Kondisi | Sekali jalan | Berhasil | Menyenggol payload | Waktu tengah | 90% selesai dalam |
|---|---|---|---|---|---|
| Dasar (payload acak) | 99% | 100% | 0% | 6,4 s | 8,0 s |
| Beanbag | 100% | 100% | 0% | 6,2 s | 7,4 s |
| Bola | 100% | 100% | 0% | 6,2 s | 7,3 s |
| Kubus | 100% | 100% | 0% | 7,2 s | 8,6 s |
| **Payload di pojok gambar** | 100% | 100% | 1% | 6,7 s | 8,2 s |
| **Payload di pojok, drone sudah dekat** | 99% | 99% | 1% | 7,0 s | 8,6 s |
| Dua payload berturut-turut | 99% | 100% | 0% | 7,0 s | 9,0 s |
| Payload lebih miring (sebaran 15°) | 99% | 100% | 0% | 6,7 s | 8,3 s |
| Mendarat meleset 25 cm | 100% | 100% | 0% | 6,6 s | 8,2 s |
| Beanbag, sudut terbaca 3x lebih goyang | 100% | 100% | 0% | 6,7 s | 8,7 s |
| Batas magnet 3/4 dari hitungan | 97% | 99% | 0% | 6,5 s | 8,1 s |
| Batas magnet separuh hitungan | 92% | 98% | 0% | 6,6 s | 8,4 s |
| Tatakan licin, ikut terdorong | 99% | 100% | 0% | 6,8 s | 8,4 s |
| Bola di tatakan tim yang sekarang, 94,4 mm | 99% | 100% | 0% | 6,2 s | 7,3 s |
| Lantai polos, 80% gerak lantai tidak terbaca | 99% | 100% | 0% | 6,8 s | 8,4 s |
| Roda hanya bisa nyala/mati | 96% | 98% | 3% | 6,5 s | 8,0 s |
| ELRS mode Hybrid (kanal hanya 7 tingkat) | 97% | 98% | 2% | 6,4 s | 8,0 s |
| Keterlambatan 0,4–0,6 s | 98% | 100% | 0% | 6,9 s | 8,6 s |
| Roda separuh lebih lambat | 99% | 100% | 1% | 10,9 s | 14,5 s |
| Roda 1,5x lebih cepat | 99% | 99% | 0% | 5,9 s | 7,2 s |
| Roda seret, perintah kecil tidak menggerakkan drone | 98% | 99% | 0% | 6,5 s | 8,0 s |
| **Roda belum dikalibrasi** | 84% | 86% | 20% | 6,6 s | 9,3 s |
| Drone lama (`rekaman`) | 100% | 100% | 0% | 6,4 s | 8,0 s |

Semua baris dihitung sesudah kalibrasi roda, kecuali **Roda belum dikalibrasi**. Baris itu yang paling jelek, jadi kalibrasi dulu; halaman web mengingatkan bila belum. Kalibrasi juga mengukur seberapa cepat roda menyusul perintah, dan seberapa menyerong drone saat diminta lurus, lalu program memperhitungkannya.

Payload biasa: drone tidak mundur melewati tempat mendaratnya. Payload di pojok: kadang ia mundur dulu, paling jauh 20 cm.

**Lewat gambar dan program misi yang sebenarnya** (`sim.py mata 4`), termasuk kalibrasi roda lebih dulu, 7–8 pickup per baris:

| Payload | Sekali jalan | Berhasil | Menyenggol payload | Waktu tengah | 90% selesai dalam |
|---|---|---|---|---|---|
| Kubus | 100% | 100% | 0% | 8,8 s | 15,1 s |
| Bola | 100% | 100% | 0% | 7,0 s | 8,8 s |
| Beanbag | 100% | 100% | 0% | 6,0 s | 7,4 s |
| Kubus di pojok | 100% | 100% | 0% | 7,2 s | 8,8 s |
| Bola di pojok | 100% | 100% | 0% | 6,9 s | 9,5 s |
| Beanbag di pojok | 100% | 100% | 0% | 8,4 s | 10,6 s |

**Di simulator pilot 3D**, lewat menu 8. Program melihat gambar FPV dari [simulator pilot](https://github.com/alviiaannnn/safmc2027-simulator), lengkap dengan silang lakban di bawah payload, lalu mengemudikan rodanya. Gambar dari simulator tidak pernah dipakai melatih detektor atau pengemudi. Drone ditaruh di 30 tempat acak di tengah zona, bergeser sampai 20 cm ke tiap arah dan menghadap ke mana saja, lalu trainer ditekan sekali. Laptopnya i3 generasi 11 yang sekaligus menjalankan simulatornya (7–16 gambar per detik):

| Payload | Kedua payload terambil | Waktu tengah untuk dua payload | Paling lama |
|---|---|---|---|
| Beanbag, merah di bay kanan dan hijau di bay kiri | 10 dari 10 | 17 s | 20 s |
| Bola | 10 dari 10 | 18 s | 23 s |
| Kubus | 10 dari 10 | 21 s | 28 s |

- **Laptop yang sengaja dilambatkan**, 4–6 gambar per detik: 11 dari 11. Selama program mengemudi, waktu di simulator menunggu gambarnya selesai diproses, jadi drone hanya bergerak lebih pelan.
- **Warna beanbag** di gambar simulator selalu terbaca benar. Versi sebelumnya salah pada 4–10% bacaan, kebanyakan merah terbaca hijau.
- **Dengan magnet dimatikan**, payload pasti tertinggal. Beanbag selalu dilaporkan tertinggal (6 dari 6 dorongan). Kubus dan bola sering terguling sampai clip-nya tertutup, lalu dilaporkan berhasil.
- **Bola** juga masuk dengan tatakan tim yang sekarang, karena program datang cukup lurus. Tatakan itu terjepit bila drone miring lebih dari sekitar 10°, misalnya saat pilot mengambil sendiri. Tatakan bulat 91 mm masuk sampai ±20°.

**Misi ronda** dari kombinasi enam meja sampai semuanya selesai. Pilot tiruannya hanya terbang, mendarat, menekan trainer, dan melepas payload. Kadang ia sengaja mendarat di tempat yang salah:

| Yang diuji | Ronda tanpa kesalahan | Trainer | Salah tempat yang diperingatkan |
|---|---|---|---|
| Di simulator pilot 3D, program melihat gambar FPV-nya | 4 dari 4, masing-masing 3,5–4 menit tanpa pelanggaran | 32 kali, tidak ada yang mengulang | 6 dari 6 |
| Sama, dengan letak drop dan kombinasi yang diacak penuh | 4 dari 4, masing-masing sekitar 4 menit tanpa pelanggaran | 31 kali, tidak ada yang mengulang | 8 dari 8 |
| Sama, di labirin acak | 4 dari 4, masing-masing sekitar 4 menit tanpa pelanggaran | 29 kali, 1 mengulang | 5 dari 6 |
| Simulasi cepat, tombol T (`sim.py misi 40`) | 40 dari 40 | 414 kali, 2 di antaranya mengulang | 90 dari 90 |
| Simulasi cepat, radio asli dengan kabel USB | 40 dari 40 | 412 kali, tidak ada yang mengulang | 91 dari 91 |
| Simulasi cepat, radio asli tanpa kabel | 40 dari 40 | 303 kali, tidak ada yang mengulang | 44 dari 44 |

- Di simulator 3D laptopnya dua kali tersendat sampai 2 gambar per detik, lalu program berhenti dengan "Video hilang, ambil alih". Sekali kedua payloadnya sudah menempel, sekali T harus ditekan lagi.
- Tempat bola dan kubus dikenali dalam 5 detik di 63 dari 64 pendaratan dengan letak drop acak, di 30 dari 32 di labirin acak, dan di 31 dari 32 dengan letak buku aturan. Kalau bentuknya belum jelas, T tetap jalan dan program percaya pada pilot.
- Di labirin acak, satu kali salah tempat tidak diperingatkan karena di depan drone hanya ada tatakan kosong. Programnya berputar mencari, melihat kubus, lalu hanya menulis "Payload hijau tidak ditemukan". Itu sudah dibetulkan: begitu payload yang salah terlihat, drone berhenti dan pilot diperingatkan.
- Di simulasi cepat bentuk payload tidak dibaca dari gambar, tetapi satu dari sepuluh bacaannya sengaja dibuat salah.
- Tanpa kabel, isi bay ditebak dari tempat mendarat. Karena itu dua beanbag sewarna dianggap dijatuhkan sekaligus, dan salah tempat tidak selalu bisa ketahuan sesudah membawa merah dan hijau. Di uji ini pilotnya menyesuaikan diri dengan kedua batas itu.
- **Pengenal bentuk** di potongan rekaman tim yang tidak dilatihkan, satu gambar saja: beanbag 267 dari 273, bola 22 dari 23, kubus 56 dari 56. Keputusannya dijumlah dari beberapa gambar, biasanya 2–3: benar di semua 332 awal yang dicoba dari rekaman tim, dan di semua 293 dari simulator pilot. Bola dan kubus di rekaman itu merah; warna lain hanya dilatih dari gambar buatan.

**Trainer**, dua payload sekali tekan, 1.800 misi acak. Tiap angka dari 400 kali trainer: separuhnya ditekan di layar (T), separuhnya lewat radio asli yang sakelarnya tidak terlihat program; hasil keduanya setara. Lewat program misi yang sebenarnya, tetapi letak clip diambil dari simulasi, bukan dari gambar (`sim.py oto 60 15` mengulang sebagian, di 15 gambar per detik):

| Payload | 25 gambar per detik | 15 | 10 |
|---|---|---|---|
| Beanbag | 400 | 399 | 399 |
| Bola | 400 | 400 | 400 |
| Kubus | 397 | 395 | 398 |

- Tabel ini diukur sebelum misi ronda ditambahkan. Sesudahnya dicek ulang 480 kali di 25 gambar per detik: 478 berhasil, dua yang gagal keduanya kubus.
- Waktu tengah untuk dua payload 13–18 detik di 25 gambar per detik, sampai 17–23 detik di 10.
- Kubus paling sering gagal. Di 100 misi lain hasilnya 97%, jadi anggap 97–99%.
- Bay beanbag selalu benar. Yang gagal kebanyakan tersangkut payload lain di jalan, lalu program berhenti dan menyerahkan ke pilot.
- Paling banyak 2 dari 360 kali catatannya salah, misalnya kubus yang terguling ditulis "Berhasil" karena clip-nya tidak terlihat lagi. Lihat videonya sebelum terbang.
- Di bawah 10 gambar per detik kalibrasi roda bisa menolak, dan tanpa kalibrasi itu trainer lewat radio asli tidak aktif. Untuk misi usahakan 15 atau lebih, supaya masih ada sisa bila komputernya tersendat.
- Drone 3 payload, tiga sekali tekan: beanbag 30 dari 30, bola 30 dari 30, kubus 27 dari 30, waktu tengah 24–29 detik. Di simulator pilot, lewat gambar FPV-nya: 10 dari 10 kubus, 30–34 detik. Belum dicoba dengan drone sungguhan.
- Di drone 3 payload, clip di bay samping yang kurang dari 14,5 cm di depan kamera terbaca miring 23–50° di simulator pilot, jadi bacaan itu tidak dipakai.
- Lewat gambar tiruan (`sim.py oto_gambar 3`): 36 dari 36, setengahnya lewat radio asli.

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
| Halaman web dari awal sampai dua payload sekali trainer, misi ronda, peringatan salah tempat, dan radio tiruan lewat USB, di laptop | Lulus. Di Jetson baru versi sebelumnya |
| Misi penuh lewat perintah suara (hasil pengenal disuntikkan), 12 misi dua beanbag | 12 dari 12 warna dan bay-nya benar. Tujuh kali pilot perlu mengarahkan drone lalu mengulang perintah |
| Menunggu sakelar trainer di radio asli, diuji dengan enam rekaman terbang tim (8 menit, trainer tidak pernah dinyalakan) | Tidak pernah mengira payload sudah terambil. "Siap" hanya muncul sesudah drone terbang lalu mendarat di depan payload |
| Batal, trainer dimatikan di tengah jalan, halaman ditutup saat bergerak, permintaan yang salah | Roda netral, lulus |
| Gambar kamera membeku saat roda bergerak | Roda netral dalam 0,3 s |
| Galat buatan di program saat roda bergerak | Roda netral, program mulai lagi sendiri dalam 1 detik, dan trainer berikutnya berhasil. Tahap misinya tidak hilang |
| Rekaman kamera drone di Jetson, versi sebelumnya | 26–30 gambar per detik |
| Rekaman kamera drone di laptop i3 generasi 11, versi sebelumnya | 18–20 gambar per detik |
| Program ESP32 dengan papan tiruan (kode yang sama, tanpa alat) | Program macet: roda netral 0,29 s. Data USB berhenti: netral 0,18 s, lalu kendali kembali ke pilot pada detik ke-1 |
| Warna beanbag, 1.067 clip di foto arena 2026, diperiksa dengan mata | 99% benar per gambar. Versi sebelumnya 95% |
| Perintah suara pilot, ucapan yang tidak dipakai melatih | 6 dari 7 langsung diterima, 1 diminta ulang, tidak ada yang salah arti |
| Suara lain: 192 ucapan dari 4 suara buatan, dan 7 menit suara video | Semua ditolak |

**Belum diuji:** drone asli, papan ESP32 asli, radio (termasuk sakelar trainernya, dan kabel USB-nya ke laptop selagi trainer dipakai), Hawkeye Box, bola dan kubus dengan warna yang dipakai di lomba, dan orang lain yang sungguh mengucapkan perintah pilot.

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
| `python sim.py cek` | Cek cepat, sekitar setengah menit. Jalankan sesudah mengubah program |
| `python cek_alur.py` | Cek halaman web, misi, dan keamanan, sekitar 1,5 menit. `cek_alur.py suara` juga menguji perintah suara; perlu contoh suara pilot |
| `python sim.py misi 14` | Ronda penuh dari kombinasi acak, tiga cara mengetahui isi bay, sekitar 1 menit. Pilotnya kadang sengaja salah tempat |
| `python sim.py misi 10 15 tiga` | Sama, untuk drone 3 payload. Kata `tiga` juga bisa ditaruh di belakang `uji 60`, `mata 4`, dan `oto 12 25` |
| `python sim.py uji` | Tabel 23 kondisi di atas, sekitar 2 menit |
| `python sim.py mata 4` | Uji satu payload lewat gambar, sekitar 5 menit |
| `python sim.py oto` | Uji trainer 480 kali: dua payload sekali tekan, juga seperti lewat radio asli. Sekitar 1,5 menit. `oto 40 10` = pada 10 gambar per detik |
| `python sim.py oto_gambar 3` | Sama, tetapi clip dan lantainya dibaca dari gambar. 36 kali, sekitar 7 menit |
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

Melatih ulang detektor (`detector.py latih`) dan pengenal bentuk (`bentuk.py latih`) butuh PyTorch dan gambar berlabel, yang tidak ada di sini karena memuat orang.

**Radio ELRS:** kanal 6 dan 7 dikirim bergiliran dengan kanal lain. Mode Hybrid hanya punya 6 tingkat nilai ditambah titik tengah, mode Wide 64 tingkat. Keduanya lulus di simulasi; Wide lebih halus. Mode hanya bisa diganti saat receiver mati.
