# Konteks proyek CHEETOBOT Line Follower

Ringkasan pekerjaan dan keputusan sampai 25 Desember 2026. Baca ini sebelum melanjutkan proyek. Cara pakai robot ada di `PANDUAN.md`.

## Status

| Bagian | Status |
|---|---|
| Kode robot v4.2 | Lolos compiler ESP32 (core 3.3.13) dan uji simulator. **Belum dicoba di robot sungguhan** |
| Simulator web | Selesai, satu file `index.html`, bisa dibuka tanpa internet |
| GitHub `eza65/LineFollower`, cabang `faris` | v4.2 dan simulator |
| Ukuran robot sebenarnya | **Belum diukur**. Semua hasil simulasi memakai perkiraan |

## Tujuan

Robot line follower untuk lomba. Robot harus menyelesaikan lintasan tanpa salah belok, dengan setelan yang mudah disesuaikan ke lintasan lain.

## Perangkat keras

- ESP32, OLED SSD1306 128×64, baterai LiPo 3S, 6 tombol pada satu pin ADC (GPIO 36).
- Tidak ada encoder, jadi robot tidak bisa mengukur jarak atau memetakan lintasan sendiri.
- Motor: kanan GPIO 17/18, kiri GPIO 4/16. OLED: SDA 21, SCL 22. Baterai: GPIO 13.
- 16 sensor lewat multiplexer CD4067: SIG 27, S0-S3 = 32, 33, 25, 26, EN 14.

**Bentuk deretan sensor (penting).** Diukur dari gambar PCB skala 1:1:

- **S5-S12** berjajar lurus di depan, jarak 10 mm.
- **S1-S4** dan **S13-S16** melengkung ke belakang sampai 5,2 cm. Lebar total 12,4 cm.
- Jadi garis melintang tidak pernah mengenai 16 sensor sekaligus. Pola simpang yang benar adalah S5-S12, bukan S1-S16.
- Kotak finish harus lebih panjang dari 6 cm supaya semua sensor mengenainya.

## Lintasan lomba

- Spanduk 500 × 400 cm, lebar garis 2 cm, kotak START dan FINISH 26 × 26 cm, titik CP berdiameter 7 cm.
- Panjang rute 2310 cm. Hasil susun ulang di simulator 2311 cm.
- Dua jalur yang sama, diputar 180°, untuk dua robot.
- Isinya: gelombang (resistor), garis putus-putus, dioda, huruf-huruf bersudut siku dan lancip, lengkungan kecil (induktor), dan dua lingkaran (trafo).
- Bagian tersulit: huruf T, I, dan K. Garisnya berjarak 8-10 cm, lebih sempit dari deretan sensor.

## Riwayat versi

| Versi | Perubahan utama |
|---|---|
| v3.9 | Versi awal. Tidak ada perintah arah per simpang, dan simpang terlewat saat robot kencang |
| v4.0 | Aksi Simpang per checkpoint (AUTO, LURUS, KIRI, KANAN). Batas tetap 25 ms diganti Baca Simpang. **Jangan dipakai**: masih menganggap deretan sensor lurus |
| v4.1 | Disesuaikan dengan sensor melengkung. Robot tidak lagi tertarik ke cabang samping. Belok Siku diperbaiki |
| v4.2 | **Ingat Belok**: robot tidak lagi berbalik arah di sudut lancip |

### Akar masalah yang ditemukan

1. **Tertarik ke cabang samping (v3.9, v4.0).** Sensor lengkung masih melihat cabang yang sudah dilewati. Perbaikan: selama garis terlihat di S6-S11, sensor lengkung tidak ikut menghitung posisi.
2. **Berbalik arah di huruf K (v4.1).** Saat garis depan habis, arah putar diambil dari sensor lengkung yang melihat garis tetangga, lalu Belok Spontan mengunci arah itu sampai 0,4 detik. Perbaikan: arah diambil dari sisi tempat garis melebar di S5-S12 sesaat sebelumnya, dan robot berputar di tempat bila garis hilang total.

## Hasil simulasi

Lintasan lomba, 400 lari per versi, masing-masing dengan setelan terbaiknya:

| | v4.1 | v4.2 |
|---|---|---|
| Finish tanpa berbalik | 16% | 90% |
| Finish, sempat berbalik | 76% | 2% |
| Gagal | 8% | 8% |
| Waktu lari yang mulus | 41,1 detik | 37,3 detik |

Jalan pintas lewat garis tengah huruf A pertama (7 checkpoint), 200 lari:

| | Berhasil | Waktu |
|---|---|---|
| Tanpa checkpoint | 186 dari 200 | 37,2 detik |
| Dengan jalan pintas | 173 dari 200 | 36,9 detik |

Bila ukuran robot meleset dua kali lebih besar, hasilnya 164 berbanding 127 dari 200. **Keputusan: tanpa checkpoint untuk lintasan ini.** Aturan lomba soal jalan pintas juga belum dicek.

## Simulator

Kode v4.2 asli dikompilasi ke WebAssembly, lalu dijalankan dengan fisika robot dua roda.

- **Ditiru:** respons motor, ban selip, derau sensor, waktu baca sensor.
- **Tidak ditiru:** permukaan bergelombang, cahaya luar, getaran.
- **Fitur:** ganti, gambar, atau unggah lintasan; setel otomatis; uji 20 kali; cari jalur dan buat checkpoint; salin setelan.
- Kode robot tertanam di dalam simulator. Kalau `.ino` diubah, mesin simulator harus dikompilasi ulang.
- Lintasan buatan sendiri tersimpan di browser masing-masing.

Ukuran robot yang dipakai (perkiraan):

| Ukuran | Nilai |
|---|---|
| Kecepatan motor penuh | 180 cm/detik |
| Jarak antar roda | 13 cm |
| Poros roda ke S8/S9 | 12,5 cm |
| Respons motor | 45 ms |
| Cengkeraman ban | 1 |
| Waktu baca ADC | 60 µs |

GPU tidak dipakai, karena kode robot asli tidak bisa berjalan di sana. Pencarian setelan memakai beberapa inti prosesor.

## Keputusan dan aturan kerja

- Commit GitHub atas nama pemilik proyek, tanpa co-author dan tanpa watermark alat bantu.
- Salinan untuk GitHub memakai teks isian untuk nama Wi-Fi, sandi Wi-Fi, dan sandi OTA, karena repositorinya publik.
- Angka keberhasilan harus dari ratusan lari. Uji 20 lari pernah menyesatkan: 19 dari 20 ternyata sekitar 80% pada 300 lari.

## Yang belum selesai

- [ ] Ukur robot, isi ke simulator, lalu cari setelan ulang
- [ ] Coba v4.2 di robot sungguhan, mulai dari Speed Lurus 60-70
- [ ] Unggah v4.2 dan simulator ke cabang `faris`
- [ ] Ganti sandi OTA. Sandi lama terlihat publik di cabang `main`, file `CHEETOBOT_LineFollower_v3_7.ino`
- [ ] Cek aturan lomba soal jalan pintas

Masalah yang diketahui: di simulasi, sekitar 7-8% lari di lintasan lomba masih gagal, tersebar di huruf A, trafo, dan garis menuju finish.

## Isi berkas

| Berkas | Isi |
|---|---|
| `CHEETOBOT_LineFollower_v4_2/` | Kode robot (`.ino` dan `RobotTypes.h`) |
| `simulator-cheetobot/index.html` | Simulator web |
| `PANDUAN.md` | Cara memasang, menyetel, dan menguji |
| `KONTEKS.md` | Dokumen ini |
