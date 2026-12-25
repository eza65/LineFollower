# Panduan CHEETOBOT Line Follower v4.2

Panduan memasang kode, mencari setelan di simulator, dan menyiapkan robot untuk lomba.

- [1. Upload kode](#1-upload-kode)
- [2. Bersihkan setelan lama](#2-bersihkan-setelan-lama)
- [3. Cek robot](#3-cek-robot)
- [4. Ukur robot](#4-ukur-robot)
- [5. Cari setelan di simulator](#5-cari-setelan-di-simulator)
- [6. Masukkan setelan ke robot](#6-masukkan-setelan-ke-robot)
- [7. Uji di lintasan](#7-uji-di-lintasan)
- [8. Memakai checkpoint](#8-memakai-checkpoint)
- [9. Hari lomba](#9-hari-lomba)

## 1. Upload kode

1. Di Arduino IDE, pasang board **esp32 by Espressif** versi 3.x.
2. Pasang library **Adafruit GFX** dan **Adafruit SSD1306**.
3. Buka `CHEETOBOT_LineFollower_v4_2.ino`. `RobotTypes.h` harus berada di folder yang sama, dan nama folder harus sama dengan nama file `.ino`.
4. Kalau memakai salinan dari GitHub, isi dulu `WIFI_SSID`, `WIFI_PASSWORD`, dan `OTA_PASSWORD` di bagian atas file.
5. Pilih board **ESP32 Dev Module** dan port-nya, lalu Upload.

## 2. Bersihkan setelan lama

1. **SISTEM > Reset Setting**. Indeks yang tersimpan tidak terhapus.
2. **LOMBA > Checkpoint 1-20**: matikan semua CP lama. Reset Setting tidak menghapusnya, dan CP lama bisa membuat robot salah belok.
3. **TUNING > Lebar Garis**: Garis (mm) **20**, Sensor (mm) **10**. Nilai ini juga tidak ikut di-reset.

## 3. Cek robot

1. **TES > Tes Motor** dengan roda diangkat. Tahan tombol atas: kedua roda harus berputar maju. Tahan tombol kanan: roda kiri maju, roda kanan mundur.
2. **SENSOR > Kalibrasi**. Tekan OK, lalu geser semua sensor melewati garis dan lantai selama 5 detik. Hasilnya harus **16/16**.
3. **SENSOR > Lihat Sensor**. Garis di sisi kiri robot harus menyalakan **S1** (di PCB tertulis S0).

## 4. Ukur robot

| Yang diukur | Caranya |
|---|---|
| Jarak antar roda | dari tengah ban kiri ke tengah ban kanan |
| Poros roda ke S8/S9 | dari poros roda ke sensor paling depan |
| Kecepatan motor penuh | jalankan di garis lurus 1 meter dengan Speed Lurus 100, rekam dengan HP |

Rumus: **kecepatan penuh (cm/detik) = 255 ÷ waktu tempuh 1 meter (detik)**.
Contoh: 1,6 detik berarti sekitar 159 cm/detik. Ukur saat robot sudah melaju, bukan dari posisi diam.

## 5. Cari setelan di simulator

1. Buka `simulator-cheetobot/index.html` di browser laptop. Tidak perlu internet.
2. Pilih lintasan, gambar sendiri, atau unggah fotonya lewat **Lintasan baru**. Tandai **Start** dan **Finish**.
3. Isi **Ukuran robot** dengan hasil langkah 4.
4. Tunggu **Setel otomatis** selesai. Untuk hasil terbaik, pilih lama mencari 3 menit.
5. Tekan **Uji 20 kali** untuk melihat seberapa konsisten.
6. Tekan **Salin setelan**. Letak menunya ikut tersalin.

Hasil simulator adalah titik awal. Permukaan bergelombang, cahaya luar, dan getaran tidak ditiru.

## 6. Masukkan setelan ke robot

Setelan berikut dicari untuk lintasan lomba 500 × 400 cm dengan **ukuran robot perkiraan**. Ganti dengan hasil simulator setelah robot diukur.

| Menu | Isi |
|---|---|
| TUNING > PID | Kp 21, Ki 0, Kd 2,5 |
| TUNING > Speed & Gain | Speed Lurus 100, Slow Belok 50, Speed Maks 240, Speed Min -140 |
| TUNING > Respons Belok | Belok Spontan ON, Sensor Tepi 6, PWM Luar 70, PWM Dalam -40, Kp Boost 20, Ingat Belok ON |
| TUNING > Lintasan | Tahan Lurus 200, Belok Siku OFF |
| TUNING > Zona Lurus | 20 |
| LOMBA > Finish Warna | Stop Warna HITAM |

Setelah itu simpan: **INDEKS > pilih nomor kosong > Simpan ke sini**.

## 7. Uji di lintasan

1. Turunkan **Speed Lurus** ke 60-70, lalu tekan **START**. Menekan tombol apa pun saat robot jalan akan menghentikannya.
2. Kalau berhasil 5 kali berturut-turut, naikkan 5-10, sampai angka dari simulator.
3. Simpan ke indeks setiap kali mendapat setelan yang bagus.
4. Ubah **satu angka saja** setiap kali mencoba.

| Gejala | Yang diubah |
|---|---|
| Goyang kiri-kanan di garis lurus | turunkan Kp 2, atau naikkan Kd 0,3 |
| Melebar atau keluar di tikungan | turunkan Speed Lurus atau Slow Belok |
| Putaran di sudut kebablasan | turunkan PWM Luar 5-10 |
| Berhenti di celah garis putus | naikkan Tahan Lurus 50 |
| Selalu menarik ke satu sisi | turunkan Gain roda yang lebih kencang 1-2% |
| Aneh di sudut lancip | matikan Ingat Belok untuk membandingkan dengan perilaku v4.1 |

## 8. Memakai checkpoint

Checkpoint (CP) menghitung simpang secara berurutan dan memberi arah di tiap simpang. Pakai hanya kalau robot memang salah pilih jalan. Untuk lintasan lomba 500 × 400 cm, hasil terbaik justru **tanpa checkpoint**.

**Cara otomatis:** di simulator, tekan **Cari jalur dan buat checkpoint**, lalu **Salin setelan**.

**Cara manual:** **LOMBA > Checkpoint 1-20 > pilih CP**, nyalakan CP Aktif, atur Mode Pola ke RENTANG, lalu isi:

| Bentuk simpang | Rentang Awal | Rentang Akhir |
|---|---|---|
| Perempatan atau pertigaan T | 5 | 12 |
| Cabang kiri | 5 | 8 |
| Cabang kanan | 9 | 12 |

| Aksi Simpang | Arti |
|---|---|
| AUTO | hanya dihitung, robot memilih sendiri |
| LURUS | jalan terus melewati simpang |
| KIRI / KANAN | maju sebentar, lalu putar sampai garis tujuan tertangkap |

Penyetelan ada di **LOMBA > Setelan Aksi**:

| Gejala | Solusi |
|---|---|
| Kembali ke garis lama atau malah lurus | naikkan Maju Belok 10 ms (bawaan 50) |
| Berputar kelewatan | turunkan Maju Belok 10 ms |
| CP terhitung sebelum sampai | naikkan Baca Simpang ke 2 |

- Sudut 90° juga terbaca sebagai cabang, jadi ikut dihitung kalau polanya cocok.
- Kalau satu simpang terlewat, semua CP sesudahnya ikut meleset.
- CP yang menjadi **Finish CP** tidak menjalankan aksi.

## 9. Hari lomba

- [ ] Baterai 3S terisi penuh
- [ ] Ban bersih
- [ ] Kalibrasi ulang sensor di arena, karena cahayanya berbeda
- [ ] CP lama sudah mati, atau CP yang benar sudah aktif
- [ ] Indeks yang benar sudah dipakai
- [ ] Wi-Fi di mode AUTO (mati sendiri saat robot lari)
- [ ] Satu kali lari percobaan pelan sebelum lari sungguhan
