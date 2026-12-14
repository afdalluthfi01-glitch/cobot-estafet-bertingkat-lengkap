# Simulasi Cobot Estafet Bertingkat 2 Level dengan Dua Robot Niryo Ned pada Webots Simulator
Repository penugasan mata kuliah Pemodelan Robotika (Tugas 4 — Pertemuan 14) untuk simulasi kolaborasi dua robot manipulator estafet bertingkat.

![Demo Simulasi Serah-Terima Bertingkat](media/serah_terima_bertingkat.jpg)

Repository ini berisi implementasi simulasi sistem **Cobot Estafet Bertingkat 2 Level** menggunakan dua unit robot manipulator 6-DOF **Niryo Ned** (`NED_A` di lantai bawah dan `NED_B` di podium lantai atas) pada simulator **Webots R2025a** dengan pemodelan kinematika mandiri berbasis *Standard Denavit-Hartenberg (DH)*, *Geometric Jacobian* 6-DOF, *Inverse Kinematics* numerik (*Damped Least Squares*), koordinasi `customData`, serta deteksi kegagalan genggaman (*fail-safe*).

## Identitas Kelompok

- Afdal Luthfi (26/589503/SPA/01243)
- Rafael Andika Radya Hadi Kusuma (26/591157/PPA/07434)

## Deskripsi Singkat

![Tampilan Atas Tata Letak 4 Zona Simulasi](media/tampak_atas_4_zona.jpg)

Program terdiri dari berkas dunia simulasi Webots (`estafet_ned_bertingkat_lengkap.wbt`) dan satu controller Python terpadu (`Estafet_bertingkat_lengkap.py`) yang dijalankan secara simultan oleh kedua robot (dibedakan lewat `controllerArgs` `"A"` dan `"B"`) dengan modul kinematika mandiri (`ik_solver.py`):

1. **Robot A (`NED_A` — Lantai Bawah, $z = 0{,}00\text{ m}$):** Mengambil 3 tongkat silinder (`BATON1` merah, `BATON2` kuning, `BATON3` ungu) dari **Zona Ambil (hijau)**, mengangkatnya lurus vertikal ke ketinggian serah udara bersama (`Z_SERAH = 0,22 m`), lalu menyerahkannya ke Robot B lewat lintasan busur Kartesian datar. Apabila Robot B mengirim pesan **`GAGAL`**, Robot A mempertahankan genggaman (tidak melepas tongkat) dan mengalihkannya secara aman ke **Zona Gagal (merah marun)** di sebelah kiri Robot A.
2. **Robot B (`NED_B` — Podium Lantai Atas, $z = 0{,}16\text{ m}$, rotasi $180^\circ$):** Menunggu dalam pose **standby lurus menyambut** di atas titik serah, menjepit ujung seberang tongkat dengan `OFFSET = 40 mm` (jarak antar-TCP `~80 mm`), lalu memverifikasi keberhasilan genggaman (`cek_genggam_berhasil()`). Untuk `BATON1` dan `BATON3` (normal), Robot B mengirim **`GENGGAM`**, mengangkat ke `29 cm`, dan meletakkannya di **Zona Taruh (biru)** di sebelah kiri Robot B (`yaw = +90°`). Khusus `BATON2` (uji gagal meleset `-75 mm`), Robot B mendeteksi galat TCP `> 22 mm`, mundur ke posisi standby, dan mengirim **`GAGAL:BATON2`**.

Modul kinematika (`NiryoNedIK`) mengimplementasikan *Forward Kinematics* berbasis *Standard DH* yang terkalibrasi terhadap geometri `Ned.proto` hingga titik tengah celah gripper (TCP), *Full 6-DOF Geometric Jacobian* ($6\times 6$), indeks manipulabilitas Yoshikawa ($w = \sqrt{\det(J J^T)}$), transformasi koordinat 3D penuh ($`p_{\text{lokal}} = R^T(p_{\text{dunia}} - t)`$), serta penyelesaian Pose IK 6-DOF *multi-seed* menggunakan metode **Damped Least Squares (DLS)** dengan *backtracking line search* dan *joint limit clamping*.

## Struktur Utama

```text
media/
  serah_terima_bertingkat.jpg              Tangkapan layar perspektif momen serah-terima 2 level
  tampak_atas_4_zona.jpg                   Tangkapan layar tampak atas tata letak 4 zona kerja
worlds/
  estafet_ned_bertingkat_lengkap.wbt       Dunia simulasi Webots R2025a (2 Ned, podium 16 cm, 4 zona, 3 tongkat)
controllers/
  Estafet_bertingkat_lengkap/
    Estafet_bertingkat_lengkap.py          Controller terpadu Robot A & B (3D transform, busur, customData, GAGAL)
    ik_solver.py                           Modul FK (Standard DH), Geometric Jacobian 6x6, Manipulabilitas & IK DLS
```

## Instalasi

Simulasi ini dikembangkan dan diuji menggunakan **Webots R2025a** dan **Python 3** (mendukung Linux dan Windows).

```bash
git clone https://github.com/afdalluthfi01-glitch/cobot-estafet-bertingkat-nedniryo.git
cd cobot-estafet-bertingkat-nedniryo
python3 -m venv .venv
source .venv/bin/activate   # Windows: .venv\Scripts\Activate.ps1
pip install numpy
```

Pastikan pada pengaturan Webots (**Tools -> Preferences -> General -> Python command**) diarahkan ke interpreter Python yang sudah memiliki pustaka `numpy`.

## Cara Menjalankan: Simulasi Estafet Bertingkat (`Estafet_bertingkat_lengkap`)

1. Buka aplikasi **Webots R2025a**, lalu buka berkas dunia simulasi `worlds/estafet_ned_bertingkat_lengkap.wbt`.
2. Pastikan node `NED_A` (`controllerArgs ["A"]`) dan `NED_B` (`controllerArgs ["B"]`) pada Scene Tree sama-sama menggunakan controller `"Estafet_bertingkat_lengkap"` dengan `supervisor TRUE` (sudah menjadi konfigurasi bawaan pada berkas `.wbt`).
3. Klik tombol **Play** untuk memulai simulasi. Kedua robot akan mengeksekusi estafet 3 tongkat dengan protokol koordinasi `customData`:
   - Jalur normal (`BATON1`, `BATON3`): `SIAP -> GENGGAM -> LEPAS -> SELESAI` (menuju **Zona Biru sebelah kiri Robot B** di podium atas).
   - Jalur *fail-safe* (`BATON2`): `SIAP -> GAGAL -> KEMBALI` (Robot A tetap menggenggam dan mengamankan tongkat ke **Zona Gagal merah marun sebelah kiri Robot A**).
4. Pantau konsol Webots untuk melihat log pertukaran pesan, hasil deteksi genggaman (`galat TCP`), verifikasi angkat, serta tabel ringkasan evaluasi otomatis di akhir simulasi.
5. Untuk menjalankan mode semua tongkat normal tanpa injeksi gagal, ubah variabel `SIMULASI_GAGAL_BATON` pada baris 36 `controllers/Estafet_bertingkat_lengkap/Estafet_bertingkat_lengkap.py` menjadi `''` (atau atur variabel lingkungan `T4_SIMULASI_GAGAL=""`).
6. Selalu klik **Reset** (`Ctrl+Shift+T`) sebelum menjalankan ulang dan pilih **Don't Save** saat menutup world agar posisi awal objek pada berkas `.wbt` tetap bersih.

### Catatan Tambahan
* Ketinggian podium Robot B adalah `H = 0,16 m` (`16 cm`), dengan titik serah-terima udara bersama di `Z_SERAH = 0,22 m` (di frame lokal A: `+220 mm`, lokal B: `+60 mm`; bagian terbawah silinder tetap `40 mm` di atas permukaan podium).
* Jarak titik genggam dari pusat tongkat adalah `OFFSET = 0,04 m` (`40 mm`) sehingga jarak antar-TCP kedua gripper saat serah-terima adalah `~80 mm` (bebas tabrakan).
* Penempatan pada sisi kiri Robot B (`PLACE_XY`) maupun sisi kiri Robot A (`GAGAL_XY`) menggunakan sudut `YAW_KIRI = +pi/2 (+90°)` sehingga puntiran pergelangan `joint_6` mendekati nol (`-21°`, `0°`, `+21°`) dan sudut ayun lebih singkat.
* Pose *standby* Robot B (`ke_standby_sambut()`) diposisikan lurus menghadap depan (`q1 = 0°`, `yaw = 0°`) di `(0.0, 0.38, 0.36) m` agar bebas senggolan (`~20 cm`) sekaligus siap langsung menyambut tongkat berikutnya.
* Ambang verifikasi genggaman pada `cek_genggam_berhasil()` adalah jarak 3D TCP B ke titik genggam ideal `<= 22,0 mm` dan tinggi tongkat `cz >= 0,180 m`.
* Variabel lingkungan opsional `WEBOTS_AUTO_QUIT=1` dapat digunakan untuk menutup simulasi secara otomatis setelah ringkasan dicetak.

## Konfigurasi World & Evaluasi Hasil Simulasi

### Konfigurasi Objek pada World (`worlds/estafet_ned_bertingkat_lengkap.wbt`)

| DEF / Node | Nama | Posisi World `(X, Y, Z)` m | Dimensi / Keterangan |
| ---------- | ---- | -------------------------- | -------------------- |
| `PODIUM_ATAS` | `podium_atas` | `(0.10, 0.58, 0.08)` | Meja solid bertingkat `0.64 × 0.34 × 0.16 m` (permukaan `z = 0.16 m`) |
| `NED_A` | `Ned_A` | `(0.00, 0.00, 0.00)` | 6-DOF, rotasi `0°`, `controllerArgs ["A"]`, `supervisor TRUE` |
| `NED_B` | `Ned_B` | `(0.00, 0.56, 0.16)` | 6-DOF di podium atas, rotasi `180°`, `controllerArgs ["B"]`, `supervisor TRUE` |
| `ZONA_AMBIL` | Zona Hijau | `(0.17, -0.20, 0.0005)` | Area ambil bawah `0.22 × 0.24 m` (visual) |
| `ZONA_SERAH` | Zona Oranye | `(0.00, 0.28, 0.0005)` | Penanda proyeksi titik serah udara `0.03 × 0.14 m` (visual) |
| `ZONA_TARUH` | Zona Biru | `(0.26, 0.56, 0.1605)` | Area taruh podium atas (sebelah kiri Robot B) `0.20 × 0.24 m` (visual) |
| `ZONA_GAGAL` | Zona Merah Marun | `(-0.26, 0.00, 0.0005)` | Area *recovery/reject* bawah (sebelah kiri Robot A) `0.20 × 0.14 m` (visual) |
| `BATON1` | `baton1` (Merah) | `(0.10, -0.23, 0.015)` | Silinder `Ø 30 mm × 140 mm`, massa `0.01 kg`, damping `(0.5, 0.99)` |
| `BATON2` | `baton2` (Kuning) | `(0.18, -0.23, 0.015)` | Silinder `Ø 30 mm × 140 mm`, massa `0.01 kg`, damping `(0.5, 0.99)` |
| `BATON3` | `baton3` (Ungu) | `(0.24, -0.15, 0.015)` | Silinder `Ø 30 mm × 140 mm`, massa `0.01 kg`, damping `(0.5, 0.99)` |

### Ringkasan Evaluasi Hasil Uji (Webots R2025a)

| Objek / Skenario | Posisi Akhir `(x, y, z)` [m] | Galat Posisi XY [mm] | Galat Z [mm] | Tinggi Min. Serah-Terima [m] | Status |
| --- | --- | ---: | ---: | ---: | --- |
| **Baton 1 (Merah)** | `(+0.261, +0.478, +0.175)` | `2,7` | `0,0` | `0,210` | **Berhasil (OK)** |
| **Baton 2 (Kuning — Uji Gagal `-75 mm`)** | `(-0.262, +0.003, +0.015)` | `3,5` | `0,0` | `0,215` *(tetap digenggam A)* | **Fail-Safe OK** *(ke Kiri A)* |
| **Baton 3 (Ungu — Pemulihan)** | `(+0.261, +0.640, +0.175)` | `1,2` | `0,0` | `0,210` | **Berhasil (OK)** |

Total waktu simulasi untuk ketiga tongkat adalah **`114,7 detik`**, dengan tinggi pusat tongkat terendah selama serah-terima normal **`0,210 m`** (`50 mm` di atas permukaan podium `0,160 m`).
