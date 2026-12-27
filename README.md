# Robot Line Follower 4WD

Robot mengikuti garis dengan lima sensor TCRT5000 dan Fuzzy Sugeno orde nol. FSM mengatur deteksi halangan, bypass, dan pencarian kembali garis. Firmware dibangun dengan PlatformIO untuk Arduino Uno.

## Mulai cepat

1. Buka folder yang berisi [platformio.ini](platformio.ini) di VS Code dengan ekstensi PlatformIO. Sambungkan USB Arduino dan pastikan port serial terdeteksi. PlatformIO memasang AFMotor dan Servo saat build.
2. Pilih **PlatformIO → Project Tasks → nama profil → General → Upload**. Di terminal PlatformIO, contoh perintah upload uji garis adalah `pio run -e uno_line_test -t upload`. Untuk build saja, hilangkan `-t upload`.
3. Buka **Serial Monitor 9600 baud**. Mulai dengan roda terangkat karena profil berkendara dapat menggerakkan motor secara otomatis setelah dinyalakan.

| Profil | Kapan dipakai |
| --- | --- |
| `uno` | Operasi normal dengan line following dan penghindaran halangan. Ini profil default. |
| `uno_line_test` | Uji garis dan sudut siku tanpa obstacle avoidance. Perlambatan pendekatan dan pivot tepi aktif. |
| `uno_corner_stop_test` | Ukur titik berhenti di sudut. Pola tepat `11100` atau `00111` melepas motor sampai RESET. Roda masih bisa meluncur setelah daya dilepas. |
| `uno_motor_turn_test` | Kalibrasi motor. Robot mengulang pivot kiri, pivot kanan, lalu maju, tanpa kendali garis. |
| `uno_servo_test` | Cek gerak servo dan pembacaan SRF05. Servo berulang ke kiri, tengah, dan kanan dengan motor roda berhenti. |

Pilih profil dari Project Tasks saat upload. `default_envs` dapat tetap `uno`.

## Konstruksi

Tampak atas robot. Lima sensor garis berjajar di bagian depan, sedangkan SRF05 dipasang pada servo untuk memindai halangan.

![Konstruksi robot 4WD](img/construction.svg)

## Wiring

TRIG SRF05 ke A5 dan ECHO ke D2, sesuai pengujian. Gunakan 5 V dan GND bersama. Untuk mode dua pin, biarkan MODE tidak terhubung. Sambungan servo dan motor pada gambar masih berupa usulan. Cocokkan dengan [config.h](src/config.h).

Firmware memakai pulsa TRIG 10 µs dan timeout ECHO 30 ms. Pengukuran dijeda minimal 60 ms dan jarak diproses dalam cm bulat. Untuk sementara, FSM masih memakai nilai pengganti 400 cm saat tidak ada echo.

![Diagram wiring robot](img/wiring.svg)

| Komponen | Di program | Di diagram usulan |
| --- | --- | --- |
| Sensor garis S1–S5, kiri ke kanan | A0–A4 | A0–A4 |
| SRF05 TRIG / ECHO | A5 / D2 | A5 / D2 |
| Sinyal servo SG90 | D10 | D9 |
| Motor kiri depan / belakang | M1 / M2 | M3 / M4 |
| Motor kanan depan / belakang | M3 / M4 | M1 / M2 |

## Flowchart

Lima sensor menentukan posisi garis. Sugeno mengubah error posisi menjadi koreksi PWM kiri dan kanan. Saat halangan terkonfirmasi, robot memindai ruang di kedua sisi sebelum memilih jalur bypass.

![Flowchart line follower dengan Fuzzy Sugeno](img/flowchart.svg)

## Penghindaran halangan

Diagram memperlihatkan jalur bypass dari atas. Setelah melewati halangan, robot mencari dan kembali sejajar dengan garis.

![Diagram jalur penghindaran halangan](img/obstacle-avoidance.svg)

### Delapan langkah manuver

| Deteksi dan pemindaian |
| --- |
| **1. Dekati halangan.** Robot masih mengikuti garis.<br>![Langkah 1, mendekati halangan](img/usulan-step/step-1.svg) |
| **2. Berhenti dan pindai.** Bandingkan ruang di kiri dan kanan.<br>![Langkah 2, pemindaian](img/usulan-step/step-2.svg) |
| **3. Putar ke sisi yang dipilih.** Contoh ini memakai sisi kiri.<br>![Langkah 3, putar ke kiri](img/usulan-step/step-3.svg) |
| **4. Bergeser dari garis.** Buat jarak untuk melewati halangan.<br>![Langkah 4, bergeser ke samping](img/usulan-step/step-4.svg) |

| Bypass dan kembali ke garis |
| --- |
| **5. Hadap sejajar lintasan.** Cek ruang sebelum pivot, lalu arahkan sensor ke sisi halangan.<br>![Langkah 5, menghadap sejajar lintasan](img/usulan-step/step-5.svg) |
| **6. Lewati halangan.** Maju sambil memantau jarak di samping.<br>![Langkah 6, melintas di samping halangan](img/usulan-step/step-6.svg) |
| **7. Putar ke arah garis.** Setelah maju tambahan, cek arah kembali sebelum pivot.<br>![Langkah 7, putar menuju garis](img/usulan-step/step-7.svg) |
| **8. Kembali mengikuti garis.** Sejajarkan robot dan naikkan kecepatan bertahap.<br>![Langkah 8, kembali ke garis](img/usulan-step/step-8.svg) |

## Struktur program

| Berkas | Peran |
| --- | --- |
| [Robot_Line_Follower.ino](src/Robot_Line_Follower.ino) | Titik masuk setup dan loop |
| [config.h](src/config.h) | Pin, kanal motor, dan parameter kalibrasi |
| [motor.h](src/motor.h) | Arah, PWM, dan penghentian motor |
| [line_sensor.h](src/line_sensor.h) | Pembacaan sensor dan error posisi berbobot |
| [fuzzy_sugeno.h](src/fuzzy_sugeno.h) | Koreksi kemudi |
| [ultrasonic.h](src/ultrasonic.h) | Pengukuran jarak SRF05 |
| [obstacle_avoidance.h](src/obstacle_avoidance.h) | FSM, pemindaian, bypass, dan penyelarasan |
| [telemetry.h](src/telemetry.h) | Log state, jarak, error, dan hasil pengujian |

Implementasi modul ada di berkas .cpp pasangannya. Sketch referensi di src/ref dikecualikan dari build.

## Setelan yang bisa disesuaikan

Ubah nilainya di [src/config.h](src/config.h), lalu build dan upload ulang profil yang dipakai. Angka di bawah adalah **nilai yang tersimpan di proyek saat ini**. Ubah satu setelan tiap percobaan, dan catat hasil pada lantai, tegangan suplai, dan muatan yang sama.

### Wiring dan sensor

| Setelan | Nilai saat ini | Kapan disesuaikan |
| --- | --- | --- |
| `PIN_S1`–`PIN_S5` | A0–A4 | Pastikan urut dari kiri ke kanan, dilihat dari arah hadap robot. |
| `SENSOR_INVERT` | `true` | Gunakan jika keluaran digital hitam LOW dan putih HIGH. Ubah ke `false` jika hasil pengukuran menunjukkan polaritas sebaliknya. |
| `KANAL_KIRI_DEPAN`, `KANAL_KIRI_BELAKANG`, `KANAL_KANAN_DEPAN`, `KANAL_KANAN_BELAKANG` | M1, M2, M3, M4 | Cocokkan dengan terminal fisik. Jika satu motor berputar terbalik, matikan daya sebelum menukar kedua kabel motor itu. |
| `PIN_TRIG`, `PIN_ECHO`, `PIN_SERVO` | A5, D2, D10 | Sesuaikan hanya jika kabel berpindah. Servo memakai D10/SER2 sesuai firmware. |
| `SERVO_KIRI`, `SERVO_TENGAH`, `SERVO_KANAN` | 170°, 90°, 10° | Cek arah fisik dengan `uno_servo_test`. Sesuaikan posisi tengah dan kedua sisi agar dudukan tidak mentok. |
| `SERVO_SETTLE_MS` | 400 ms | Waktu tunggu sebelum pembacaan setelah servo bergerak. Tambah jika dudukan belum stabil. |
| `ECHO_TIMEOUT_US`, `INTERVAL_JARAK_MS` | 30.000 µs, 60 ms | Batas tunggu echo dan jeda minimum pengukuran SRF05. Pertahankan selama pembacaan normal. |

### Kecepatan dan garis

PWM memakai skala **0–255**. Nilai PWM yang sama dapat menghasilkan kecepatan berbeda jika muatan atau kondisi lantai berubah.

| Setelan | Nilai saat ini | Fungsi dan cara menyetel |
| --- | --- | --- |
| `BASE_SPEED` | 160 | PWM dasar mengikuti garis. Uji gerak dari diam di ruas lurus sebelum menyetel belokan. |
| `SEARCH_SPEED` | 100 | PWM pencarian garis dan awalan saat kembali mengikuti garis. Sesuaikan jika roda tersendat saat mencari. |
| `CONFIRM_SPEED`, `BYPASS_SPEED` | 120, 120 | PWM saat mengonfirmasi halangan dan saat maju dalam bypass. Jika mengubah kecepatan bypass, ukur ulang jarak yang ditempuh dalam `SIDE_MS` dan `CLEAR_MS`. |
| `TURN_SPEED`, `REALIGN_SPEED` | 140, mengikuti `TURN_SPEED` | PWM pivot bypass dan putaran terakhir untuk sejajar. Jika PWM berubah, ukur ulang sudut pivot. |
| `CORNER_EDGE_PIVOT_PWM`, `CORNER_EDGE_ERROR` | 120, 1,5 | Khusus `uno_line_test`. Di tepi garis, roda sisi dalam mundur dan roda sisi luar maju. |
| `LINE_GAP_GRACE_MS`, `LINE_GAP_CENTER_MS`, `LOST_LINE_TIMEOUT` | 250, 450, 1.500 ms | Toleransi garis hilang, durasi maju pelan jika posisi terakhir di tengah, dan batas pencarian sebelum fault. |
| `LINE_TURN_HINT_MS`, `LINE_SWEEP_FIRST_MS` | 400, 350 ms | Umur petunjuk arah terakhir dan durasi sapuan kiri awal jika arah belum diketahui. |
| `CORNER_PAUSE_MS`, `CORNER_APPROACH_MS` | 60, 500 ms | Jeda motor saat pola sudut terkonfirmasi dan batas usia pembacaan garis di tengah sebelum jeda boleh terpicu. |
| `CORNER_TEST_PAIR_MS`, `CORNER_TEST_SLOW_HOLD_MS`, `CORNER_TEST_PWM_SCALE` | 25 ms, 120 ms, 90% / 75% | Di profil uji, S2+S3 atau S3+S4 memicu perlambatan. Skala 90% untuk `uno_line_test`, 75% untuk `uno_corner_stop_test`. |

### Halangan dan bypass

| Setelan | Nilai saat ini | Fungsi dan cara menyetel |
| --- | --- | --- |
| `D_DECISION_CM`, `D_EMERGENCY_CM`, `CONFIRM_N` | 25 cm, 10 cm, 3 sampel | Ambang mulai konfirmasi, ambang jarak darurat, dan jumlah sampel konfirmasi. Pertahankan ambang darurat di bawah ambang konfirmasi. |
| `MIN_CLEAR_CM` | 30 cm | Ruang minimum pada sisi pilihan dan saat robot mengecek arah sebelum melanjutkan manuver. |
| `TURN_90_MS` | 1.200 ms | Durasi pivot. Pakai `uno_motor_turn_test` untuk mengukur sudut aktual di lantai dan dengan muatan yang akan digunakan. |
| `SIDE_MS` | 1.200 ms | Durasi maju menyamping setelah pivot pertama. Pastikan seluruh bodi punya ruang untuk lewat. |
| `PASS_NEAR_CM`, `PASS_FAR_CM`, `PASS_FAR_N` | 40 cm, 50 cm, 3 sampel | Sensor samping harus sempat melihat obstacle di bawah 40 cm. Tiga bacaan berurutan minimal 50 cm menandakan obstacle dianggap terlewati. |
| `PASS_MAX_MS` | 6.000 ms | Batas maju sejajar obstacle. Jika syarat lewat belum tercapai, robot berhenti dengan `PASS TIMEOUT`. |
| `CLEAR_MS` | 800 ms | Waktu maju tambahan setelah obstacle dianggap terlewati. Setelahnya robot berhenti dan mengecek arah kembali. Jika perlu sekitar 2 detik, setel ke `2000`. |
| `STEP_PAUSE_MS`, `STOP_SETTLE_MS` | 100, 400 ms | Jeda antarlangkah dan waktu stabil setelah berhenti sebelum mengukur ulang jarak. |
| `SEARCH_TIMEOUT_MS`, `LINE_CONFIRM_MS` | 5.000, 30 ms | Batas pencarian garis setelah bypass dan durasi minimum pembacaan garis sebelum penyelarasan. |
| `REALIGN_MAX_MS`, `REALIGN_STABLE_MS`, `RESUME_MS` | 2.500, 30, 800 ms | Batas penyelarasan, konfirmasi S3 aktif dengan S1 dan S5 bebas, dan waktu kenaikan PWM saat kembali mengikuti garis. |

**Pembacaan tanpa echo** memakai nilai pengganti `JARAK_JAUH_CM = 400`. Selama bypass, nilai itu juga bisa dihitung sebagai bacaan jauh. Lihat gerakan robot dan hasil scan saat pengujian, karena angka 400 cm tidak memastikan jalur kosong.

### Start, finis, dan log

| Setelan | Nilai saat ini | Fungsi |
| --- | --- | --- |
| `START_DELAY_MS` | 3.000 ms | Jeda sebelum mulai mengikuti garis. |
| `MARKER_CONFIRM_MS` | 250 ms | Durasi lima sensor harus aktif bersamaan untuk mengenali marker finis. |
| `MARKER_ARM_MS`, `MARKER_REARM_MS` | 3.000, 500 ms | Waktu sebelum marker mulai diperiksa setelah start dan setelah bypass. |
| `TELEMETRI_MS` | 200 ms | Interval log rutin di Serial Monitor, sekitar 5 baris per detik. |

## Urutan kalibrasi dan uji serah terima

1. **Motor dan sensor garis.** Angkat roda. Saat S3 membaca garis, bagian bawah keempat ban harus bergerak ke belakang. Coba `uno_line_test` pada garis lurus dan belokan kiri serta kanan. Dua strip isolasi hitam sejajar bisa dipakai sebagai lebar awal.
2. **Servo dan jarak.** Pakai `uno_servo_test`. Pastikan tiga arah servo benar dan jarak berubah saat benda dipindah. Jika servo diam, cocokkan pin sinyal D10/SER2 dan cek suplai 5 V serta GND.
3. **Pivot dan muatan.** Pakai `uno_motor_turn_test` tanpa halangan. Setel `TURN_90_MS` sampai putaran mendekati 90° di keramik atau permukaan pemakaian. Mulai tanpa muatan, lalu ulangi dengan muatan kerja. Hentikan tes jika roda macet dan motor berdengung.
4. **Satu obstacle.** Unggah `uno`. Gunakan satu kotak di ruas lurus dengan ruang di kedua sisi. Robot seharusnya berhenti sebelum menyentuh kotak, memilih sisi, melewati kotak, menemukan garis, lalu kembali berjalan.
5. **Finis.** Uji marker yang menutup lima sensor. Pastikan robot menyelesaikan manuver tanpa berhenti di marker sebelum waktunya.

## Membaca Serial Monitor

Baris rutin berformat `$STATE,jarak_cm,error_x100,marker,bypass_ok`. Contoh `$FOLLOW_LINE,42,-50,0,0` berarti sensor jarak membaca 42 cm, error posisi terakhir −0,5, marker belum terdeteksi, dan belum ada bypass sukses. Error negatif menunjukkan garis di kiri, positif di kanan. Nilainya bisa tetap sama setelah garis hilang.

| Pesan | Arti dan cek pertama |
| --- | --- |
| `[FAULT] GARIS HILANG` | Garis tidak ditemukan kembali. Cek kontras, tinggi sensor, dan lebar isolasi. |
| `[SCAN]` atau `[CEK]` | Bacaan scan awal atau pemeriksaan arah berikutnya. Jika semua arah selalu sama, cek apakah servo benar-benar bergerak. |
| `TIDAK ADA SISI AMAN` / `ARAH SEJAJAR TERHALANG` / `ARAH KEMBALI TERHALANG` | Ruang yang terbaca di bawah ambang. Cek ruang fisik, sudut pivot, dan jarak geser sebelum mengubah ambang. |
| `PASS TIMEOUT` | Sensor samping belum mengonfirmasi obstacle terlewati. Cek arah servo, pola bacaan, dan durasi `PASS_MAX_MS`. |
| `REACQUISITION TIMEOUT` / `REALIGN TIMEOUT` | Robot gagal mendapat garis atau gagal sejajar. Lihat log `[REALIGN]` untuk pola S1–S5 dan arah pivot. |
| `[EVT] DESTINATION_REACHED` | Marker finis terdeteksi. |
| `[RINGKAS]` | Ringkasan waktu, jumlah obstacle, bypass berhasil, timeout, dan fault. |

Simpan log mulai sebelum fault. Robot tetap berhenti setelah fault atau finis sampai RESET.
