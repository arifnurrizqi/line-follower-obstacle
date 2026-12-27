# Robot Line Follower 4WD

Robot mengikuti garis dengan lima sensor TCRT5000 dan Fuzzy Sugeno orde nol. FSM mengatur deteksi halangan, bypass, dan pencarian kembali garis. Firmware dibangun dengan PlatformIO untuk Arduino Uno.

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
| **5. Hadap sejajar lintasan.** Arahkan sensor jarak ke sisi halangan.<br>![Langkah 5, menghadap sejajar lintasan](img/usulan-step/step-5.svg) |
| **6. Lewati halangan.** Maju sambil memantau jarak di samping.<br>![Langkah 6, melintas di samping halangan](img/usulan-step/step-6.svg) |
| **7. Putar ke arah garis.** Mulai pencarian lewat sensor garis.<br>![Langkah 7, putar menuju garis](img/usulan-step/step-7.svg) |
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

## Build dan uji awal

- Profil standar dengan obstacle avoidance menggunakan perintah `pio run -e uno`.
- Profil uji Sugeno tanpa obstacle avoidance menggunakan perintah `pio run -e uno_line_test`.
- Untuk uji fisik pertama, angkat roda. Garis di tengah harus membuat kedua sisi berputar maju. Jika garis bergeser ke kiri, motor kiri harus melambat relatif terhadap motor kanan. Responsnya terbalik untuk garis di kanan.
- Pantau error di Serial Monitor pada **9600 baud**. Tanda error negatif berarti garis ada di kiri, sedangkan tanda positif berarti garis ada di kanan.
- Sebelum uji bypass, kalibrasi TURN_90_MS memakai profil uno_motor_turn_test pada lantai dan muatan yang sama. Saat bypass, robot berhenti untuk memeriksa ruang sebelum berbelok sejajar dengan halangan dan sebelum kembali ke garis. Setelah obstacle dianggap terlewati, robot maju 2 detik sebelum berhenti dan mengecek arah kembali. PASS TIMEOUT menghentikan robot. Pembacaan tanpa echo masih memakai nilai pengganti 400 cm.
- Saat garis hilang di belokan, robot memutar ke sisi yang baru terdeteksi. Jika arah belum diketahui, robot maju pelan sebentar lalu mencari ke kiri dan kanan. Sugeno kembali aktif saat garis terdeteksi. Batas pencarian saat ini 1,5 detik.
- Setelah garis terbaca di tengah, pola S1–S3 atau S3–S5 aktif memicu jeda motor 60 ms. Sugeno mengarahkan roda setelah jeda. Saat start langsung di sudut, Sugeno bekerja sejak awal.
- Profil uno_corner_stop_test memutus daya motor saat mendeteksi pola 11100 atau 00111 (S1–S5), mencetak hasil pada 9600 baud, dan menunggu RESET. Motor memakai RELEASE sehingga roda masih bisa meluncur sebentar.
- Di kedua profil uji, pasangan S2+S3 atau S3+S4 yang stabil 25 ms menurunkan kedua PWM ke 90% di uno_line_test dan 75% di uno_corner_stop_test. Perlambatan bertahan 120 ms setelah pasangan terakhir terkonfirmasi. Profil uno_line_test melanjutkan kemudi Sugeno setelah jeda. Di uno_corner_stop_test, log PERLAMBATAN menunjukkan statusnya saat motor dilepas.
- Pada uno_line_test, error tepi dengan nilai mutlak minimal 1,5 memicu pivot dengan PWM 120. Roda sisi dalam mundur, roda sisi luar maju. Saat garis bergerak kembali ke tengah, Sugeno mengambil alih. Jika garis hilang dari tepi, pivot langsung diteruskan dan Serial mencatat PIVOT TEPI KIRI atau PIVOT TEPI KANAN.
