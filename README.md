# Robot Line Follower 4WD

Robot mengikuti garis dengan lima sensor TCRT5000. Kendali kemudi memakai Fuzzy Sugeno orde nol. FSM mengatur kapan robot mengikuti garis, mengonfirmasi halangan, memindai dengan HC-SR04 dan servo SG90, melakukan bypass, lalu mencari dan mengikuti kembali garis.

![Flowchart robot](img/flowchart.svg)

- [Konstruksi robot](img/construction.svg)
- [Diagram wiring](img/wiring.svg)
- [Diagram obstacle avoidance](img/obstacle-avoidance.svg)
- [Ilustrasi usulan langkah 1–8](img/usulan-step/step-1.svg) (berkas lain di folder yang sama)

## Mapping hardware

Kolom sketch mengikuti deklarasi di [program saat ini](src/Robot_Line_Follower.ino). Cocokkan kedua mapping dengan sambungan fisik sebelum mengubah konfigurasi.

| Hardware | Di sketch | Di gambar usulan |
| --- | --- | --- |
| IR kiri luar hingga kanan luar (S1–S5) | A0–A4 | A0–A4 |
| HC-SR04 TRIG | A5 | D2 |
| HC-SR04 ECHO | D2 | A5 |
| Servo SG90 | D10 | D9 |
| Motor kiri depan / belakang | M1 / M2 | M3 / M4 |
| Motor kanan depan / belakang | M3 / M4 | M1 / M2 |

## Struktur modul

| Berkas | Tanggung jawab |
| --- | --- |
| Robot_Line_Follower.ino | Menjalankan setup dan loop serta menghubungkan modul |
| config.h | Pin, kanal motor, polaritas, dan parameter kalibrasi |
| motor.h | Antarmuka PWM, arah, pivot, dan stop |
| line_sensor.h | Membaca lima sensor dan menghitung posisi garis dengan bobot −2 sampai +2 |
| fuzzy_sugeno.h | Mengubah error posisi garis menjadi koreksi PWM |
| ultrasonic.h | Mengukur jarak dan menyampaikan status pembacaan atau timeout |
| obstacle_avoidance.h | FSM, posisi servo saat pemindaian, bypass, pencarian garis, dan realignment |
| telemetry.h | Log perubahan state, jarak, error garis, dan hasil pengujian |

Sketch aktif ada di src/Robot_Line_Follower.ino dan hanya memanggil modul melalui setup() dan loop(). Implementasi setiap modul ada di berkas .cpp dengan nama yang sama. Konfigurasi ada di config.h. Sketch referensi di src/ref dikecualikan dari build.

## Pilihan kendali

Pertahankan Sugeno sebagai acuan saat memisahkan modul. Dengan konfigurasi sekarang, koreksinya interpolasi di antara titik −150, −90, 0, 90, dan 150 untuk error −2 sampai +2. Secara praktis ini memberi respons proporsional bertingkat berdasarkan posisi garis.

Uji PD jika robot masih berosilasi atau terlambat mengoreksi tikungan. Lima pembacaan digital menghasilkan error yang berubah bertahap, sehingga komponen D perlu periode sampling tetap dan dapat memerlukan filter. Mulai dari PD. Pertimbangkan I jika penyimpangan tetap terukur setelah kalibrasi sensor dan keseimbangan motor.

Bandingkan waktu putaran, jumlah garis hilang, dan osilasi pada lintasan, kecepatan dasar, dan kondisi baterai yang setara. Uji kendali garis terlebih dahulu dengan obstacle avoidance dinonaktifkan.

## Tahap berikutnya

1. Cocokkan pin dan arah putar motor dengan wiring fisik.
2. Build PlatformIO untuk Uno sudah berhasil. AFMotor dan Servo dideklarasikan di platformio.ini, dan template main.cpp dikecualikan dari build.
3. Uji line follower dengan Sugeno sebagai acuan dan AKTIFKAN_OBSTACLE = 0.
4. Tinjau timeout ultrasonik, timeout bypass, serta pemantauan jarak saat scan samping dan realignment sebelum uji manuver.


## Uji awal di robot

- Profil standar memakai obstacle avoidance. Jalankan build dengan `pio run -e uno`.
- Profil uji garis menonaktifkan obstacle avoidance tanpa mengedit config.h. Jalankan build dengan `pio run -e uno_line_test`.
- Cocokkan pin dan kanal motor dengan tabel mapping. Pastikan kabel USB papan terdeteksi sebelum memilih target Upload untuk profil uji.
- Untuk pemeriksaan pertama, angkat roda dari lantai dan letakkan garis di bawah susunan sensor. Garis di tengah harus membuat kedua sisi berputar maju. Jika garis di kiri, sisi kiri harus melambat relatif terhadap sisi kanan. Untuk garis di kanan, responsnya terbalik.
- Setelah arah motor dan urutan sensor benar, uji pada lintasan tanpa halangan. Buka Serial Monitor pada 9600 baud. Periksa bahwa nilai error mendekati nol di tengah, negatif untuk garis di kiri, dan positif untuk garis di kanan.
