# Arena Line Follower KRPY · Lintasan Merah

Satu lintasan berukuran **3,3 × 4,4 m** untuk Gazebo Harmonic. Desain memakai separuh kiri arena KRPY yang digambar ulang dari referensi. Garis lintasan dan bentuk tikungan memakai skala arena awal.

## Buka arena

Ekstrak ZIP dan buka terminal di folder `Arena_KRPY_Separuh`.

```bash
export GZ_SIM_RESOURCE_PATH="$PWD${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim arena_krpy_merah.sdf
```

World bernama `arena_krpy_merah`. Tampilan awal dari atas. Tekan **Play** setelah memasukkan robot.

## Posisi awal robot

Gunakan **X = 1,135 m**, **Y = 1,541 m**, dan **yaw = 3,141593 rad**. Robot menghadap ke kiri jika bagian depan modelnya mengarah ke sumbu lokal +X. Titik ini berada di ruas lurus setelah kotak START. Permukaan lantai berada di `z = 0`. Sesuaikan nilai spawn Z dengan jarak titik asal model ke bagian bawah roda.

## Integrasi sensor

Lantai memiliki satu permukaan tabrakan rata. Garis hitam dan putih berasal dari tekstur di `assets/arena_track.png`. Pengujian deteksi garis perlu memakai model sensor IR robot. Sensor jarak biasa mengukur jarak yang sama pada garis dan latarnya. Untuk plugin yang mengambil sampel tekstur, gunakan `u = (x + 1.65) / 3.3` dan `v = (2.2 - y) / 4.4`, dengan `(0, 0)` di kiri atas gambar.
