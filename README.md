# Soal 3 — Sorting Robot (Dobot Magician)

## Struktur
- `src/robot.py`  : satu-satunya kelas yang memanggil simulator
- `src/config.py` : NAMA objek/sinyal di scene (dimensi dibaca otomatis)
- `src/logger.py` : log CSV setiap percobaan (termasuk gagal)
- `scripts/`      : skrip per tahap (01 explore, 02 teach pendant, ...)
- `simulink/`     : model Simulink/Stateflow
- `data/`         : sampel warna, pose hasil teach
- `logs/`         : CSV hasil percobaan

## Tahap
0. Bangun scene (scene BARU): python scripts/00_build_scene.py
1. Setup & eksplorasi scene   (selesai)
2. FK/IK + uji fk(ik(p))=p, galat vs simulator <= 1 mm   <- sekarang
3. Sampel warna 50/kelas + klasifikator + confusion matrix
4. Trajektori MoveJ/MoveL
5. State machine (konveyor berhenti) + logging
6. Simulink/Stateflow
7. Sesi 5 menit, variasi kecepatan, optimasi
8. Mode konveyor bergerak
9. Laporan, PPT, video

## Setup
python -m venv .venv && source .venv/bin/activate   (Windows: .venv\Scripts\activate)
pip install -r requirements.txt
git init && git add . && git commit -m "setup awal"

## Tahap 2 — FK/IK (urutan menjalankan)
1. `python tests/test_kinematics_offline.py`   (tanpa simulator; cek matematika FK/IK + kalibrasi)
2. CoppeliaSim terbuka dengan scene Soal 3, simulasi STOP, lalu:
   `python scripts/04_calibrate_fk.py`   -> data/calib_samples.csv, data/dobot_params.json
3. `python scripts/05_test_fk_ik.py`     -> data/fk_validation.csv/.png, data/fk_ik_summary.json
   (`--offline` untuk hanya uji fk(ik(p))=p)
Parameter (L1, L2, offset, tanda sendi, kopling jajaran genjang) diestimasi dari data scene, tidak diketik manual.
Modul: `src/kinematics.py` (FK/IK, tanpa simulator), `src/calibration.py` (estimasi parameter).

## Tahap 5 — Urutan kerja (konveyor berhenti)
File baru: `src/trajectory.py` (MoveJ/MoveL quintic), `src/classifier.py` (nearest centroid),
`src/sorter.py` (state machine `SortingCell`), `scripts/07_run_sorting.py`, `tests/test_sorter_offline.py`.

Urutan: WATCH (sabuk jalan, kamera klasifikasi warna di x=0.30, antre label) -> proximity naik di stasiun ambil ->
sabuk jalan setengah sisi balok lalu STOP -> DESCEND (MoveL) -> GRASP (suction ON) -> LIFT -> TRANSPORT (MoveJ ke atas wadah)
-> PLACE (MoveL turun) -> RELEASE -> RETURN (ke pose siap) -> cek balok di wadah -> sabuk JALAN lagi -> WATCH.
Gagal di mana pun -> baris CSV dengan failure_reason, suction OFF, kembali ke pose siap, sabuk jalan.

Menjalankan:
1. `python tests/test_sorter_offline.py`    (tanpa simulator; robot tiruan)
2. CoppeliaSim + scene Soal 3, simulasi STOP, `data/dobot_params.json` sudah ada (Tahap 2), lalu:
   `python scripts/07_run_sorting.py --speed 0.05 --duration 300 --spawn 14`
3. Hasil: `logs/sort_v<speed>_*.csv` dan `_summary.json`.

Catatan penting:
- `--spawn` HARUS > waktu siklus + ~1 s. Spawner scene berbasis waktu, jadi selama sabuk berhenti balok baru menumpuk di x=0.50.
  Untuk Tahap 7 (variasi kecepatan, throughput) sebaiknya spawner diubah berbasis jarak sabuk.
- `suction_mode: "auto"`: coba signal `suctionActive`; bila balok tidak terangkat, otomatis pindah ke mode `attach`
  (suction virtual). Cek di log kolom failure_reason `fallback_attach` dan lapor di laporan.
- Tala: `pick_dx` / `stop_trim_s` bila galat posisi ambil (kolom pos_err_mm) > beberapa mm.
- Klasifikator memakai centroid default sampai ada `data/color_samples.json` (hasil Tahap 3).

## Status & langkah berikutnya (diperbarui)
**Blocker Tahap 5:** semua percobaan lama gagal `suction_no_lift`: sendi 3 macet di q3 ~ 0.5 rad (perintah 0.19), padahal
scene mengizinkan -0.175. Dengan batas efektif `q3_min_rad=0.53`, jangkauan z maks di titik ambil (r=242 mm) hanya ~67 mm < z ambil 70 mm
(`scripts/10_reach_map.py`), sehingga tiga run terakhir berhenti saat init (log kosong). Dengan batas scene, z maks di r=242 mm ~174 mm -> cukup.
Jadi penyebab macetnya q3 harus dibereskan, bukan dikecilkan angkatnya.

1. `python scripts/11_diag_q3_force.py`  -> menentukan penyebab: torsi jenuh (naikkan gaya maks/PID di `Robot`) atau penahan mekanis (tabrakan).
2. Tahap 3 yang belum dikerjakan:
   - `python scripts/12_collect_color_samples.py --n 50` -> `data/color_samples.json`
   - `python scripts/13_confusion_matrix.py` -> `data/confusion_matrix.png/.csv`, `data/classification_summary.json` (leave-one-out)
   - setelah sesi sortir: `python scripts/13_confusion_matrix.py --logs "logs/sort_v*.csv"`
3. Setelah q3 beres: set `q3_min_rad` di `config.py` ke nilai terukur (atau `None`), ulang `python scripts/07_run_sorting.py`.

## Penyebab q3 "macet" -- SELESAI
`scripts/16_diag_stopped_edit.py`: maxVel bawaan motor2/motor3 = 0.384 rad/s. Dinaikkan ke 3.0 (config `joint_maxvel`) -> q3 mengikuti perintah
sampai -0.08 rad, tinggi ujung 157 mm. Bukan torsi (gaya sendi ~0.38 dari maks 20) dan bukan tabrakan internal. `q3_min_rad` kini None.
Catat di laporan: parameter model diubah (maxVel), alasan, dan bukti diag 11/14/16.
Berikutnya: `python scripts/10_reach_map.py` lalu `python scripts/07_run_sorting.py --speed 0.05 --duration 60 --spawn 14`.
