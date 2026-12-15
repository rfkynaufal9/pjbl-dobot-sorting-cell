"""Konfigurasi NAMA objek di scene (bukan dimensi!). Dimensi dibaca dari scene."""

CFG = {
    # 4 sendi aktuator Dobot (sendi aux* hanyalah mekanisme jajaran genjang)
    "joints": ["/Dobot/motor1", "/Dobot/motor2", "/Dobot/motor3", "/Dobot/motor4"],
    "base": "/Dobot",
    "tip": "/Dobot/suctionCup/connection",   # titik kontak suction (TCP)
    # titik-titik pivot untuk menghitung/mengkalibrasi panjang link dari scene
    "pivots": ["/Dobot/motor1", "/Dobot/auxMotor1", "/Dobot/auxMotor2",
               "/Dobot/motor4", "/Dobot/suctionCup/connection"],
    "proximity_sensor": "/ProxSensor",
    "vision_sensor": "/ColorSensor",
    "conveyor": "/Conveyor",
    # Sinyal: konveyor sudah pasti (dari script scene). Suction: MASIH PERLU DICEK (lihat 03_inspect_dobot.py)
    "suction_signal": "suctionActive",
    "conveyor_signal": "beltVelocity",
    "spawn_signal": "spawnInterval",
    "csv_dir": "logs",

    # ---------- Tahap 5: urutan kerja (konveyor berhenti) ----------
    "bins": {"red": "/Bin_red", "green": "/Bin_green", "blue": "/Bin_blue"},
    "cube_prefix": "cube_",          # alias balok dari spawner: cube_<warna>_<n>
    "block_size": 0.03,              # sisi balok [m], sesuai script spawner di scene
    "suction_mode": "auto",          # "signal" | "attach" | "auto" (coba signal, bila gagal pakai attach)

    # tinggi (relatif permukaan). approach_h = keinginan; tinggi sebenarnya dibatasi jangkauan lengan
    "joint_maxvel": 3.0,             # [rad/s] maxVel sendi; bawaan model 0.384 membuat q3 tampak macet (diag 16)
    "q3_min_rad": None,              # None = pakai batas scene (-0.175). Dulu 0.53 sebagai tambal; penyebab sebenarnya maxVel
    "min_lift": 0.008,               # angkat minimum yang masih dianggap cukup [m]; di bawah ini program berhenti
    "approach_h": 0.05,              # tinggi approach di atas titik ambil / titik letak [m]
    "grasp_clearance": 0.0,          # ujung suction vs sisi atas balok saat ambil [m]
    "release_clearance": 0.015,      # celah balok vs dasar wadah saat dilepas [m]
    "pick_dx": 0.0,                  # koreksi titik ambil sepanjang X [m] (tala setelah uji)

    # trajektori (parameter optimasi Tahap 7)
    "joint_speed": 1.5,              # kecepatan puncak sendi untuk MoveJ [rad/s]
    "lin_speed": 0.15,               # kecepatan puncak untuk MoveL [m/s]
    "min_seg_time": 0.35,            # durasi minimum satu segmen [s]

    # waktu tunggu [s simulasi]
    "stop_trim_s": 0.0,              # tambahan waktu sabuk jalan setelah proximity (tala titik berhenti)
    "stop_settle": 0.3,              # tunggu balok diam setelah sabuk berhenti
    "settle_grasp": 0.5,             # tunggu lengan diam sebelum suction ON
    "settle_lift": 0.8,              # tunggu lengan diam setelah angkat, sebelum cek balok terangkat
    "dwell_grasp": 0.4,              # tunggu hisap kuat sebelum angkat
    "dwell_release": 0.3,            # tunggu setelah suction OFF
    "settle_place": 0.8,             # tunggu balok diam di wadah sebelum diperiksa
}
