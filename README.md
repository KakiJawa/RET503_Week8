# robot-husein

Monorepo proyek robotika menggunakan struktur Contoh 5.2.

## Struktur Direktori

```text
robot-husein/
├── hardware/                  # Skematik KiCad, BOM, tautan CAD
├── firmware/                  # Low-level: STM32/ESP32 (PlatformIO/CMake)
├── ros2_ws/src/
│   ├── robot_description/     # URDF/Xacro, mesh (LFS)
│   ├── robot_control/         # Kontroler PID, hardware interface
│   ├── robot_navigation/      # Nav2, SLAM
│   └── robot_perception/      # Deteksi objek, AI
├── docker/                    # Lingkungan build yang reproducible
├── docs/                      # Arsitektur, ADR, panduan
└── .github/workflows/         # Definisi pipeline CI/CD
```

## Menjalankan Program PID & Unit Test

```bash
python ros2_ws/src/robot_control/simulate_pid.py
python -m unittest discover -s ros2_ws/src/robot_control/tests -v
```
