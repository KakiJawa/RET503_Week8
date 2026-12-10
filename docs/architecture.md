# Arsitektur Monorepo `robot-husein`

Repositori ini mengikuti struktur monorepo pada **Contoh 5.2** untuk menyatukan seluruh komponen sistem robotika dalam satu tempat:

- `hardware/`: Skematik elektronika (KiCad), Bill of Materials (BOM), dan referensi CAD mekanik.
- `firmware/`: Kode mikrokontroler tingkat rendah (STM32/ESP32) berbasis PlatformIO atau CMake.
- `ros2_ws/src/`: Paket perangkat lunak tingkat tinggi:
  - `robot_description`: Model kinematika URDF/Xacro dan aset mesh 3D.
  - `robot_control`: Algoritma kontrol gerak, termasuk kontroler PID diskret.
  - `robot_navigation`: Modul SLAM dan perencanaan jalur (Nav2).
  - `robot_perception`: Pemrosesan sensor dan deteksi objek.
- `docker/`: Definisi kontainer untuk membangun lingkungan eksekusi yang konsisten.
- `docs/`: Dokumentasi arsitektur, ADR (*Architecture Decision Records*), dan panduan penggunaan.
- `.github/workflows/`: Pipeline CI/CD otomatis untuk menjalankan unit test.

## Desain Kontroler PID Diskret

Kontroler PID menghitung sinyal kendali $u(t)$ berdasarkan galat $e(t) = r(t) - y(t)$:

$$u_k = K_p e_k + K_i \sum_{j=1}^{k} e_j \Delta t + K_d \frac{e_k - e_{k-1}}{\Delta t}$$

Implementasi Python berada di `ros2_ws/src/robot_control/pid_controller.py`.

### Anti-Windup (Conditional Integration)

Saat aktuator mengalami saturasi (`output_limits`) dan tanda galat mendorong keluaran semakin melewati batas saturasi, akumulasi integral dihentikan sementara (*clamping anti-windup*) agar tidak terjadi *overshoot* berlebih ketika setpoint tercapai.
