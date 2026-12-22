# 2-DOF Robot Arm Inverse Kinematics 

Implementasi *inverse kinematics* (IK) planar untuk lengan robot 2-DOF berbasis C++/Arduino (`ESP32` / *Arduino framework*), dilengkapi validasi *workspace*, *clamping* numerik, evaluasi solusi alternatif (*elbow configuration*), pemetaan sudut ke nilai analog (`0–4095`), serta dukungan visualisasi simulasi 3D Python (`VPython`).

## Spesifikasi & Parameter Utama

| Parameter | Nilai | Keterangan |
| :--- | :--- | :--- |
| Panjang Link 1 ($L_1$) | `31.0` | Satuan konsisten dengan koordinat target (mis. cm) |
| Panjang Link 2 ($L_2$) | `31.0` | Satuan konsisten dengan koordinat target (mis. cm) |
| Jangkauan Maksimum | `62.0` | $r_{\text{maks}} = L_1 + L_2$ |
| Batas Sudut Servo (`MAX_ANGLE`) | `200.0°` | Rentang sudut kerja valid (`0.0°` – `200.0°`) |
| Resolusi Analog (`MAX_ANALOG`) | `4095.0` | Pemetaan sudut ke perintah analog (`0` – `4095`) |
| Baud Rate Serial | `115200` | Output log sudut & perintah servo |

## Ringkasan Rumus Kinematika

1. **Jarak Target ($r$)**
   $$r^2 = x_{\text{EE}}^2 + y_{\text{EE}}^2, \qquad r = \sqrt{r^2}$$
2. **Validasi Jangkauan**
   - Titik ditolak jika $r > (L_1 + L_2)$ atau $r = 0.0$.
3. **Sudut Vektor & Aturan Kosinus**
   $$\alpha = \operatorname{atan2}(y_{\text{EE}}, x_{\text{EE}}), \qquad \cos\beta = \frac{L_1^2 + r^2 - L_2^2}{2 L_1 r}, \qquad \beta = \arccos(\cos\beta)$$
4. **Solusi Utama & Alternatif**
   - Mengevaluasi pasangan sudut utama dan cabang alternatif (`PI - theta2_rad`, `alpha - beta`) bila solusi pertama berada di luar rentang `0°–200°`.
   - Melakukan *clamping* nilai trigonometri ke `[-1.0, 1.0]` untuk mencegah `NaN` akibat *floating-point drift*.

## Struktur Repositori (Contoh)

```text
Simulasi_ASTRAI/
├── src/
│   └── main.cpp              # Firmware IK 2-DOF (Arduino / ESP32)
├── sim/
│   ├── wokwi_3d_sim.py       # Simulasi 3D VPython
│   └── wokwi_3d_pro.py       # Eksperimen visualisasi lanjutan
└── README.md
