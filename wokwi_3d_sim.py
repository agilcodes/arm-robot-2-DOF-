import serial
import re
import math
from vpython import *


WOKWI_URL = 'rfc2217://localhost:4000'
print(f"Menghubungkan ke Wokwi Serial di {WOKWI_URL}...")
ser = serial.serial_for_url(WOKWI_URL, baudrate=115200, timeout=0.1)
print("Terhubung! Menunggu output dari ESP32...")


scene = canvas(
    title='<b>Wokwi ESP32 + Python 3D Visualizer (2-DOF Manipulator)</b><br>',
    width=900, height=550,
    background=color.gray(0.12)
)
scene.camera.pos = vector(0, 15, 95)
scene.camera.axis = vector(0, -5, -95)

L1 = 31.0
L2 = 31.0
MAX_ANGLE = 200.0
MAX_ANALOG = 4095.0


arrow(pos=vector(0,0,0), axis=vector(68,0,0), shaftwidth=0.3, color=color.gray(0.5))
label(pos=vector(70,0,0), text='X', box=False, color=color.white)
arrow(pos=vector(0,0,0), axis=vector(0,68,0), shaftwidth=0.3, color=color.gray(0.5))
label(pos=vector(0,70,0), text='Y', box=False, color=color.white)
ring(pos=vector(0,0,-1), axis=vector(0,0,1), radius=L1+L2, thickness=0.2, color=color.gray(0.3))

# Objek 3D Robot
base = cylinder(pos=vector(0, 0, -2), axis=vector(0, 0, 4), radius=3.5, color=color.white)
link1 = cylinder(pos=vector(0, 0, 0), axis=vector(L1, 0, 0), radius=1.4, color=color.red)
joint2 = sphere(pos=vector(L1, 0, 0), radius=2.1, color=color.orange)
link2 = cylinder(pos=vector(L1, 0, 0), axis=vector(0, L2, 0), radius=1.1, color=color.cyan)
end_effector = sphere(pos=vector(L1, L2, 0), radius=1.6, color=color.green, make_trail=True)

status_label = wtext(text='<b>Log Serial Wokwi:</b><br>Menunggu data...<br>')

# State sudut untuk animasi mulus (default awal 0 derajat)
current_t1 = 0.0
current_t2 = 0.0
target_t1 = 0.0
target_t2 = 0.0

def render_arm(t1_deg, t2_deg):
    t1 = math.radians(t1_deg)
    # Perbaikan: dikurangi 90 derajat agar saat theta2 = 0 posisi siku menekuk ke kanan sesuai gambar soal
    t2_global = t1 + math.radians(-90.0 + t2_deg)
    
    x1 = L1 * math.cos(t1)
    y1 = L1 * math.sin(t1)
    
    x2 = x1 + L2 * math.cos(t2_global)
    y2 = y1 + L2 * math.sin(t2_global)
    
    link1.axis = vector(x1, y1, 0)
    joint2.pos = vector(x1, y1, 0)
    link2.pos = vector(x1, y1, 0)
    link2.axis = vector(x2 - x1, y2 - y1, 0)
    end_effector.pos = vector(x2, y2, 0)

render_arm(current_t1, current_t2)

# Regex untuk menangkap format output asli kode C++ kamu:
# "Servo 1 set to 1843 analog value"
pattern = re.compile(r"Servo\s+(\d+)\s+set\s+to\s+(\d+)\s+analog\s+value")

# 3. Loop Utama: Baca Serial Wokwi & Render 3D
while True:
    rate(60)
    
    if ser.in_waiting > 0:
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                print("[Wokwi]:", line)
                status_label.text += f"{line}<br>"
                
                # Cek apakah baris cocok dengan output setJointServo()
                match = pattern.search(line)
                if match:
                    servo_id = int(match.group(1))
                    analog_val = int(match.group(2))
                    
                    # Konversi balik nilai analog (0-4095) ke sudut (0-200 derajat)
                    angle_deg = (analog_val / MAX_ANALOG) * MAX_ANGLE
                    
                    if servo_id == 1:
                        target_t1 = angle_deg
                    elif servo_id == 2:
                        target_t2 = angle_deg
                        
        except Exception as e:
            print("Error membaca serial:", e)

    # Animasi pergerakan menuju sudut target dari Wokwi
    diff1 = target_t1 - current_t1
    diff2 = target_t2 - current_t2
    if abs(diff1) > 0.05 or abs(diff2) > 0.05:
        current_t1 += diff1 * 0.08
        current_t2 += diff2 * 0.08
        render_arm(current_t1, current_t2)