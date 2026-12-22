import serial
import re
import math
from vpython import *


WOKWI_URL = 'rfc2217://localhost:4000'
print(f"Menghubungkan ke {WOKWI_URL}...")
ser = serial.serial_for_url(WOKWI_URL, baudrate=115200, timeout=0.1)

scene = canvas(
    title='<b>3D Robotic Workcell Simulator (Wokwi ESP32 + Python)</b><br>',
    width=1000, height=600,
    background=vector(0.22, 0.24, 0.27) # Abu-abu studio industri
)
# Posisi kamera miring 3D (Isometrik)
scene.camera.pos = vector(45, 35, 85)
scene.camera.axis = vector(-35, -15, -85)
scene.up = vector(0, 1, 0)

L1 = 31.0
L2 = 31.0
MAX_ANGLE = 200.0
MAX_ANALOG = 4095.0

# 3. Lingkungan Kerja 3D (Lantai, Meja Kerja, dan Pedestal Robot)
# Lantai / Meja Kerja berada di Y = -15 (di bawah pedestal)
floor = box(pos=vector(20, -16, 0), size=vector(140, 2, 90), color=vector(0.15, 0.16, 0.18))
work_table = box(pos=vector(35, -8, 0), size=vector(55, 14, 40), color=vector(0.28, 0.30, 0.33))

# Pedestal (Tiang penyangga dari lantai Y=-15 naik ke Joint 1 di Y=0)
pedestal_base = cylinder(pos=vector(0, -15, 0), axis=vector(0, 3, 0), radius=7, color=vector(0.2, 0.2, 0.22))
pedestal_column = cylinder(pos=vector(0, -12, 0), axis=vector(0, 12, 0), radius=4.5, color=vector(0.85, 0.85, 0.88))

# 4. Model 3D Manipulator (Body Putih + Aksen Oranye Industri)
joint1_housing = cylinder(pos=vector(0, 0, -3.5), axis=vector(0, 0, 7), radius=4.2, color=vector(0.2, 0.2, 0.22))
link1 = box(pos=vector(0, 0, 0), size=vector(L1, 4.5, 4.5), color=vector(0.92, 0.92, 0.94))
link1_accent = box(pos=vector(0, 0, 0), size=vector(L1*0.6, 2.0, 4.8), color=vector(1.0, 0.42, 0.0))

joint2_housing = cylinder(pos=vector(0, 0, -3), axis=vector(0, 0, 6), radius=3.2, color=vector(0.2, 0.2, 0.22))
link2 = box(pos=vector(0, 0, 0), size=vector(L2, 3.4, 3.4), color=vector(0.92, 0.92, 0.94))

# End-Effector / Gripper 3D
gripper_base = cylinder(pos=vector(0, 0, -1.8), axis=vector(0, 0, 3.6), radius=2.0, color=vector(0.15, 0.15, 0.15))
end_effector_tip = sphere(pos=vector(0, 0, 0), radius=1.2, color=vector(0.1, 0.9, 0.3), make_trail=True, retain=40)

# 5. Set HOME POSITION Realistis (Berdiri aman di atas meja: theta1 = 90°, theta2 = 0°)
HOME_T1 = 90.0
HOME_T2 = 0.0
current_t1 = HOME_T1
current_t2 = HOME_T2
target_t1 = HOME_T1
target_t2 = HOME_T2

def render_arm(t1_deg, t2_deg):
    t1 = math.radians(t1_deg)
    t2_global = t1 + math.radians(-90.0 + t2_deg)
    
    # Koordinat Joint 2
    x1 = L1 * math.cos(t1)
    y1 = L1 * math.sin(t1)
    
    # Koordinat End-Effector
    x2 = x1 + L2 * math.cos(t2_global)
    y2 = y1 + L2 * math.sin(t2_global)
    
    # Update posisi & orientasi Link 1 (box berpusat di titik tengah link)
    dir1 = vector(math.cos(t1), math.sin(t1), 0)
    link1.pos = vector(x1/2.0, y1/2.0, 0)
    link1.axis = dir1 * L1
    link1_accent.pos = vector(x1/2.0, y1/2.0, 0)
    link1_accent.axis = dir1 * (L1 * 0.6)
    
    # Update Joint 2
    joint2_housing.pos = vector(x1, y1, -3)
    
    # Update posisi & orientasi Link 2
    dir2 = vector(math.cos(t2_global), math.sin(t2_global), 0)
    link2.pos = vector((x1 + x2)/2.0, (y1 + y2)/2.0, 0)
    link2.axis = dir2 * L2
    
    # Update End-Effector
    gripper_base.pos = vector(x2, y2, -1.8)
    end_effector_tip.pos = vector(x2, y2, 0)

# Render posisi awal Home Position (tidak di bawah)
render_arm(current_t1, current_t2)
end_effector_tip.clear_trail()

status_label = wtext(text='<b>Log Serial Wokwi:</b><br>Robot siap di Home Position (90°, 0°). Menunggu data...<br>')
pattern = re.compile(r"Servo\s+(\d+)\s+set\s+to\s+(\d+)\s+analog\s+value")

# 6. Loop Utama
while True:
    rate(60)
    if ser.in_waiting > 0:
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line:
                print("[Wokwi]:", line)
                status_label.text += f"{line}<br>"
                match = pattern.search(line)
                if match:
                    servo_id = int(match.group(1))
                    analog_val = int(match.group(2))
                    angle_deg = (analog_val / MAX_ANALOG) * MAX_ANGLE
                    if servo_id == 1:
                        target_t1 = angle_deg
                    elif servo_id == 2:
                        target_t2 = angle_deg
        except Exception as e:
            print("Serial error:", e)

    diff1 = target_t1 - current_t1
    diff2 = target_t2 - current_t2
    if abs(diff1) > 0.05 or abs(diff2) > 0.05:
        current_t1 += diff1 * 0.08
        current_t2 += diff2 * 0.08
        render_arm(current_t1, current_t2)