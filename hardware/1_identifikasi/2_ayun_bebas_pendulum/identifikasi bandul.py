import time
from machine import Pin, Encoder

# ===== Parameter (copas) : count ke cm & count ke deg =====
POS_PIN_A, POS_PIN_B = 35, 19        # encoder posisi
ANG_PIN_A, ANG_PIN_B = 33, 34        # encoder sudut
POS_CM_PER_COUNT = 20.0 / 4757.0    # kalibrasi: 20 cm = 4757 count
ANG_DEG_PER_COUNT = 360.0 / 4000

SUDUT_AWAL = 20.0       # syarat sudut awal (deg)
BATAS_LEPAS = 1.0       # dianggap lepas jika sudut turun 1 deg dari puncak
TOL_DIAM = 0.2          # dianggap diam jika perubahan sudut < 0.2 deg
WAKTU_DIAM = 2000       # diam selama 2 detik (ms)
TIME_SAMPLING = 5       # periode sampling (ms) = 200 Hz

PIN_IN1 = 26            # pin arah 1
PIN_IN2 = 25            # pin arah 2
PIN_PWM = 27            # pin PWM
PWM_FREQ = 1000         # Hz

SIGN_X = -1              # 1 atau -1
SIGN_A = 1             # 1 atau -1

# Encoder (nol saat program dijalankan, bandul diam di bawah)
enc_pos = Encoder(0, Pin(POS_PIN_A), Pin(POS_PIN_B), phases=4)
enc_ang = Encoder(1, Pin(ANG_PIN_A), Pin(ANG_PIN_B), phases=4)
enc_pos.value(0)
enc_ang.value(0)

def baca():
    cm = enc_pos.value() * POS_CM_PER_COUNT
    deg = enc_ang.value() * ANG_DEG_PER_COUNT
    return cm, deg

# ===== 1. Sudut >= 20 ? (False -> wait) =====
print("Angkat bandul sampai >= 20 deg ...")
while True:
    cm, deg = baca()
    print(deg)
    if abs(deg) >= SUDUT_AWAL:
        break
    time.sleep_ms(10)

# ===== 2. Deteksi lepas =====
print("Siap, silakan lepas bandul")
puncak = abs(deg)
while True:
    cm, deg = baca()
    if abs(deg) > puncak:
        puncak = abs(deg)                   # masih diangkat lebih tinggi
    elif abs(deg) < puncak - BATAS_LEPAS:
        break                               # sudut turun -> bandul lepas
    time.sleep_ms(1)

# ===== 3. Serial print (time, cm, deg) =====
# ===== 4. Cek sudut terakhir: diam 2 detik -> end =====
print("t_s,pos_cm,sudut_deg")
t0 = time.ticks_ms()
t_next = t0
deg_ref = deg
t_ref = t0

while True:
    now = time.ticks_ms()
    if time.ticks_diff(now, t_next) >= 0:
        t_next = time.ticks_add(t_next, TIME_SAMPLING)
        cm, deg = baca()
        print("{:.3f},{:.3f},{:.2f}".format(time.ticks_diff(now, t0) / 1000, cm, deg))

        if abs(deg - deg_ref) > TOL_DIAM:
            deg_ref = deg                   # masih bergerak -> reset timer diam
            t_ref = now
        elif time.ticks_diff(now, t_ref) >= WAKTU_DIAM:
            break                           # diam 2 detik -> selesai

# ===== End =====
print("Selesai")