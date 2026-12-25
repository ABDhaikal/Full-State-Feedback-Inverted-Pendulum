import math
import time
from machine import Pin, PWM, Encoder

# =================== GAIN K  ===================
#K = [-15.0428, -13.7017, 25.1622, 3.5320]     # dari param_pendulum.m (place), C_V hasil least square
K = [-14.6410, -13.5306, 24.9137, 3.4990]
S_REF = [0.0, 0.0, 0.0, 0.0]  # target

# =================== PARAMETER CART (hasil identifikasi) ===================
M = 0.35                # massa cart [kg]
BETA = 7.945            # penguatan motor [m/s^2 per PWM] = 2.7806 N / M, dari least square (K = 0.027806 N per 1% PWM)
C_V = 16.834            # redaman cart [1/s] = b/(M+m) = 5.9016/0.35058, least square 5 percobaan
ALPHA = C_V             # b least square sudah termasuk GGL balik -> kompensasi GGL tambahan = 0
C_C = 2.3009            # gesek Coulomb cart [m/s^2] = Fc/(M+m) = 0.8067/0.35058, least square 5 percobaan
FC = M * C_C            # gesek Coulomb cart [N]
F_MIN = 0.01            # di bawah ini gaya dianggap nol 

# =================== PIN ===================
PIN_IN1 = 26            # pin arah 1
PIN_IN2 = 25            # pin arah 2
PIN_PWM = 27            # pin PWM
PWM_FREQ = 1000         # Hz

POS_PIN_A, POS_PIN_B = 35, 19        # encoder posisi
ANG_PIN_A, ANG_PIN_B = 33, 34        # encoder sudut
POS_CM_PER_COUNT = 20.0 / 4757.0    # kalibrasi: 20 cm = 4757 count
ANG_DEG_PER_COUNT = 360.0 / (1000 * 4)

SIGN_X = -1              # 1 atau -1, lihat CARA PAKAI langkah 1
SIGN_A = 1             # 1 atau -1

# =================== PENGATURAN LOOP & PENGAMAN ===================
TS_MS = 5               # periode sampling [ms] = 200 Hz
TS_S = TS_MS / 1000.0
X_LIMIT_CM = 10.0       # motor dilepas jika |x| melebihi ini
FALL_DEG = 30.0         # pendulum dianggap jatuh jika |phi| melebihi ini
PRINT_EVERY = 40        # cetak tiap 40 sampel (0.2 s)

M_PER_COUNT = POS_CM_PER_COUNT / 100.0 * SIGN_X
RAD_PER_COUNT = math.radians(ANG_DEG_PER_COUNT) * SIGN_A


# =================== Motor ===================
in1 = Pin(PIN_IN1, Pin.OUT, value=0)
in2 = Pin(PIN_IN2, Pin.OUT, value=0)
pwm = PWM(Pin(PIN_PWM))
pwm.freq(PWM_FREQ)
pwm.duty_u16(0)


def motor_jalan(u):
    """u: PWM bertanda -1..1 (positif = cart ke x positif)."""
    u = max(-1.0, min(1.0, u))
    if u == 0:
        stop_motor()
        return
    in1.value(1 if u > 0 else 0)
    in2.value(0 if u > 0 else 1)
    pwm.duty_u16(int(abs(u) * 65535))


def stop_motor():
    pwm.duty_u16(0)
    in1.value(0)
    in2.value(0)


def force_to_pwm(F, x_dot):
    """
      1. Kompensasi gesek Coulomb : F_total = F + FC*sign(F)
      2. Kompensasi GGL balik     : + M*(ALPHA - C_V)*x_dot
      3. Model motor              : PWM = F_motor / (M*BETA)
    """
    if abs(F) < F_MIN:
        return 0.0
    F_total = F + (FC if F > 0 else -FC)
    F_motor = F_total + M * (ALPHA - C_V) * x_dot
    return max(-1.0, min(1.0, F_motor / (M * BETA)))


# =================== Encoder ===================
enc_pos = Encoder(0, Pin(POS_PIN_A, Pin.IN), Pin(POS_PIN_B, Pin.IN), phases=4, filter_ns=2000)
enc_ang = Encoder(1, Pin(ANG_PIN_A, Pin.IN), Pin(ANG_PIN_B, Pin.IN), phases=4, filter_ns=2000)


# =================== Program utama ===================
def main():
    stop_motor()
    print("Pegang pendulum TEGAK, cart di TENGAH rel.")
    for s in (3, 2, 1):
        print("  mulai dalam {} ...".format(s))
        time.sleep(1)

    p0 = enc_pos.value()
    a0 = enc_ang.value()
    p_lalu, a_lalu = p0, a0
    x_dot = 0.0
    phi_dot = 0.0

    print("{:>7} {:>9} {:>9} {:>11} {:>7} {:>7}".format(
        "x[cm]", "xd[cm/s]", "phi[deg]", "phid[deg/s]", "F[N]", "PWM"))

    n = 0
    t_next = time.ticks_us()
    while True:
        while time.ticks_diff(t_next, time.ticks_us()) > 0:
            pass
        t_next = time.ticks_add(t_next, TS_MS * 1000)

        # ---- baca state ----
        pc = enc_pos.value()
        ac = enc_ang.value()
        x = (pc - p0) * M_PER_COUNT
        phi = (ac - a0) * RAD_PER_COUNT
        phi = (phi + math.pi) % (2 * math.pi) - math.pi          # bungkus ke [-pi, pi)
        x_dot = (pc - p_lalu) * M_PER_COUNT / TS_S            # kecepatan langsung, tanpa filter
        phi_dot = (ac - a_lalu) * RAD_PER_COUNT / TS_S        # kecepatan langsung, tanpa filter
        p_lalu, a_lalu = pc, ac

        # ---- pengaman ----
        if abs(x) * 100 > X_LIMIT_CM:
            stop_motor()
            print("BERHENTI: cart mencapai batas rel (x = {:.1f} cm)".format(x * 100))
            break

        # ----state feedback ----
        s = (x, x_dot, phi, phi_dot)
        F = -(K[0] * (s[0] - S_REF[0]) + K[1] * (s[1] - S_REF[1])
              + K[2] * (s[2] - S_REF[2]) + K[3] * (s[3] - S_REF[3]))
        u = force_to_pwm(F, x_dot)
        motor_jalan(u)

        # ---- tormonitor ketua ----
        n += 1
        if n % PRINT_EVERY == 0:
            print("{:7.2f} {:9.2f} {:9.2f} {:11.1f} {:7.2f} {:7.2f}".format(
                x * 100, x_dot * 100, math.degrees(phi), math.degrees(phi_dot), F, u))


try:
    main()
except KeyboardInterrupt:
    print("\n.")
finally:
    stop_motor()             
