
import math
import time
from machine import Pin, PWM, Encoder

# =================== PARAMETER SWING-UP ===================
TARGET_DEG = 7.0       # berhenti saat |phi| <= ini (10 deg dari tegak = 170 deg dari bawah)
D_CM = 10.0              # jarak ayunan cart total; cart didorong sampai +-D/2 dari tengah
PHID_MIN = 0.5          # |phi_dot| minimum agar lintasan titik bawah dianggap sah [rad/s]: mencegah pembalikan palsu akibat derau
PWM_MAG = 1.0           # besar PWM saat mendorong (1.0 = 100%)

# =================== PIN ===================
PIN_IN1 = 26            # pin arah 1
PIN_IN2 = 25            # pin arah 2
PIN_PWM = 27            # pin PWM
PWM_FREQ = 1000         # Hz

POS_PIN_A, POS_PIN_B = 35, 19        # encoder posisi
ANG_PIN_A, ANG_PIN_B = 33, 34        # encoder sudut
POS_CM_PER_COUNT = 20.0 / 4757.0    # kalibrasi: 20 cm = 4757 count
ANG_DEG_PER_COUNT = 360.0 / (1000 * 4)

SIGN_X = -1              # 1 atau -1
SIGN_A = 1             # 1 atau -1

# =================== LOOP ===================
TS_MS = 5               # periode sampling [ms] = 200 Hz
TS_S = TS_MS / 1000.0
PRINT_EVERY = 10        # cetak tiap 10 sampel (0.05 s)

M_PER_COUNT = POS_CM_PER_COUNT / 100.0 * SIGN_X
RAD_PER_COUNT = math.radians(ANG_DEG_PER_COUNT) * SIGN_A


# =================== Motor ===================
in1 = Pin(PIN_IN1, Pin.OUT, value=0)
in2 = Pin(PIN_IN2, Pin.OUT, value=0)
pwm = PWM(Pin(PIN_PWM))
pwm.freq(PWM_FREQ)
pwm.duty_u16(0)


def run_motor(u):
    """u: PWM bertanda -1..1 (positif = cart ke x positif)."""
    u = max(-1.0, min(1.0, u))
    if u == 0:
        stop_motor()
        return
    in1.value(1 if u > 0 else 0)
    in2.value(0 if u > 0 else 1)
    pwm.duty_u16(int(abs(u) * 65535))


def stop_motor():
    """Motor berputar bebas (coast), BUKAN rem."""
    pwm.duty_u16(0)
    in1.value(0)
    in2.value(0)


# =================== Encoder ===================
enc_pos = Encoder(0, Pin(POS_PIN_A, Pin.IN), Pin(POS_PIN_B, Pin.IN), phases=4, filter_ns=2000)
enc_ang = Encoder(1, Pin(ANG_PIN_A, Pin.IN), Pin(ANG_PIN_B, Pin.IN), phases=4, filter_ns=2000)


# =================== Program utama ===================
def main():
    stop_motor()
    print("Cart di TENGAH rel, pendulum MENGGANTUNG diam.")
    for s in (3, 2, 1):
        print("  mulai dalam {} ...".format(s))
        time.sleep(1)

    # posisi saat ini: x = 0, phi = pi (menggantung)
    p0 = enc_pos.value()
    a0 = enc_ang.value()
    p_lalu, a_lalu = p0, a0
    x_dot = 0.0
    phi_dot = 0.0

    half = D_CM / 200.0                 # setengah jarak ayunan [m]
    target = math.radians(TARGET_DEG)
    arah = 1                            # arah dorongan saat ini
    phi_lalu = math.pi                  # phi sampel sebelumnya (untuk deteksi lewat titik bawah)
    n = 0

    print("{:>6} {:>7} {:>9} {:>9} {:>11} {:>5}".format(
        "t[s]", "x[cm]", "xd[cm/s]", "phi[deg]", "phid[deg/s]", "PWM"))

    t_mulai = time.ticks_ms()
    t_next = time.ticks_us()
    while True:
        while time.ticks_diff(t_next, time.ticks_us()) > 0:
            pass
        t_next = time.ticks_add(t_next, TS_MS * 1000)

        # ---- baca state ----
        pc = enc_pos.value()
        ac = enc_ang.value()
        x = (pc - p0) * M_PER_COUNT
        phi = (ac - a0) * RAD_PER_COUNT + math.pi                # mulai dari pi (bawah)
        phi = (phi + math.pi) % (2 * math.pi) - math.pi          # bungkus ke [-pi, pi)
        phi_dot = (ac - a_lalu) * RAD_PER_COUNT / TS_S        # kecepatan langsung, tanpa filter
        x_dot = (pc - p_lalu) * M_PER_COUNT / TS_S            # kecepatan langsung, tanpa filter
        p_lalu, a_lalu = pc, ac

        # ---- target tercapai ----
        if abs(phi) <= target:
            stop_motor()
            dt = time.ticks_diff(time.ticks_ms(), t_mulai) / 1000.0
            print("Target sudut tercapai dalam {:.2f} s".format(dt))
            break

        # ---- lewat titik bawah: phi berganti tanda di sekitar +-180 deg ----
        # cart didorong BERLAWANAN arah gerak ujung pendulum, tepat saat pendulum paling cepat
        if (phi > 0) != (phi_lalu > 0) and abs(phi) > math.pi / 2 and abs(phi_dot) > PHID_MIN:
            arah = -1 if phi_dot > 0 else 1
        phi_lalu = phi

        # ---- bang-bang: dorong penuh sampai +-D/2 dari tengah, lalu coast ----
        if x * arah < half:
            u = arah * PWM_MAG
            run_motor(u)
        else:
            u = 0.0
            stop_motor()

        # ---- tormonitor ketua ----
        n += 1
        if n % PRINT_EVERY == 0:
            t = time.ticks_diff(time.ticks_ms(), t_mulai) / 1000.0
            print("{:6.2f} {:7.2f} {:9.2f} {:9.1f} {:11.1f} {:5.1f}".format(
                t, x * 100, x_dot * 100, math.degrees(phi), math.degrees(phi_dot), u))


try:
    main()
except KeyboardInterrupt:
    print("\nDihentikan.")
finally:
    stop_motor()               
