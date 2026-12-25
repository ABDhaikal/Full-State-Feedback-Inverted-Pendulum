
import time
import array
from machine import Pin, PWM, Encoder

# =================== Nguji ===================
PWM_PERSEN = 100         # 0 - 100
ARAH = 1                # 1 atau -1
LAMA_PULSA_S = 0.40     # lama motor aktif sebelum dilepas (detik)
JARAK_MAKS_CM = 12.0    # pengaman: motor dilepas jika cart sudah bergerak sejauh ini

# =================== PIN ===================
PIN_IN1 = 25            # pin arah 1
PIN_IN2 = 26            # pin arah 2
PIN_PWM = 27            # pin PWM
PWM_FREQ = 1000         # Hz

POS_PIN_A, POS_PIN_B = 35, 19        # encoder posisi
ANG_PIN_A, ANG_PIN_B = 33, 34        # encoder sudut
POS_CM_PER_COUNT = -28.0 / 6615.0
ANG_DEG_PER_COUNT = 360.0 / (1000 * 4)


# =================== Nguji ===================
TS_MS = 5               # sampling 200 Hz
MAKS_REKAM_S = 3.0      # batas lama rekaman


# =================== Motor ===================
in1 = Pin(PIN_IN1, Pin.OUT, value=0)
in2 = Pin(PIN_IN2, Pin.OUT, value=0)
pwm = PWM(Pin(PIN_PWM))
pwm.freq(PWM_FREQ)
pwm.duty_u16(0)


def motor_jalan(persen, arah):
    in1.value(1 if arah > 0 else 0)
    in2.value(0 if arah > 0 else 1)
    pwm.duty_u16(int(persen / 100 * 65535))


def motor_lepas():
    """Motor berputar bebas (coast), BUKAN rem."""
    pwm.duty_u16(0)
    in1.value(0)
    in2.value(0)


# =================== Encoder ===================
enc_pos = Encoder(0, Pin(POS_PIN_A, Pin.IN), Pin(POS_PIN_B, Pin.IN), phases=4, filter_ns=2000)
enc_ang = Encoder(1, Pin(ANG_PIN_A, Pin.IN), Pin(ANG_PIN_B, Pin.IN), phases=4, filter_ns=2000)


# =================== Uji ===================
def uji():
    n_maks = int(MAKS_REKAM_S * 1000 / TS_MS)
    n_pulsa = int(LAMA_PULSA_S * 1000 / TS_MS + 0.5)
    bx = array.array("i", [0] * n_maks)      # posisi (count)
    ba = array.array("i", [0] * n_maks)      # sudut (count)
    bu = bytearray(n_maks)                   # 1 = motor aktif pada interval ini

    print("PWM {}%  arah {}  pulsa {:.2f} s".format(PWM_PERSEN, ARAH, LAMA_PULSA_S))
    for s in (3, 2, 1):
        print("  mulai dalam {} ...".format(s))
        time.sleep(1)

    p0 = enc_pos.value()
    a0 = enc_ang.value()
    jalan = True
    k_lepas = n_maks
    n = 0
    motor_jalan(PWM_PERSEN, ARAH)
    t_next = time.ticks_us()
    for k in range(n_maks):
        while time.ticks_diff(t_next, time.ticks_us()) > 0:
            pass
        t_next = time.ticks_add(t_next, TS_MS * 1000)

        bx[k] = enc_pos.value() - p0
        ba[k] = enc_ang.value() - a0
        n = k + 1
        if jalan:
            if k + 1 >= n_pulsa or abs(bx[k] * POS_CM_PER_COUNT) >= JARAK_MAKS_CM:
                motor_lepas()
                jalan = False
                k_lepas = k
        elif k - k_lepas >= 40 and abs(bx[k] - bx[k - 40]) <= 1:
            break                            # diam 0.2 s -> selesai
        bu[k] = 1 if jalan else 0
    motor_lepas()

    # ---------- Cetak data ----------
    print("#BEGIN uji pwm={:.2f} arah={} pulsa_s={:.3f} ts_us={}".format(
        PWM_PERSEN / 100, ARAH, LAMA_PULSA_S, TS_MS * 1000))
    print("t_s,x_cm,theta_deg,pwm_persen")
    for k in range(n):
        print("{:.3f},{:.3f},{:.2f},{}".format(
            k * TS_MS / 1000, bx[k] * POS_CM_PER_COUNT, ba[k] * ANG_DEG_PER_COUNT,
            PWM_PERSEN if bu[k] else 0))
    print("#END")


try:
    uji()
finally:
    motor_lepas()               # motor selalu mati saat program berhenti