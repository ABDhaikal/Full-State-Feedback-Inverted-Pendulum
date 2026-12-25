
import time
from machine import Pin, Encoder

# =================== PIN ===================
PIN_IN1 = 25            # pin arah 1
PIN_IN2 = 26            # pin arah 2
PIN_PWM = 27            # pin PWM
PWM_FREQ = 1000         # Hz

POS_PIN_A, POS_PIN_B = 35, 19        # encoder posisi
ANG_PIN_A, ANG_PIN_B = 33, 34        # encoder sudut
POS_CM_PER_COUNT = -28.0 / 6615.0
ANG_DEG_PER_COUNT = 360.0 / (1000 * 4)


SIGN_X = -1              # 1 atau -1
SIGN_A = 1              # 1 atau -1 (sudah dicek: ujung ke kanan -> sudut bertambah)

# =================== Motor dimatikan ===================
Pin(PIN_IN1, Pin.OUT, value=0)
Pin(PIN_IN2, Pin.OUT, value=0)
Pin(PIN_PWM, Pin.OUT, value=0)

# =================== Encoder ===================
enc_pos = Encoder(0, Pin(POS_PIN_A, Pin.IN), Pin(POS_PIN_B, Pin.IN), phases=4, filter_ns=2000)
enc_ang = Encoder(1, Pin(ANG_PIN_A, Pin.IN), Pin(ANG_PIN_B, Pin.IN), phases=4, filter_ns=2000)
enc_pos.value(0)
enc_ang.value(0)

print("Count = 0. Gerakkan cart dan pendulum. Ctrl+C untuk berhenti.")
print("{:>10} {:>9} {:>10} {:>10}".format("count_pos", "x[cm]", "count_ang", "sudut[deg]"))
try:
    while True:
        cp = enc_pos.value()
        ca = enc_ang.value()
        x_cm = cp * POS_CM_PER_COUNT * SIGN_X
        sudut = ca * ANG_DEG_PER_COUNT * SIGN_A
        print("{:10d} {:9.2f} {:10d} {:10.2f}".format(cp, x_cm, ca, sudut))
        time.sleep_ms(200)
except KeyboardInterrupt:
    print("\nAkhir: count_pos = {}, x = {:.2f} cm | count_ang = {}, sudut = {:.2f} deg".format(
        enc_pos.value(), enc_pos.value() * POS_CM_PER_COUNT * SIGN_X,
        enc_ang.value(), enc_ang.value() * ANG_DEG_PER_COUNT * SIGN_A))
