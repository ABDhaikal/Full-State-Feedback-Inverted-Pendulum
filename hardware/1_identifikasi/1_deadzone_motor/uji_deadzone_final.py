import math
import time
from machine import Pin, PWM, Encoder

# =================== PARAMETER PENGUJIAN ===================
DUTY_AWAL = 0.0         # duty awal ramp (0.0 = 0%)
LANGKAH = 0.01          # kenaikan duty per langkah (0.01 = 1%)
T_LANGKAH_MS = 150      # lama tiap langkah [ms]
AMBANG_CM = 0.1         # cart dianggap mulai bergerak jika bergeser lebih dari ini [cm]
JEDA_MS = 1000          # jeda antar arah [ms]

# =================== PIN ===================
PIN_IN1 = 26            # pin arah 1 (ditukar: IN1=1 -> cart ke KANAN / x positif)
PIN_IN2 = 25            # pin arah 2
PIN_PWM = 27            # pin PWM
PWM_FREQ = 1000         # Hz

POS_PIN_A, POS_PIN_B = 35, 19        # encoder posisi
ANG_PIN_A, ANG_PIN_B = 33, 34        # encoder sudut
POS_CM_PER_COUNT = 20.0 / 4757.0    # kalibrasi: 20 cm = 4757 count
ANG_DEG_PER_COUNT = 360.0 / 4000

SIGN_X = -1              # 1 atau -1
SIGN_A = 1              # 1 atau -1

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


# =================== Pengujian satu arah ===================
def cari_mulai_gerak(arah):
    p0 = enc_pos.value()
    duty = DUTY_AWAL
    n = 0
    print("{:>6} {:>8}".format("PWM[%]", "x[cm]"))
    while duty <= 1.0:
        run_motor(arah * duty)
        t_akhir = time.ticks_add(time.ticks_ms(), T_LANGKAH_MS)
        while time.ticks_diff(t_akhir, time.ticks_ms()) > 0:
            x_cm = (enc_pos.value() - p0) * M_PER_COUNT * 100
            if abs(x_cm) > AMBANG_CM:
                stop_motor()
                return duty
            n += 1
            if n % PRINT_EVERY == 0:
                print("{:6.0f} {:8.3f}".format(duty * 100, x_cm))
            time.sleep_ms(TS_MS)
        duty += LANGKAH
    stop_motor()
    return None


# =================== Program utama ===================
def main():
    stop_motor()
    for s in (3, 2, 1):
        print("  mulai dalam {} ...".format(s))
        time.sleep(1)

    hasil = {}
    for arah, nama in ((1, "KANAN"), (-1, "KIRI")):
        print("\n--- Arah {} ---".format(nama))
        d = cari_mulai_gerak(arah)
        hasil[nama] = d
        time.sleep_ms(JEDA_MS)

    print("\n=========== HASIL ===========")
    for nama in ("KANAN", "KIRI"):
        d = hasil[nama]
        if d is None:
            print("{:5}: tidak bergerak sampai PWM 100%".format(nama))
        else:
            print("{:5}: mulai bergerak pada PWM = {:.0f}%".format(nama, d * 100))


try:
    main()
except KeyboardInterrupt:
    print("\nDihentikan.")
finally:
    stop_motor()             