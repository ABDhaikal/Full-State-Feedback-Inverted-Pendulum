"""
KALIBRASI ENCODER POSISI - membaca jumlah count (ESP32, MicroPython)
====================================================================
Cara pakai:
  1. Letakkan titik acuan cart tepat di tanda AWAL penggaris.
  2. Jalankan program. Count di-nol-kan saat program mulai.
  3. Geser cart PELAN dengan tangan sampai tanda AKHIR (sejauh JARAK_CM).
  4. Tekan Ctrl+C. Count akhir dicetak.
  5. Catat count akhir ke hitung_cm_per_count.py.
  Ulangi 3-5 kali, ke kanan dan ke kiri.
"""
import time
from machine import Pin, Encoder

JARAK_CM = 20.0          # jarak tanda awal -> akhir di penggaris (hanya untuk ditampilkan)
PIN_A, PIN_B = 35, 19    # encoder posisi

enc = Encoder(0, Pin(PIN_A, Pin.IN, Pin.PULL_UP), Pin(PIN_B, Pin.IN, Pin.PULL_UP),
              phases=4, filter_ns=2000)
enc.value(0)

print("Count = 0. Geser cart sejauh {} cm, lalu tekan Ctrl+C.".format(JARAK_CM))
terakhir = None
try:
    while True:
        c = enc.value()
        if c != terakhir:
            print("count =", c)
            terakhir = c
        time.sleep_ms(200)
except KeyboardInterrupt:
    c = enc.value()
    print("\nCOUNT AKHIR = {}  untuk {} cm".format(c, JARAK_CM))
