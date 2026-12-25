
import time
from machine import Pin, Encoder

JUMLAH_PUTARAN = 1       # putaran penuh yang dilakukan (hanya untuk ditampilkan)
PIN_A, PIN_B = 33, 34    # encoder sudut

enc = Encoder(1, Pin(PIN_A, Pin.IN, Pin.PULL_UP), Pin(PIN_B, Pin.IN, Pin.PULL_UP),
              phases=4, filter_ns=2000)
enc.value(0)

print("Count = 0. Putar pendulum {} putaran, biarkan diam, lalu tekan Ctrl+C.".format(JUMLAH_PUTARAN))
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
    print("\nCOUNT AKHIR = {}  untuk {} putaran".format(c, JUMLAH_PUTARAN))
