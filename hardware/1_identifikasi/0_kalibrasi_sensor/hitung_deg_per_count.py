
JUMLAH_PUTARAN = 1       # putaran penuh tiap percobaan
COUNT = [4000]           # count akhir tiap percobaan (GANTI dengan hasil ukur; 4000 = nilai nominal)

n = len(COUNT)
c = [abs(x) for x in COUNT]
rata = sum(c) / n
sd = (sum((x - rata) ** 2 for x in c) / (n - 1)) ** 0.5 if n > 1 else 0.0
deg_total = 360.0 * JUMLAH_PUTARAN

print("Jumlah percobaan : {}".format(n))
print("Count rata-rata  : {:.1f} +/- {:.1f} count untuk {} putaran".format(rata, sd, JUMLAH_PUTARAN))
print("count/putaran    : {:.1f}".format(rata / JUMLAH_PUTARAN))
print("deg/count        : {:.6f}".format(deg_total / rata))
print("rad/count        : {:.8f}".format(deg_total / rata * 3.141592653589793 / 180))
print("\nSalin ke program:  ANG_DEG_PER_COUNT = {:.6f}".format(deg_total / rata))
