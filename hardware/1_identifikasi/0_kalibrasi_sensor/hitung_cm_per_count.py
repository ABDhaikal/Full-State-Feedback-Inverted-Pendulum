
JARAK_CM = 28.0          # jarak tanda awal -> akhir di penggaris [cm]
COUNT = [6615]           # count akhir tiap percobaan (data lama: 28 cm = 6615 count)

n = len(COUNT)
c = [abs(x) for x in COUNT]
rata = sum(c) / n
sd = (sum((x - rata) ** 2 for x in c) / (n - 1)) ** 0.5 if n > 1 else 0.0

print("Jumlah percobaan : {}".format(n))
print("Count rata-rata  : {:.1f} +/- {:.1f} count untuk {} cm".format(rata, sd, JARAK_CM))
print("cm/count         : {:.8f}".format(JARAK_CM / rata))
print("count/cm         : {:.2f}".format(rata / JARAK_CM))
if n > 1:
    print("Sebaran          : {:.2f} mm".format(sd * JARAK_CM / rata * 10))
print("\nSalin ke program:  POS_CM_PER_COUNT = {:.8f}".format(JARAK_CM / rata))
