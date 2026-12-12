import serial 
import time 
from datetime import datetime 

total = 0
last_total = 0
start = time.monotonic()
last_print = start
PORT = "COM7"
BAUD = 250000
name = datetime.now().strftime("expA_%Y-%m-%d_%H%M%S.bin")
ser = serial.Serial(PORT, BAUD, timeout=1)
ser.set_buffer_size(rx_size=1_000_000)
with open(name, "wb") as data, open(name + ".txt", "w", encoding="utf-8") as log:
	print(f"Recording to {name} Ctrl+C to stop")
	try:
		while True:
			chunk = ser.read(4096)
			data.write(chunk)
			total += len(chunk)
			now = time.monotonic()
			if now - last_print >= 10:
				rate = (total - last_total)/(now - last_print)
				last_print = now 
				last_total = total
				print(f"seconds since {now-start:.0f}, total: {total:.0f}, rate {rate:.0f}")
				log.write(f"seconds since {now-start:.0f}, total: {total:.0f}, rate {rate:.0f} \n")
				data.flush()
				log.flush()
	except KeyboardInterrupt:
		ser.close()
		print(f"total: {total}")