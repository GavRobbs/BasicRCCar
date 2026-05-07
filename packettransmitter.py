import serial
import struct
import time
from .rcutils import *

serial_port = serial.Serial("/dev/ttyAMA0", 19200, timeout=0.2)

if __name__ == "__main__":

	#Set up our initial packet
	last_packet = Packet()
	sequence = 0
	current_values = [170, 0, 0, 1500 & 0xFF, (1500 >> 8) & 0xFF, 0, sequence]
	last_packet.fromInputValues(current_values)

	while True:
		time.sleep(0.06)
		try:
			serial_port.write(last_packet.asBytes())

			#Read and print the output from our dummy receiver
			line = serial_port.readline()
			if line:
				print(line.decode(errors="ignore").strip(), "\n")
		except KeyboardInterrupt:
			try:
				print("\nEnter the values you want as a comma-separated list of LSPEED, RSPEED, SERVO_POS, LIGHT_STATUS: ")
				newvalues = input()
				vals = newvalues.split(",")

				if len(vals) != 4:
					raise ValueError("You need to enter 4 values corresponding to left speed, right speed, servo_pos, light_status")

				vals = [int(v) for v in vals]
				validRange = all(-128 <= b <= 127 for b in [vals[0], vals[1]]) and (1000 <= vals[2] <= 2000) and (0 <= vals[3] <= 1)

				if not validRange:
					raise ValueError("""Left speed and right speed must be between -128 and 127 (inclusive), 
					servo position must be between 1000 and 2000 (inclusive) and light status must be 0 or 1""")

				sequence = (sequence + 1) % 256
				current_values = [170, vals[0], vals[1], vals[2] & 0xFF, (vals[2] >> 8) & 0xFF, vals[3], sequence]
				last_packet.fromInputValues(current_values)
			except KeyboardInterrupt:
				#If we press ctrl+c twice, we break the loop
				break
			except ValueError as v:
				print(v, "\n")

	serial_port.close()

