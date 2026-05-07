import serial
from .rcutils import *

serial_port = serial.Serial("/dev/ttyAMA0", 19200)

class ParserState(IntEnum):
	AWAITING_START = 1
	AWAITING_DATA = 2
	PACKET_READY = 3

class PacketParser:
	def __init__(self):
		self.state = ParserState.AWAITING_START
		self.bytesRead = 0
		self.buffer = RingBuffer(9)
		self.pckt = Packet()
		pass

	def feed(self, value):
		numeric_value = int.from_bytes(value, byteorder="little")

		if self.state == ParserState.AWAITING_START or self.state == ParserState.PACKET_READY:
			if numeric_value == 170:
				self.state = ParserState.AWAITING_DATA
				self.buffer.write(numeric_value)
				self.bytesRead += 1
		else:
			self.buffer.write(numeric_value)
			self.bytesRead += 1
			if self.bytesRead == 8:
				self.pckt.fromBuffer(self.buffer)
				if self.pckt.checksum != self.pckt.calculateChecksum():
					print("ERROR: Packet checksum does not match \n")
					self.state = ParserState.AWAITING_START
				else:
					self.state = ParserState.PACKET_READY
				self.bytesRead = 0

	def show_packet(self):
		if self.state == ParserState.PACKET_READY:
			print(self.pckt)
			self.state = ParserState.AWAITING_START


if __name__ == "__main__":

	try:
		parser = PacketParser()
		while True:
			d = serial_port.read(1)
			parser.feed(d)
			parser.show_packet()
	except KeyboardInterrupt:
		serial_port.close()

