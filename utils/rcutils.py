from functools import reduce

class RingBuffer:
	def __init__(self, size):
		self.values = [0 for i in range(0, size)]
		self.size = size
		self.head = 0
		self.tail = 0

	def write(self, value):
		#This ring buffer should have overwrite and wraparound behaviour, because we don't really want to block
		self.values[self.head] = value
		self.head = (self.head + 1) % self.size

	def read(self):
		result = self.values[self.tail]
		self.tail = (self.tail + 1) & self.size
		return result

class Packet:
	def __init__(self):
		self.header = 0
		self.lspeed = 0
		self.rspeed = 0
		self.servo_position = 0
		self.light_status = 0
		self.sequence = 0
		self.checksum = 0
		self.raws = []

	def loadRaws(self):
		self.header = self.raws[0]
		self.lspeed = (self.raws[1] - 256 if self.raws[1] >= 128 else self.raws[1])
		self.rspeed = (self.raws[2] - 256 if self.raws[2] >= 128 else self.raws[2])
		self.servo_position = (self.raws[4] << 8) | (self.raws[3] & 0xFF)
		self.light_status = self.raws[5]
		self.sequence = self.raws[6]
		self.checksum = self.raws[7]

	def fromInputValues(self, values):
		if len(values) != 7:
			raise ValueError("The input array should have 7 values exactly")

		inRange = all(-128 <= b <= 127 for b in values[1:3])

		if not inRange:
			raise ValueError("L/R speed should be between -128 and 127")

		self.raws = [val & 0xFF for val in values]
		self.raws.append(reduce(lambda x, y: x ^ y, self.raws[0:7], 0) & 0xFF)
		self.loadRaws()

	def fromBuffer(self, rb):
		self.raws = [rb.read() for i in range(0, 8)]
		self.loadRaws()

	def asBytes(self):
		return bytes(self.raws)

	def calculateChecksum(self):
		return reduce(lambda x, y: x ^ y, self.raws[0:7], 0) & 0xFF

	def __str__(self):
		return f"""HEADER: {self.header}, LSPEED: {self.lspeed}, RSPEED: {self.rspeed}, 
		SERVO_POSITION:{self.servo_position}, LIGHT: {self.light_status}, SEQ: {self.sequence} CHECKSUM: {self.checksum}"""
