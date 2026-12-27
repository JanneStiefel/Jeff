import serial
from config import SERIAL_PORT, BAUD_RATE

arduino = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=2)

def send_command(cmd):
    print(f"Sending to Arduino: '{cmd}'")
    arduino.write((cmd + "\n").encode())
    response = arduino.readline().decode().strip()
    print(f"Arduino: {response}")

def get_distance():
    arduino.write(b"distance\n")
    response = arduino.readline().decode().strip()
    if response.startswith("DIST:"):
        return int(response.split(":")[1])
    return -1

def get_position():
    arduino.write(b"getposition\n")
    response = arduino.readline().decode().strip()
    if response.startswith("pos:"):
        try:
            r, l = response[4:].split(",")
            return int(r), int(l)
        except ValueError:
            print(f"[Position] Bad response: '{response}'")
            return None
    return None
