import socket
from gpiozero import DigitalInputDevice
import json

UDP_IP = 12345678
UDP_PORT = 1234
beam01_PIN = 26
dev = {"door": None, "car": None, "rescue": None, "fault": None}
# ---------------------------------------------------------------------
def log(msg: str) -> None:
    print(f"[{now() - T0:7.2f}] {msg}", flush=True)

def beam_init():
    global beam01
    try:
        beam01 = DigitalInputDevice(beam01_PIN, pull_up = True)
        print("beam01 ready")
        return True
    except Exception as e:
        beam01 = None
        print(f"beam01 not ready: {e}")
        return False

def beam_read():
    global last_beam01_state, beam01_state
    
    if beam01 is None:
        return
    
    beam01_state = beam01.value

    if beam01_state != last_beam01_state:
        if beam01_state == 1:
            log("broken")
            last_beam01_state = beam01_state
        else:
            log("unbroken")
            last_beam01_state = beam01_state
    return beam01_state == 0
# ---------------------------------------------------------------------
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
 
beam01_enabled = beam_init()
while True:
    # 빔센서 활성화 상태시 빔센서 쓰기
    if beam01_enabled:
        isbroken = beam_read()
        if isbroken and dev["car"]=="moving":
    # 수행할 동작 입력
            data = dev["beam"] = "broken"
            sock.sendto(json.dumps(data).encode("utf-8"), (UDP_IP, UDP_PORT))