from gpiozero import DigitalInputDevice
from signal import pause

# GPIO 설정
SENSOR_PIN = 4

# 센서 상태 변수
sensor_state = 0
last_state = -1

# 센서 초기화 (내부 Pull-up 사용)
sensor = DigitalInputDevice(SENSOR_PIN, pull_up=True)
print("IR Breakbeam Sensor Ready")
try:
    while True:
        # 센서 상태 읽기
        sensor_state = sensor.value
        # 상태가 변경되었는지 확인
        if sensor_state != last_state:
            if sensor_state == 0:
                print("Broken")
            else:
                print("Unbroken")
            last_state = sensor_state
        # 10ms 대기
        from time import sleep
        sleep(0.01)
except KeyboardInterrupt:
    print("\nProgram stopped")
finally:
    sensor.close()
