# new_elev — 구조 리팩토링

원본: new_elev__1.ino. 모든 함수 본문 및 시그니처를 원본 그대로 이동했다. setup/loop의 순서와 NVS 초기화/복원은 그대로 ino에 남겼다. Config.h의 FW_VERSION은 포인터 자체도 const로 변경하여 헤더 다중 정의를 방지했다. 다른 상수는 원본 const 선언 그대로 유지한다. 전역 상태는 ElevatorState.cpp에서 한 번 정의하고 헤더에서 extern 선언한다. 버튼과 Preferences 객체는 각각 해당 모듈에서 정의한다.

## 함수 이동 및 의존 관계
헤더는 Arduino.h를 기본으로 사용하며 SerialComm은 ArduinoJson.h, FloorStorage는 Preferences.h를 추가한다. 모듈 간 호출은 cpp에서 헤더를 include하며 프로젝트 헤더 간 순환 include는 없다.

- **ElevatorState**: `isMoving`, `isRescuing`, `isNormalTrip`, `setMotion`, `setDoor`, `setRescue`
  - include: ElevatorState.h, Config.h, SerialComm.h
- **MotorControl**: `control_motor`, `stopMotor`, `beginRamp`, `updateRamp`, `startMovement`, `updateMotor`
  - include: MotorControl.h, Config.h, ElevatorState.h, SafetyControl.h, SerialComm.h
- **DoorControl**: `servo_write_deg`, `canOpenDoor`, `requestDoorOpen`, `requestDoorClose`, `updateDoor`
  - include: DoorControl.h, Config.h, ElevatorState.h, FloorSensor.h
- **FloorSensor**: `markerNow`, `updateFloorSensor`
  - include: FloorSensor.h, Config.h, DoorControl.h, ElevatorState.h, FloorStorage.h, MotorControl.h, SafetyControl.h, SerialComm.h
- **SerialComm**: `sendJSON`, `sendKind`, `logLine`, `sendHeartbeat`, `updateHeartbeat`, `doorValue`, `carValue`, `reportDoor`, `reportCar`, `resendState`, `handleCommand`, `handleLine`, `serviceSerial`
  - include: SerialComm.h, Config.h, ElevatorState.h, FloorStorage.h, SafetyControl.h
- **SafetyControl**: `piOK`, `departBlockReason`, `enterFault`, `updateSafety`, `checkTimeout`, `setFloorBlockReason`, `resetBlockReason`
  - include: SafetyControl.h, Config.h, ElevatorState.h, FloorSensor.h, MotorControl.h, RescueControl.h, SerialComm.h
- **RescueControl**: `emergencyStop`, `finishRescue`, `updateRescue`
  - include: RescueControl.h, Config.h, DoorControl.h, ElevatorState.h, MotorControl.h, SafetyControl.h, SerialComm.h
- **ButtonControl**: `buttonPressed`, `updateButtons`
  - include: ButtonControl.h, Config.h, DoorControl.h, ElevatorState.h, MotorControl.h, SafetyControl.h, SerialComm.h
- **FloorStorage**: `saveFloor`
  - include: FloorStorage.h, Config.h, ElevatorState.h

- **new_elev.ino**: setup, loop; 모든 모듈 헤더와 Config 포함.
- **Config.h**: GPIO, PWM, ADC, 시간, 버전 및 테스트 모드 상수.

## Arduino IDE
ZIP을 풀고 new_elev/new_elev.ino를 Arduino IDE에서 연다. ESP32 Arduino core 3.x (핀 기반 ledcAttach/ledcWrite API), ArduinoJson 7.x를 설치한다. Preferences는 ESP32 core 내장. 실제 보드에 맞는 ESP32 모델 및 포트를 선택하고 Verify 후 Upload한다. 시리얼 모니터 115200 baud. 원본은 별도 original 폴더에 두어 중복 컴파일을 피한다.

## 통신 호환성
송수신 함수 본문 동일. hello fw=car-0.8.1 proto=2, hb/fl 200ms, Pi hb/st, kind/value door/car/fault/rescue, set_floor/reset, # 로그 및 CR/LF 처리 유지. Pi timeout 600ms. Pi 측 코드 및 실제 연결은 검증하지 않았다.

## 원본에서 발견한 주의점 (수정하지 않음)
- updateSafety는 rescue 종료 후 st가 danger를 벗어나면 es를 자동 해제한다. 수동 reset 필수 정책과 다르다.
- Pi 통신 단절 시 새 출발은 막지만 진행 중 운행은 계속한다.
- startMovement는 NORMAL_SPEED로 즉시 시작하며 ramp는 Warning 감속에 사용된다.
- NVS에 저장된 층은 부팅 시 마커 존재 여부만으로 신뢰한다. 실제 층 번호의 독립 검증은 없다.
- fault 주석은 reboot까지 latch라고 하나 reset 명령으로 해제 가능하다.
- GPIO34/35는 일반 ESP32에서 내부 pull-up/down이 없으므로 외부 회로 확인 필요.
- 모터 2는 초기화/정지에만 사용되며 실제 운행 출력은 모터 1에만 적용된다.
- 실제 장비 안전 인증이나 실시간 응답 보장은 하지 않는다.

## 검증
원본 함수 47개의 시그니처와 본문을 문자열 비교했다. 실제 Arduino 컴파일 및 하드웨어 테스트는 수행하지 못했다.
