# new_elev — 구조 리팩토링


## 함수 이동 및 의존 관계
헤더는 Arduino.h를 기본으로 사용하며 SerialComm은 ArduinoJson.h, FloorStorage는 Preferences.h를 추가한다. 모듈 간 호출은 cpp에서 헤더를 include하며 프로젝트 헤더 간 순환 include는 없다.

- **ElevatorState**: `isMoving`/ `isRescuing` / `isNormalTrip` / `setMotion` / `setDoor` / `setRescue`
  - Header -  ElevatorState.h / Config.h / SerialComm.h
- **MotorControl**: `control_motor` / `stopMotor` / `beginRamp` / `updateRamp` / `startMovement` / `updateMotor`
  - Header -  MotorControl.h / Config.h / ElevatorState.h / SafetyControl.h / SerialComm.h
- **DoorControl**: `servo_write_deg` / `canOpenDoor` / `requestDoorOpen` / `requestDoorClose` / `updateDoor`
  - Header -  DoorControl.h / Config.h / ElevatorState.h / FloorSensor.h
- **FloorSensor**: `markerNow` / `updateFloorSensor`
  - Header -  FloorSensor.h / Config.h / DoorControl.h / ElevatorState.h / FloorStorage.h / MotorControl.h / SafetyControl.h / SerialComm.h
- **SerialComm**: `sendJSON` / `sendKind` / `logLine` / `sendHeartbeat` / `updateHeartbeat` / `doorValue` / `carValue` / `reportDoor` / `reportCar` / `resendState` / `handleCommand` / `handleLine` / `serviceSerial`
  - Header -  SerialComm.h / Config.h / ElevatorState.h / FloorStorage.h / SafetyControl.h
- **SafetyControl**: `piOK` / `departBlockReason` / `enterFault` / `updateSafety` / `checkTimeout` / `setFloorBlockReason` / `resetBlockReason`
  - Header -  SafetyControl.h / Config.h / ElevatorState.h / FloorSensor.h / MotorControl.h / RescueControl.h / SerialComm.h
- **RescueControl**: `emergencyStop` / `finishRescue` / `updateRescue`
  - Header -  RescueControl.h / Config.h / DoorControl.h / ElevatorState.h / MotorControl.h / SafetyControl.h / SerialComm.h
- **ButtonControl**: `buttonPressed` / `updateButtons`
  - Header -  ButtonControl.h / Config.h / DoorControl.h / ElevatorState.h / MotorControl.h / SafetyControl.h / SerialComm.h
- **FloorStorage**: `saveFloor`
  - Header -  FloorStorage.h / Config.h / ElevatorState.h

- **new_elev.ino**: setup / loop; 모든 모듈 헤더와 Config 포함.
- **Config.h**: GPIO / PWM / ADC / 시간 / 버전 및 테스트 모드 상수.
