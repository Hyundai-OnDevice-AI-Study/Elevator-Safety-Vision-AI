#include "MotorControl.h"
#include "Config.h"
#include "ElevatorState.h"
#include "SafetyControl.h"
#include "SerialComm.h"


void control_motor(int positive, int negative, int speed) {

    speed = constrain(speed, -MAX_DUTY, MAX_DUTY);

    if (speed >= 0) {
        ledcWrite(negative, 0);
        ledcWrite(positive, speed);
    } else {
        ledcWrite(positive, 0);
        ledcWrite(negative, -speed);
    }
}

void stopMotor() {

    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);

    currentSpeed = 0;
    targetSpeed = 0;
    rampStartSpeed = 0;
    rampState = RampState::IDLE;

    slowTrip = false;

    setMotion(MotionState::STOPPED);
}

void beginRamp(int speed, unsigned long now) {

    if (currentSpeed == speed) {
        targetSpeed = speed;
        rampState = RampState::IDLE;
        return;
    }

    rampStartSpeed = currentSpeed;
    targetSpeed = speed;
    rampStart = now;
    rampState = RampState::RUNNING;
}

void updateRamp(unsigned long now) {

    if (rampState == RampState::IDLE) return;

    unsigned long elapsed = now - rampStart;

    if (elapsed >= RAMP_MS) {
        currentSpeed = targetSpeed;
        rampState = RampState::IDLE;
        logLine("ramp done pwm=%d", currentSpeed);
        return;
    }

    currentSpeed = rampStartSpeed
        + (int32_t)(targetSpeed - rampStartSpeed)
        * (int32_t)elapsed
        / (int32_t)RAMP_MS;
}

void startMovement(int dir, unsigned long now) {

    if (departBlockReason() != nullptr) return;

    if (dir != 1 && dir != -1) return;

    if (dir > 0 && currentFloor >= MAX_FLOOR) return;
    if (dir < 0 && currentFloor <= MIN_FLOOR) return;

    startFloor = currentFloor;
    lastDir = dir;
    motionStart = now;
    slowTrip = false;

    currentSpeed = dir * NORMAL_SPEED;
    targetSpeed = currentSpeed;
    rampStartSpeed = currentSpeed;
    rampState = RampState::IDLE;

    setMotion(dir > 0 ? MotionState::UP : MotionState::DOWN);

    logLine("depart %d -> %d", startFloor, targetFloor);
}

void updateMotor(unsigned long now) {

    if (!isMoving()) return;

    bool rescuing = rescueState == RescueState::RETURNING;

    bool allowed =
        hardwareReady
        && positionValid
        && !fault
        && doorState == DoorState::CLOSED
        && (!es || rescuing);

    if (!allowed) {
        enterFault("motor_interlock");
        return;
    }

    updateRamp(now);

    control_motor(MOTOR1_POS, MOTOR1_NEG, currentSpeed);
}
