// Model elevator: orchestration only.
#include "State.h"
#include "Hardware.h"
#include "Protocol.h"
#include "Door.h"
#include "Rescue.h"
#include "Buttons.h"

void setup() {
    Serial.begin(115200);
    init_hardware();
    init_position();
    init_protocol();
}

void loop() {
    service();
    if (fault) {
        delay(10);
        return;
    }
    if (rescueRequested) {
        do_rescue();
        return;
    }
    if (handle_rescue_hold()) return;
    if (doorReopen) door_control();
    process_buttons();
    delay(10);
}
