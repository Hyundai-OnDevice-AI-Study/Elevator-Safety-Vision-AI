#include "FloorStorage.h"
#include "Config.h"
#include "ElevatorState.h"

Preferences prefs;

bool saveFloor(int floor) {

    if (!prefsReady) return false;

    return prefs.putInt("floor", floor) > 0;
}
