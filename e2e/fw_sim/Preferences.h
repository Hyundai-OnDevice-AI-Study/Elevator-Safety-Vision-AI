#pragma once
#include <cstdlib>
// NVS 흉내: 시작 층은 환경 변수 SIM_FLOOR (기본 1). 저장은 메모리에만.
struct Preferences {
    int floor_ = 0;
    bool begin(const char *, bool) { const char *f = getenv("SIM_FLOOR"); floor_ = f ? atoi(f) : 1; return true; }
    size_t putInt(const char *, int v) { floor_ = v; return 4; }
    int getInt(const char *, int d) { return floor_ ? floor_ : d; }
};
