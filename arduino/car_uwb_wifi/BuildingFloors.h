#pragma once

#include "BarometricFloor.h"

// Shared by the sketch and its regression tests. All elevations are in cm.
// The observed floor-2 to floor-1 drop is about 450 cm. Replace the higher
// floors' provisional elevations with measurements when they are available.
constexpr FloorLevel BUILDING_FLOORS[] = {
    {1, 0.0}, {2, 450.0}, {3, 900.0}, {4, 1350.0}};
constexpr size_t FLOOR_COUNT = sizeof(BUILDING_FLOORS) / sizeof(BUILDING_FLOORS[0]);
