#pragma once
#include "config/aircraft_config.h"

// V2 evidence bits refer to the branch, including when a link is relayed.
namespace Hil {
constexpr uint8_t branch(unsigned node) { return node % 2 == 0 ? 1 : 2; }
constexpr uint8_t children(unsigned node) {
    return node == 1 ? (aircraftIsSingle() ? 0 : 3)
                     : (node + 2 <= aircraftCount() ? branch(node) : 0);
}
}
