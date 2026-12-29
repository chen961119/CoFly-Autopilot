#pragma once

#include "hmi/oled_view.h"

namespace Oled {
// The HMI task owns all menu state. No callbacks from sensor or ISR contexts.
enum class Key : uint8_t { None, Next, Back, Confirm };
Key pollKeys(uint32_t now);
void navigate(Key key, uint32_t now, const View *displayed);
bool updateDue(uint32_t now);
View currentView(uint32_t now);
void cancelConfirmation();
} // namespace Oled
