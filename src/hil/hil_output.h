// Virtual PWM only. The physical FlexPWM driver is not used by HIL or SIL.
#pragma once
#include <stdint.h>
void hilSetVirtualOutputPermit(bool);
bool hilVirtualOutputLocked();
bool hilMixVirtualOutput(uint16_t pwm[5]);
struct ControlSample;
const ControlSample &hilMixedInput();
bool hilPwmContract(uint16_t minimum[5],uint16_t maximum[5],uint16_t locked[5]);
