#include "tasks/scheduler.h"
#include <Arduino.h>

// Startup 负责上电初始化，后续飞行任务由调度器唤醒。
void setup() {
  startFlightScheduler();
}

void loop() {}
