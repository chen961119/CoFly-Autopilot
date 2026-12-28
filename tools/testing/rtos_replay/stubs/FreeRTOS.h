#pragma once
// Sequential replay. A critical section must end before the next consumer runs.
inline unsigned criticalDepth;
inline void taskENTER_CRITICAL() { ++criticalDepth; }
inline void taskEXIT_CRITICAL() { --criticalDepth; }
