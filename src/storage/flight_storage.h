#pragma once
#include "config/hil_config.h"

#if !COFLY_BUILD_HIL
void serviceStorageFiles();
#endif

bool logFileAcceptsSamples();
void writeNextLogSample();
