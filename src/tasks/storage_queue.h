#pragma once
#include <stdint.h>

// 其他任务只提交请求。只有 Storage 线程接触 SD 与 EEPROM。
using StorageOperation = bool (*)(void *);
bool runStorageOperation(StorageOperation operation, void *context);
void wakeStorage();
uint32_t storageDelayMs();

struct FlightServiceSample;
constexpr unsigned logDepth = 16;
bool queueLogSample(const FlightServiceSample &sample);
bool takeLogSample(FlightServiceSample &sample);
