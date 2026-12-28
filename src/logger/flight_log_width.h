#pragma once
// 线上每个字段恰占一个 32 位字。编译期同时约束固件和主机接收缓冲。
enum {
  FlightLogWidth = 0
#define LOG_FIELD(v) +1
#define LOG_INT(v) +1
#define LOG_U32(v) +1
#define LOG_NAMED(name,v,type) +1
#define LOG_ARRAY(v,n) +n
#include "flight_log_fields.inc"
#undef LOG_FIELD
#undef LOG_INT
#undef LOG_U32
#undef LOG_NAMED
#undef LOG_ARRAY
};
