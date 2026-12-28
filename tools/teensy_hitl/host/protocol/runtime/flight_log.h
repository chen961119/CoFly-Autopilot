/* Same column order and types as SD logs. Keep exact uint32 timestamps. */
#ifndef COFLY_HOST_FLIGHT_LOG_H
#define COFLY_HOST_FLIGHT_LOG_H
#include "../../../../../src/logger/flight_log_width.h"
enum { LOG_PERIOD=10, LOG_FRAME=19+4*FlightLogWidth };
typedef struct { const char *name; int integer; } LogColumn;
static const LogColumn log_columns[] = {
#define LOG_FIELD(v) {#v,0},
#define LOG_INT(v) {#v,1},
#define LOG_U32(v) LOG_INT(v)
#define LOG_NAMED(name,v,type) {name,IS_##type},
#define IS_INT 1
#define IS_FLOAT 0
#define ARRAY_2(v) {v "[0]",0},{v "[1]",0},
#define ARRAY_3(v) ARRAY_2(v) {v "[2]",0},
#define ARRAY_4(v) ARRAY_3(v) {v "[3]",0},
#define ARRAY_5(v) ARRAY_4(v) {v "[4]",0},
#define ARRAY_6(v) ARRAY_5(v) {v "[5]",0},
#define LOG_ARRAY(v,n) ARRAY_##n(#v)
#include "../../../../../src/logger/flight_log_fields.inc"
#undef LOG_FIELD
#undef LOG_INT
#undef LOG_U32
#undef LOG_NAMED
#undef LOG_ARRAY
#undef IS_FLOAT
#undef IS_INT
#undef ARRAY_2
#undef ARRAY_3
#undef ARRAY_4
#undef ARRAY_5
#undef ARRAY_6
};
#endif
