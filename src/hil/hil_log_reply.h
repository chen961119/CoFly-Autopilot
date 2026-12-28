#pragma once
#include "hil/hil_protocol.h"

namespace Hil {
// 只有采样拍的 COMMITTED 比普通回包长。单独保留一份，避免扩大 Session 的所有缓存。
struct ReplyView { const uint8_t *bytes; size_t length; };
ReplyView withFlightLog(const Frame &reply);
}
