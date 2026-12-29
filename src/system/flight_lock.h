#pragma once

// 各机独立上电锁定。本机菜单确认后才请求切换。
bool isFlightLocked();
void setFlightLocked(bool locked);
