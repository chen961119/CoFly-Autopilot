#pragma once

// 仅保护短时共享状态读写，禁止在保护范围内等待、写外设或执行控制算法。
// 实板进入/退出临界区的细节只在 freertos.cpp 中。桌面同步步进无需加锁。
class SharedStateGuard {
public:
#if defined(COFLY_BUILD_SIL)
  SharedStateGuard() = default;
#else
  SharedStateGuard();
  ~SharedStateGuard();
#endif
  SharedStateGuard(const SharedStateGuard &) = delete;
  SharedStateGuard &operator=(const SharedStateGuard &) = delete;
};

// 显示和转角传感器分别拥有独立任务，只有实际传输时才占用 Wire1。
class Wire1Lock {
public:
  Wire1Lock();
  ~Wire1Lock();
  Wire1Lock(const Wire1Lock &) = delete;
  Wire1Lock &operator=(const Wire1Lock &) = delete;
};
