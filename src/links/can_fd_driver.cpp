#include "config/hil_config.h"
#if !defined(COFLY_BUILD_SIL) && !defined(COFLY_RX_REPLAY)
#include "links/can_fd_driver.h"
#include "system/uart_rx.h"
#include <FlexCAN_T4.h>
#include <cstring>

namespace CanFdDriver {
namespace {
FlexCAN_T4FD<CAN3, RX_SIZE_2, TX_SIZE_2> controller;
constexpr uint32_t fd = 1u << 31, fdBrs = fd | (1u << 30);
constexpr unsigned syncMb = rxCount + txCount;
static_assert(syncMb < 14, "FlexCAN3 has 14 mailboxes with 64-byte regions");
constexpr uint32_t syncFlag = 1u << syncMb;
bool syncMaster;
volatile struct {
  uint32_t us;
  uint16_t tick;
  bool ready, valid;
} anchor{};
constexpr uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

// RT1062 FlexCAN3：每个 512 B 区放 7 个 64 B 数据邮箱，另有 8 B 控制字和 ID。
volatile uint32_t *mailbox(unsigned index) {
  return reinterpret_cast<volatile uint32_t *>(CAN3 + 0x80 + (index / 7) * 512 + (index % 7) * 72);
}

#if !COFLY_BUILD_HIL
void receiveInterrupt() {
  // 硬件继续接收，暂停重复中断，Links 读完再开放。与串口共用控制计算期间的延后通知。
  // 任务可因本机发布先行读走接收帧，此时不再为残留的 NVIC pending 唤醒一次。
  const uint32_t pending = FLEXCANb_IFLAG1(CAN3) & FLEXCANb_IMASK1(CAN3);
  if (!pending) return;
  NVIC_DISABLE_IRQ(IRQ_CAN3);
  if (pending & syncFlag) {
    // 只配对两套时钟。帧时间取自 MB.CS，解析和日志发布仍在 Links 做。
    const uint16_t before = FLEXCANb_TIMER(CAN3);
    const uint32_t us = micros();
    const uint16_t after = FLEXCANb_TIMER(CAN3);
    anchor.us = us;
    anchor.tick = before;
    anchor.valid = uint16_t(after - before) <= 2;
    anchor.ready = true;
  }
  FrameRx::receivedFromISR(FrameRx::Source::Can);
  asm volatile("dsb" ::: "memory");
}

#endif

bool freeze(bool stop) {
  if (stop) FLEXCANb_MCR(CAN3) |= FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT;
  else FLEXCANb_MCR(CAN3) &= ~FLEXCAN_MCR_HALT;
  const uint32_t start = micros();
  while (bool(FLEXCANb_MCR(CAN3) & FLEXCAN_MCR_FRZ_ACK) != stop)
    if (micros() - start > 10000) return false;
  return true;
}
void configureRx(unsigned index, uint16_t id) {
  volatile uint32_t *mb = mailbox(index);
  mb[0] = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_INACTIVE);
  if (!id) return;
  // EACEN 已开启，精确匹配标准 11 位 ID、IDE=0、RTR=0。
  FLEXCANb_RXIMR(CAN3, index) = (3u << 30) | FLEXCAN_MB_ID_IDSTD(0x7ff);
  mb[1] = FLEXCAN_MB_ID_IDSTD(id);
  mb[0] = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_EMPTY);
}

void readPayload(volatile uint32_t *mb, void *data, unsigned length) {
  for (unsigned i = 0; i < length; i += 4) {
    const uint32_t word = __builtin_bswap32(mb[2 + i / 4]);
    std::memcpy(static_cast<uint8_t *>(data) + i, &word, sizeof(word));
  }
}

void startTx(volatile uint32_t *mb, uint16_t id, const void *data, unsigned dlc, uint32_t flags) {
  mb[1] = FLEXCAN_MB_ID_IDSTD(id);
  for (unsigned i = 0; i < lengths[dlc]; i += 4) {
    uint32_t word;
    std::memcpy(&word, static_cast<const uint8_t *>(data) + i, sizeof(word));
    mb[2 + i / 4] = __builtin_bswap32(word);
  }
  mb[0] = flags | FLEXCAN_MB_CS_LENGTH(dlc) | FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_ONCE);
}
} // namespace

bool begin(const uint16_t (&ids)[rxCount], bool master) {
  // FlexCAN_T4 负责 CAN3 时钟、D31 TX / D30 RX 和位时序。邮箱只由 Links 使用。
  controller.begin();
  NVIC_DISABLE_IRQ(IRQ_CAN3);
  controller.setBaudRate(CAN_1M_4M, TX);
  if (controller.setRegions(64) != 14 || !freeze(true)) return false;
  constexpr uint32_t maxMbMask = 0x7fu; // MCR.MAXMB = 最后一个邮箱的下标
  FLEXCANb_MCR(CAN3) = (FLEXCANb_MCR(CAN3) & ~(FLEXCAN_MCR_WAK_MSK | maxMbMask)) | syncMb;
  FLEXCANb_CTRL1(CAN3) &= ~FLEXCAN_CTRL_TSYNC; // 计数器自由运行，不被 MB0 重置
  uint32_t mask = syncFlag;
  for (unsigned i = 0; i < rxCount; ++i) {
    configureRx(i, ids[i]);
    if (ids[i]) mask |= 1u << i;
  }
  for (unsigned i = rxCount; i < syncMb; ++i)
    mailbox(i)[0] = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
  syncMaster = master;
  anchor.ready = false;
  if (master) mailbox(syncMb)[0] = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_TX_INACTIVE);
  else configureRx(syncMb, syncId);
  (void)FLEXCANb_TIMER(CAN3);
  FLEXCANb_IFLAG1(CAN3) = 0xffffffffu;
#if COFLY_BUILD_HIL
  // HIL 由锁步阶段轮询硬件邮箱，不唤醒实飞的 Links 工作循环。
  mailbox(syncMb)[0] = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_INACTIVE);
  FLEXCANb_IMASK1(CAN3) = 0;
#else
  FLEXCANb_IMASK1(CAN3) = mask;
  attachInterruptVector(IRQ_CAN3, receiveInterrupt);
  NVIC_SET_PRIORITY(IRQ_CAN3, UartRx::irqPriority);
  NVIC_CLEAR_PENDING(IRQ_CAN3);
#endif
  if (!freeze(false)) return false;
  resume();
  return true;
}

#if COFLY_BUILD_HIL
bool pendingRx() { return FLEXCANb_IFLAG1(CAN3) & ((1u << rxCount) - 1); }

bool idle() {
  for (unsigned i = rxCount; i < syncMb; ++i)
    if (FLEXCAN_get_code(mailbox(i)[0]) != FLEXCAN_MB_CODE_TX_INACTIVE) return false;
  return !pendingRx();
}
#else
bool syncPending() {
  // 还未发完，或完成事件仍未由 Links 取走。
  return FLEXCAN_get_code(mailbox(syncMb)[0]) != FLEXCAN_MB_CODE_TX_INACTIVE ||
         (FLEXCANb_IFLAG1(CAN3) & syncFlag);
}

bool beginRead(SyncEvent &sync) {
  // 读 TIMER 会解锁当前 RX 邮箱。任务主动轮询时也须防止 IRQ 在复制帧途中读 TIMER。
  NVIC_DISABLE_IRQ(IRQ_CAN3);
  asm volatile("dsb" ::: "memory");
  if (!anchor.ready) return false;
  anchor.ready = false;
  volatile uint32_t *mb = mailbox(syncMb);
  const uint32_t cs = mb[0];
  const unsigned code = FLEXCAN_get_code(cs);
  if (code & 1u) return false; // 正在写入，保留标志以便重新取时
  const bool complete = syncMaster ? code == FLEXCAN_MB_CODE_TX_INACTIVE :
      code == FLEXCAN_MB_CODE_RX_FULL && (cs & (fdBrs | FLEXCAN_MB_CS_IDE | FLEXCAN_MB_CS_RTR)) == fd &&
      FLEXCAN_get_length(cs) == 8 && ((mb[1] >> 18) & 0x7ff) == syncId;
  if (complete && anchor.valid) {
    readPayload(mb, &sync.message, sizeof(sync.message));
    sync.referenceUs = anchor.us;
    sync.referenceTick = anchor.tick;
    sync.frameTick = static_cast<uint16_t>(cs); // CS[15:0]，收发成功后硬件写入
  }
  if (!syncMaster) mb[0] = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_EMPTY);
  FLEXCANb_IFLAG1(CAN3) = syncFlag;
  (void)FLEXCANb_TIMER(CAN3);
  return complete && anchor.valid;
}

bool submitSync(const SyncMessage &message) {
  volatile uint32_t *mb = mailbox(syncMb);
  // 上一次 TX 完成事件必须先被 Links 取走，不能用下一帧的编号覆盖。
  if (!syncMaster || FLEXCAN_get_code(mb[0]) != FLEXCAN_MB_CODE_TX_INACTIVE ||
      (FLEXCANb_IFLAG1(CAN3) & syncFlag)) return false;
  startTx(mb, syncId, &message, 8, fd); // SYNC 整帧 1 Mbit/s，不切换数据段速率
  return true;
}

#endif

bool take(unsigned index, Frame &frame) {
  const uint32_t flag = 1u << index;
  if (!(FLEXCANb_IFLAG1(CAN3) & flag)) return false;
  volatile uint32_t *mb = mailbox(index);
  const uint32_t cs = mb[0]; // 锁住此邮箱，读 TIMER 解锁。
  const unsigned code = FLEXCAN_get_code(cs);
  if (code & 1u) return false; // BUSY，保留标志，下一次通知再读。
  const bool valid = (code == FLEXCAN_MB_CODE_RX_FULL || code == FLEXCAN_MB_CODE_RX_OVERRUN) &&
      (cs & (fdBrs | FLEXCAN_MB_CS_IDE | FLEXCAN_MB_CS_RTR)) == fdBrs;
  if (valid) {
    frame.id = (mb[1] >> 18) & 0x7ff;
    frame.length = lengths[FLEXCAN_get_length(cs)];
    readPayload(mb, frame.data, frame.length);
  }
  mb[0] = FLEXCAN_MB_CS_CODE(FLEXCAN_MB_CODE_RX_EMPTY);
  // IFLAG 为写 1 清除。不能用 |=，否则会一起清掉其他飞机刚到的标志。
  FLEXCANb_IFLAG1(CAN3) = flag;
  (void)FLEXCANb_TIMER(CAN3);
  return valid;
}

void resume() {
#if !COFLY_BUILD_HIL
  NVIC_ENABLE_IRQ(IRQ_CAN3);
#endif
}

bool submit(unsigned channel, const Frame &frame) {
  if (channel >= txCount) return false;
  const unsigned index = rxCount + channel;
  volatile uint32_t *mb = mailbox(index);
  if (FLEXCAN_get_code(mb[0]) != FLEXCAN_MB_CODE_TX_INACTIVE) return false;
  // Only the dedicated three-aircraft parameter mailbox uses an 8-byte BRS frame.
  const unsigned dlc = (channel == 5 && frame.length == 8) ? 8 : frame.length == 24 ? 12 : 13;
  if (frame.length != lengths[dlc]) return false;
  FLEXCANb_IFLAG1(CAN3) = 1u << index;
  startTx(mb, frame.id, frame.data, dlc, fdBrs);
  return true;
}
} // namespace CanFdDriver
#endif
