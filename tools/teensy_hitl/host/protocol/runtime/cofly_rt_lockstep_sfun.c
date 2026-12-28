/* 中文导读：CoFly 多机实时锁步 HIL 协议 S-Function（升级版）。
 * 基于 Aircraft261118_1802 的 aircraft3_single_sfun.c 演化，100% 保持 CoFly V2 协议、
 * Schema 0x43460003、三机 9 轮锁步顺序、UART 证据核验与虚拟 PWM 许可。
 *
 * 相比原版的三项核心升级：
 * 1) 新增第 4 输入端口（C 索引 3，double[8]）：实时接收每拍 8 路归一化遥控/外环制导指令 [-1, 1]，
 *    同时支持脚本阶跃、USB 遥控器手飞及未来 L1+TECS 外环控制，无需把指令表写死在 S-Function 参数中；
 * 2) 全动态紧凑内存分配 + 按拍实时计算帧校验：取消 67 MB 静态缓存数组，精简模式最高支持
 *    600 秒（300,000 拍 @ 2 ms）连续运行；原始报文全量抓包改为按需开关（最长 60 秒）；
 * 3) 支持纯标量自动参数（SessionId=0 自动生成唯一会话号，TickCount=0 自动读取 Simulink StopTime），
 *    在 Simulink 界面直接改 StopTime 并点击绿色 Run 即可运行。
 */
#define S_FUNCTION_NAME cofly_rt_lockstep_sfun
#define S_FUNCTION_LEVEL 2
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#ifndef COFLY_PROTOCOL_TEST
#include "simstruc.h"
#endif
#include "cofly_proto.h"
#include "../../../plants/surface_mapping.h"

enum {
    MAX_STEPS = 300000,      /* 精简模式上限：600 s @ 2 ms */
    RAW_MAX_STEPS = 30000,   /* 全量抓包模式上限：60 s @ 2 ms */
    MAX_NODES = 7, MAX_ROUNDS = 19, PART_COUNT = 8
};
enum { START_HELLO, START_QUIESCE, FIRST_ROUND };
enum { FRAME_BUILD, TX_CRC, RX_PROCESS, RX_CRC, FINAL_RX_PROCESS, FINAL_RX_CRC, VALIDATE, SWITCH };

typedef struct {
    uint8_t type, reply, nodes;
    uint8_t actions[MAX_NODES];
    const char *label;
} Round;

typedef LONGLONG Stamp;

typedef struct {
    HANDLE mapping;
    uint8_t *view;
    unsigned node, request;
    char record[64];
    unsigned usbPoll, usbNode, usbAck, usbStatus, lastTuneStep;
    unsigned nextUsbNode, lastUsbStep;
    FILE *csv[MAX_NODES];
    int io_error;
} Live;

enum { WINDOW_STEPS=30000 };

typedef struct {
    uint32_t session;
    uint32_t prepare_hash;
    uint16_t crc[256];
    Stamp origin;
    Stamp tick_start;
    Stamp first_tx;
    Stamp last_tx;
    Stamp rx_at[MAX_NODES];
    Stamp grid_start;
    Stamp commit_at;
    int awaiting_plant;
    int plant_steps;
    int last_boundary;
    int iterations;
    double dt;
    double ms_per_count;
    int phase;
    int step;
    int target;
    int continuous, window_start;
    Live live;
    int record_raw;
    int active;
    int attempts;
    int rejected;
    int duplicates;
    uint8_t seen;
    uint8_t aborted;
    unsigned count;
    const uint8_t *param_file[MAX_NODES];
    uint32_t param_size[MAX_NODES], param_offset;
    uint8_t imported;
    uint32_t profile_flags[MAX_NODES];
    uint16_t low[MAX_NODES][5], high[MAX_NODES][5], center[MAX_NODES][5];
    int rounds, abort_phase;
    Round plan[MAX_ROUNDS + 3];
    uint8_t up_mask[MAX_NODES];
    uint8_t down_mask[MAX_NODES];
    uint32_t up_hash[MAX_NODES][2];
    uint32_t down_hash[MAX_NODES][2];
    int failure_step;
    int failure_phase;
    char failure[160];
    double wire[7 * MAX_NODES];
    float live_radio[8];
    double receiver[41]; /* frame rate Hz, then min/trim/max/reverse/deadzone for CH1..8 */
    uint16_t *receiver_us;
    uint8_t *log_packets; /* [step/10][node][full COMMITTED] */
    unsigned log_rows;
    uint8_t tx[MAX_NODES][MAX_FRAME];
    uint8_t rx[MAX_NODES][RX_CAPACITY];
    uint16_t rx_len[MAX_NODES];
    double setup_ms[3];

    /* 按 target 动态分配的逐拍记录区 */
    double *tick_ms;
    double *tick_at_s;
    double *plant_ms;
    double *closure_ms;
    double *wait_ms;        /* target * ROUND_COUNT */
    uint8_t *attempts_log;  /* target * ROUND_COUNT */
    uint8_t *mask_log;      /* target * 2 */
    uint16_t *pwm;          /* target * NODE_COUNT * 5 */
    float *radio_log;       /* target * 8 */

    /* 可选全量抓包记录区（record_raw != 0 时分配） */
    double *part_ms;        /* target * ROUND_COUNT * PART_COUNT */
    uint8_t *tx_raw;        /* target * ROUND_COUNT * NODE_COUNT * MAX_WIRE */
    uint8_t *rx_raw;        /* target * ROUND_COUNT * NODE_COUNT * MAX_FRAME */
    uint8_t *rx_len_log;    /* target * ROUND_COUNT * NODE_COUNT */
} Bench;

#include "cofly_live.h"
static int local_step(const Bench *b) { return b->step-b->window_start; }

/* Retain 30..60 seconds of diagnostics. Protocol steps and Logger timestamps
 * never restart at the window boundary. Complete CSVs are streamed separately. */
static void slide_window(Bench *b) {
    if (!b->continuous || local_step(b)<WINDOW_STEPS) return;
    const size_t keep=WINDOW_STEPS/2;
#define SLIDE(field,stride) do { size_t n=keep*(stride); \
    memmove(b->field,b->field+n,n*sizeof(*b->field)); \
    memset(b->field+n,0,n*sizeof(*b->field)); } while(0)
    SLIDE(tick_ms,1); SLIDE(tick_at_s,1); SLIDE(plant_ms,1); SLIDE(closure_ms,1);
    SLIDE(wait_ms,b->rounds); SLIDE(attempts_log,b->rounds); SLIDE(mask_log,2);
    SLIDE(pwm,b->count*5); SLIDE(radio_log,8); SLIDE(receiver_us,8);
#undef SLIDE
    if (b->log_rows>=keep/LOG_PERIOD) {
        size_t bytes=keep/LOG_PERIOD*b->count*LOG_FRAME;
        memmove(b->log_packets,b->log_packets+bytes,bytes);
        b->log_rows-=keep/LOG_PERIOD;
    }
    b->window_start+=(int)keep;
}

// Zero-based wire indices. B/D/F and C/E/G form two independent branches.
static unsigned parent_of(unsigned i) { return i <= 2 ? 0 : i - 2; }
static unsigned side_of(unsigned i) { return (i - 1) % 2; }
static void make_plan(Bench *b, unsigned count) {
    const uint8_t all = (uint8_t)((1u << count) - 1);
    uint8_t layer[4] = {1}, parents[4] = {0};
    int depth = count / 2, next = 0;
    b->count = count;
    for (unsigned i=1; i<count; ++i) {
        unsigned d=(i+1)/2;
        layer[d] |= 1u << i;
        parents[d] |= 1u << parent_of(i);
    }
    b->plan[next++] = (Round){HELLO,HELLO_ACK,all,{0},"HELLO"};
    b->plan[next++] = (Round){QUIESCE,QUIESCED,all,{0},"QUIESCE"};
    b->plan[next++] = (Round){PREPARE,PREPARED,all,{0},"PREPARE"};
    // Finish receiving from children before an intermediate board transmits.
    for (int d=depth; d>0; --d) {
        Round *arm=&b->plan[next++], *tx=&b->plan[next++], *verify=&b->plan[next++];
        *arm=(Round){PHASE,PHASE_ACK,parents[d],{0},"ARM_UP"};
        *tx=(Round){PHASE,PHASE_ACK,layer[d],{0},"TX_UP"};
        *verify=(Round){PHASE,PHASE_ACK,parents[d]|layer[d],{0},"VERIFY_UP_ARM_DOWN"};
        for (unsigned i=0;i<count;++i) {
            if (parents[d] & (1u<<i)) { arm->actions[i]=ARM_UP; verify->actions[i]=VERIFY_UP; }
            if (layer[d] & (1u<<i)) { tx->actions[i]=TX_UP; verify->actions[i]=ARM_DOWN; }
        }
    }
    b->plan[next++]=(Round){RUN,RESULT,1,{0},"RUN_A"};
    for (int d=1; d<=depth; ++d) {
        Round *tx=&b->plan[next++], *verify=&b->plan[next++];
        *tx=(Round){PHASE,PHASE_ACK,parents[d],{0},"TX_DOWN"};
        *verify=(Round){PHASE,PHASE_ACK,layer[d],{0},count==3?"VERIFY_DOWN_BC":"VERIFY_DOWN"};
        for (unsigned i=0;i<count;++i) {
            if (parents[d] & (1u<<i)) tx->actions[i]=TX_DOWN;
            if (layer[d] & (1u<<i)) verify->actions[i]=VERIFY_DOWN;
        }
    }
    if (depth) b->plan[next++]=(Round){RUN,RESULT,all-1,{0},count==3?"RUN_BC":"RUN_SLAVES"};
    b->plan[next++]=(Round){COMMIT,COMMITTED,all,{0},"COMMIT"};
    b->rounds=next-FIRST_ROUND;
    b->abort_phase=next;
    b->plan[next]=(Round){ABORT,ABORTED,all,{0},"ABORT"};
}

static uint32_t next_auto_session(void) {
    static uint32_t seq = 0;
    FILETIME ft;
    LARGE_INTEGER qpc;
    GetSystemTimeAsFileTime(&ft);
    QueryPerformanceCounter(&qpc);
    seq++;
    uint32_t h = (uint32_t)ft.dwLowDateTime ^ (uint32_t)ft.dwHighDateTime ^
                 (uint32_t)qpc.LowPart ^ (seq * UINT32_C(2654435761));
    if (h == 0 || h == UINT32_MAX) {
        h = UINT32_C(100000000) + seq;
    }
    return h;
}

static void free_bench(Bench *b) {
    if (!b) return;
    close_live(&b->live);
    free(b->tick_ms);
    free(b->tick_at_s);
    free(b->plant_ms);
    free(b->closure_ms);
    free(b->wait_ms);
    free(b->attempts_log);
    free(b->mask_log);
    free(b->pwm);
    free(b->radio_log);
    free(b->receiver_us);
    free(b->log_packets);
    free(b->part_ms);
    free(b->tx_raw);
    free(b->rx_raw);
    free(b->rx_len_log);
    free(b);
}

static Stamp clock_now(void) {
    LARGE_INTEGER v;
    QueryPerformanceCounter(&v);
    return v.QuadPart;
}

static double elapsed(const Bench *b, Stamp begin, Stamp end) {
    return (double)(end - begin) * b->ms_per_count;
}

static int measuring(const Bench *b) {
    return b->phase >= FIRST_ROUND && b->phase < b->abort_phase;
}

static uint32_t wire_step(const Bench *b) {
    if (b->phase == START_HELLO && b->plan[START_HELLO].type == PARAM_CHUNK) return b->param_offset;
    if (b->phase==START_QUIESCE && b->plan[b->phase].type==TUNE) return (uint32_t)b->step;
    return measuring(b) ? (uint32_t)b->step : NO_STEP;
}

static unsigned frame_size(const Bench *b, uint8_t type) {
    return 19u + payload_sizes[type] + (type==COMMIT && usb_exchange(b) ? USB_CONTROL : 0);
}

/* 中文导读：封装单帧协议报文并附加 CRC-16。PREPARE 节点 A 携带 8 路实时遥控指令及虚拟 PWM 许可标志。 */
static unsigned seal(const Bench *b, uint8_t *buf, uint8_t type, unsigned node, uint32_t step,
                     uint8_t action, uint8_t mask, const uint32_t hashes[2], double *crc_ms) {
    size_t n = build_body(buf, type, (uint8_t)(node + 1), b->session, step, action, mask, hashes, b->count);
    if (type==TUNE) memcpy(buf+17,b->live.record,64);
    if (type==COMMIT && usb_exchange(b)) {
        write16(buf+7,USB_CONTROL);
        buf[17]=(uint8_t)b->live.usbPoll;
        buf[18]=(uint8_t)b->live.usbAck;
        buf[19]=(uint8_t)b->live.usbStatus;
        buf[20]=b->live.view ? (uint8_t)read32(b->live.view+28) : 0;
        n+=USB_CONTROL;
    }
    if (type == PARAM_CHUNK) {
        uint32_t left = b->param_size[node] - step;
        write32(buf + 17, b->param_size[node]);
        memcpy(buf + 21, b->param_file[node] + step, left < PARAM_BYTES ? left : PARAM_BYTES);
    }
    if (type == PREPARE) {
        for (unsigned k = 0; k < 7; k++) {
            float f = (float)b->wire[node * 7 + k];
            uint32_t raw;
            memcpy(&raw, &f, sizeof(raw));
            write32(buf + 17 + k * 4, raw);
        }
        uint32_t flags=1; /* virtual PWM only */
        if (node == 0) {
            const int flight=(b->profile_flags[0]&VIRTUAL_SUPPORTED)!=0;
            const double hz=b->receiver[0];
            const int fresh=step==0 || floor(step*hz/500.)>floor((step-1)*hz/500.);
            if (flight && fresh) flags|=2;
            for (unsigned ch = 0; ch < 8; ch++) {
                const double *cal=b->receiver+1+5*ch;
                const double x=b->live_radio[ch]*cal[3];
                const double edge=cal[1]+(x<0?-cal[4]:cal[4]);
                const double us=x==0 ? cal[1] : edge+fabs(x)*(cal[x<0?0:2]-edge);
                size_t pos=(size_t)local_step(b)*8+ch;
                b->receiver_us[pos]=fresh ? (uint16_t)lround(us) : b->receiver_us[pos-8];
                float channel=flight ? (float)b->receiver_us[pos] : b->live_radio[ch];
                uint32_t raw;
                memcpy(&raw, &channel, sizeof(raw));
                write32(buf + 45 + ch * 4, raw);
            }
        }
        /* 保持虚拟 PWM 许可（禁用物理舵机输出） */
        write32(buf + 77, flags);
    }
    Stamp mark = clock_now();
    uint16_t crc = crc_compute(b->crc, buf + 2, n - 4);
    *crc_ms += elapsed(b, mark, clock_now());
    write16(buf + n - 2, crc);
    return (unsigned)n;
}

/* 中文导读：记录首个错误原因与拍号并立即切换到 ABORT 轮，阻止当前未提交拍继续推进求解器。 */
static void failed(Bench *b, const char *reason) {
    if (!b->failure[0]) {
        snprintf(b->failure, sizeof(b->failure), "%s", reason);
        b->failure_step = b->step;
        b->failure_phase = b->phase;
    }
    if (b->phase != b->abort_phase) {
        b->phase = b->abort_phase;
        b->active = 0;
    }
}

/* 中文导读：准备当前阶段待发往 A/B/C 的报文，并在需要时记录发送字节与计时分项。 */
static void prepare_round(Bench *b) {
    const Round *r = &b->plan[b->phase];
    int timed = measuring(b);
    Stamp start = clock_now();
    if (b->phase == FIRST_ROUND) {
        memset(b->up_mask,0,sizeof(b->up_mask));
        memset(b->down_mask,0,sizeof(b->down_mask));
        memset(b->up_hash,0,sizeof(b->up_hash));
        memset(b->down_hash,0,sizeof(b->down_hash));
        b->tick_start = start;
        b->tick_at_s[local_step(b)] = elapsed(b, b->origin, start) * 1e-3;
    }
    double crc_ms = 0.0;
    unsigned n = frame_size(b,r->type);
    if (r->type==COMMIT) b->live.usbPoll=usb_exchange(b) ? usb_poll_node(b) : 0;
    memset(b->tx, 0, sizeof(b->tx));
    for (unsigned node = 0; node < b->count; node++) {
        if (!(r->nodes & (1u << node))) continue;
        uint8_t mask = 0;
        uint32_t hashes[2] = {0, 0};
        if (r->actions[node] == VERIFY_UP) {
            mask = b->up_mask[node];
            memcpy(hashes, b->up_hash[node], sizeof(hashes));
        } else if (r->actions[node] == VERIFY_DOWN) {
            mask = b->down_mask[node];
            memcpy(hashes,b->down_hash[node],sizeof(hashes));
        }
        seal(b, b->tx[node], r->type, node, wire_step(b), r->actions[node], mask, hashes, &crc_ms);
        if (r->type == PREPARE && node == 0) {
            b->prepare_hash = fnv(b->tx[node] + 17, 64);
        }
    }
    if (timed && b->record_raw) {
        int p = b->phase - FIRST_ROUND;
        size_t base_part = ((size_t)local_step(b) * b->rounds + (size_t)p) * PART_COUNT;
        b->part_ms[base_part + FRAME_BUILD] = elapsed(b, start, clock_now()) - crc_ms;
        b->part_ms[base_part + TX_CRC] = crc_ms;
        for (unsigned node = 0; node < b->count; node++) {
            if (r->nodes & (1u << node)) {
                size_t tx_off = (((size_t)local_step(b) * b->rounds + (size_t)p) * b->count + node) * MAX_WIRE;
                memcpy(b->tx_raw + tx_off, b->tx[node], n);
            }
        }
    }
    b->seen = 0;
    b->attempts = 0;
    b->active = 1;
}

/* 中文导读：逐帧解析并校验 UDP 回包：帧头、长度、CRC-16、会话、步号、阶段、重复/冲突检测。 */
static void accept(Bench *b, const uint8_t *p, unsigned n, Stamp at, double *crc_ms) {
    if (!valid_header(p, n)) {
        b->rejected++;
        return;
    }
    Stamp start = clock_now();
    uint16_t crc = crc_compute(b->crc, p + 2, n - 4);
    *crc_ms = elapsed(b, start, clock_now());
    if (crc != read16(p + n - 2) || p[5] < 1 || p[5] > b->count || p[6] || read32(p + 9) != b->session) {
        b->rejected++;
        return;
    }
    uint32_t step = read32(p + 13);
    if (p[3] == ERROR_FRAME && b->phase != b->abort_phase &&
        (step == wire_step(b) || step == (uint32_t)b->step || step == NO_STEP)) {
        char label[150];
        snprintf(label, sizeof(label), "Board %u ERROR step %u code %u detail %u stage %u",
                 p[5], step, read16(p + 17), read16(p + 19), p[21]);
        failed(b, label);
        return;
    }
    unsigned node = p[5] - 1u;
    unsigned bit = 1u << node;
    const Round *r = &b->plan[b->phase];
    if (step != wire_step(b) || p[3] != r->reply || !(r->nodes & bit) ||
        (r->actions[node] && p[17] != r->actions[node])) {
        b->rejected++;
        return;
    }
    if (b->seen & bit) {
        if (b->rx_len[node] != n || memcmp(b->rx[node], p, n)) {
            if (b->phase == b->abort_phase) b->rejected++;
            else failed(b, "Conflicting duplicate.");
        } else {
            b->duplicates++;
        }
        return;
    }
    memcpy(b->rx[node], p, n);
    b->rx_len[node] = (uint16_t)n;
    b->rx_at[node] = at;
    b->seen |= (uint8_t)bit;
}

static int profile_ok(Bench *b, const uint8_t *p, unsigned node, int final) {
    /* HELLO_ACK [16,20) is reserved and [20,24) is the firmware build ID.
       Both fields remain covered by the frame CRC, but do not gate compatibility. */
    if (read32(p) != 2000 || read32(p + 4) != SCHEMA || read32(p + 8) != 10000 || read32(p + 12) != b->count ||
        (read32(p + 24) & 3) != 3 ||
        read32(p + 28) != node + 1 || read16(p + 62)) return 0;
    uint32_t flags = read32(p + 24);
    if (b->param_size[node] && !(flags & VIRTUAL_SUPPORTED)) {
        failed(b, "Virtual parameter import unsupported. Update HIL firmware on all boards or disable [13].");
        return 0;
    }
    if (!!(flags & VIRTUAL_ACTIVE) != final) return 0;
    b->profile_flags[node] = flags;
    for (int i = 0; i < 5; i++) {
        int lo = b->low[node][i] = read16(p + 32 + 2*i);
        int hi = b->high[node][i] = read16(p + 42 + 2*i);
        int mid = b->center[node][i] = read16(p + 52 + 2*i);
        if (lo < 1000 || hi > 2000 || lo > hi || mid < 1000 || mid > 2000) return 0;
        if (!(flags & VIRTUAL_SUPPORTED) && (lo != 1000 || hi != 2000 || mid != 1500)) return 0;
        if (!(flags & (1u << (16+i))) && (mid < lo || mid > hi)) return 0;
    }
    if (final) b->imported |= (uint8_t)(1u << node);
    return 1;
}

/* 原始 PWM 单独送给示波器。模型按本机归一化指令计算偏角。 */
static void plant_commands(const Bench *b, double *out, const uint16_t *raw) {
    for (unsigned node=0; node<b->count; ++node) {
        const uint32_t flags=b->profile_flags[node];
        for (unsigned i=0; i<4; ++i) {
            /* 旧版 mock 的固定行程仅左副翼反向，新版按本机实际标定。 */
            const int reverse=(flags & VIRTUAL_SUPPORTED) ? !!(flags & (1u << (8+i))) : i==0;
            out[i*b->count+node]=cofly_pwm_command(raw[5*node+i],reverse,
                b->low[node][i],b->center[node][i],b->high[node][i],
                !!(flags & (1u << (16+i))),i==3);
        }
    }
}

static int tx_ok(const uint8_t *p, uint8_t allowed, uint16_t bytes) {
    if (p[1] != allowed || (p[2] & ~allowed)) return 0;
    for (unsigned side = 0; side < 2; side++) {
        int sent = (p[2] & (1u << side)) != 0;
        if (read16(p + 24 + 2 * side) != (sent ? bytes : 0) || (!sent && read32(p + 8 + 4 * side))) return 0;
    }
    return 1;
}

static int rx_ok(const uint8_t *p, uint8_t mask, const uint32_t h[2], uint16_t bytes) {
    if (p[3] != mask) return 0;
    for (unsigned i = 0; i < 2; i++) {
        int wanted = (mask & (1u << i)) != 0;
        if (read32(p + 16 + 4 * i) != (wanted ? h[i] : 0) ||
            read16(p + 28 + 2 * i) != (wanted ? bytes : 0) ||
            read16(p + 32 + 2 * i) != (wanted ? bytes : 0)) {
            return 0;
        }
    }
    return 1;
}

static int content_ok(Bench *b, const Round *r) {
    for (unsigned node = 0; node < b->count; node++) {
        if (!(r->nodes & (1u << node))) continue;
        const uint8_t *p = b->rx[node] + 17;
        switch (r->type) {
            case HELLO:
                if (!profile_ok(b,p,node,0)) return 0;
                break;
            case PARAM_CHUNK:
                if (!profile_ok(b,p,node,b->param_offset+PARAM_BYTES>=b->param_size[node])) return 0;
                break;
            case TUNE:
                if (!profile_ok(b,p+4,node,b->param_size[node]!=0)) return 0;
                break;
            case QUIESCE:
                if (read32(p) != 10000) return 0;
                break;
            case PREPARE:
                if (read32(p) != (node == 0 ? b->prepare_hash : fnv(b->tx[node] + 17, 64))) return 0;
                break;
            case PHASE:
                if (read16(p + 4) || read16(p + 6)) return 0;
                switch (r->actions[node]) {
                    case TX_UP: {
                        unsigned parent=parent_of(node), side=side_of(node);
                        if (!tx_ok(p, 1u<<side, 42)) return 0;
                        b->up_mask[parent] |= p[2];
                        b->up_hash[parent][side] = read32(p+8+4*side);
                        break;
                    }
                    case VERIFY_UP:
                        if (!rx_ok(p,b->up_mask[node],b->up_hash[node],42)) return 0;
                        break;
                    case TX_DOWN: {
                        uint8_t allowed=node ? (1u<<side_of(node)) : 3;
                        if (!tx_ok(p,allowed,48)) return 0;
                        for(unsigned child=1;child<b->count;++child) {
                            if(parent_of(child)!=node) continue;
                            unsigned side=side_of(child);
                            b->down_mask[child]=p[2] & (1u<<side);
                            b->down_hash[child][side]=read32(p+8+4*side);
                        }
                        break;
                    }
                    case VERIFY_DOWN:
                        if (!rx_ok(p,b->down_mask[node],b->down_hash[node],48)) return 0;
                        break;
                }
                break;
            case COMMIT: {
                int sample=(b->profile_flags[node]&VIRTUAL_SUPPORTED) && b->step%LOG_PERIOD==0;
                if (b->rx_len[node]==19+USB_RECORD) {
                    if (sample || b->live.usbPoll!=node+1 || p[USB_RECORD-1]) return 0;
                    break;
                }
                if (b->rx_len[node]!=(sample ? LOG_FRAME : 19)) return 0;
                if (sample && read32(p)!=(uint32_t)b->step*2000u) return 0;
                break;
            }
            case RUN: {
                if (read16(p + 10) != 0) return 0;
                size_t pwm_base = ((size_t)local_step(b) * b->count + node) * 5;
                for (unsigned i = 0; i < 5; i++) {
                    uint16_t pwm = read16(p + 2 * i);
                    if (pwm < b->low[node][i] || pwm > b->high[node][i]) return 0;
                    b->pwm[pwm_base + i] = pwm;
                }
                break;
            }
        }
    }
    return 1;
}

static void finish_round(Bench *b, double final_rx, double final_crc) {
    const Round *r = &b->plan[b->phase];
    int timed = measuring(b);
    int tick = local_step(b);
    int p = b->phase - FIRST_ROUND;
    Stamp last = b->first_tx;
    for (unsigned node = 0; node < b->count; node++) {
        if (!(r->nodes & (1u << node))) continue;
        if (b->rx_at[node] > last) last = b->rx_at[node];
        if (timed && b->record_raw && b->rx_len[node]<=MAX_FRAME) {
            /* Full sampled COMMITTED frames are archived in FlightLogPackets. */
            size_t rx_off = (((size_t)tick * b->rounds + (size_t)p) * b->count + node) * MAX_FRAME;
            size_t len_off = ((size_t)tick * b->rounds + (size_t)p) * b->count + node;
            memcpy(b->rx_raw + rx_off, b->rx[node], b->rx_len[node]);
            b->rx_len_log[len_off] = b->rx_len[node];
        }
    }
    if (timed) {
        size_t idx = (size_t)tick * b->rounds + (size_t)p;
        b->wait_ms[idx] = elapsed(b, b->first_tx, last);
        b->attempts_log[idx] = (uint8_t)(b->attempts > 255 ? 255 : b->attempts);
        if (b->record_raw) {
            size_t base_part = idx * PART_COUNT;
            b->part_ms[base_part + FINAL_RX_PROCESS] = final_rx;
            b->part_ms[base_part + FINAL_RX_CRC] = final_crc;
        }
    } else if (r->type!=TUNE) {
        b->setup_ms[b->phase == b->abort_phase ? 2 : b->phase] = elapsed(b, b->first_tx, last);
    }

    Stamp start = clock_now();
    if (!content_ok(b, r)) {
        failed(b, "Reply content, UART evidence or virtual PWM contract failed.");
        return;
    }
    if (timed && b->record_raw) {
        size_t base_part = ((size_t)tick * b->rounds + (size_t)p) * PART_COUNT;
        b->part_ms[base_part + VALIDATE] = elapsed(b, start, clock_now());
    }

    start = clock_now();
    if ((r->type == HELLO || r->type == PARAM_CHUNK) && b->param_size[0]) {
        if (r->type == PARAM_CHUNK) b->param_offset+=PARAM_BYTES;
        uint8_t remaining=(uint8_t)(((1u << b->count)-1u) & ~b->imported);
        if (remaining) b->plan[START_HELLO]=(Round){PARAM_CHUNK,PARAM_ACK,remaining,{0},"PARAM_CHUNK"};
        else b->phase=START_QUIESCE;
    } else if (r->type==TUNE) {
        acknowledge(b,read16(b->rx[b->live.node]+17));
        b->phase=FIRST_ROUND;
    } else if (r->type == COMMIT) {
        /* All nodes acknowledged this step. A USB edit uses the same TUNE round
           as a local client before the next PREPARE, never a second control run. */
        b->live.usbAck=b->live.usbStatus=0;
        for (unsigned i=0;i<b->count;i++) if (b->rx_len[i]==19+USB_RECORD) {
            b->live.usbNode=i+1;
            memcpy(b->live.record,b->rx[i]+17,USB_RECORD);
        }
        if (b->rx_len[0]==LOG_FRAME) {
            /* Append only after every node has validated this commit. */
            for (unsigned node=0;node<b->count;node++)
                memcpy(b->log_packets+((size_t)b->log_rows*b->count+node)*LOG_FRAME,b->rx[node],LOG_FRAME);
            publish_sample(b);
            b->log_rows++;
        }
        b->mask_log[(size_t)tick * 2 + 0] = b->up_mask[0];
        b->mask_log[(size_t)tick * 2 + 1] = b->down_mask[1] | b->down_mask[2];
        b->step++;
        b->phase = (b->continuous || b->step < b->target) ? FIRST_ROUND : b->abort_phase;
    } else {
        if (r->type == ABORT) b->aborted = b->seen;
        b->phase++;
    }
    b->active = 0;
    if (timed) {
        Stamp done = clock_now();
        if (b->record_raw) {
            size_t base_part = ((size_t)tick * b->rounds + (size_t)p) * PART_COUNT;
            b->part_ms[base_part + SWITCH] = elapsed(b, start, done);
        }
        if (r->type == COMMIT) {
            b->tick_ms[tick] = elapsed(b, b->tick_start, done);
        }
    }
}

#ifndef COFLY_PROTOCOL_TEST
static void send_requested(SimStruct *S, Bench *b, uint8_t nodes) {
    for (int node = 0; node < b->count; node++) {
        if (nodes & (1u << node)) {
            memcpy(ssGetOutputPortSignal(S, node), b->tx[node], MAX_FRAME);
            ((boolean_T *)ssGetOutputPortSignal(S, b->count+1))[node] = 1;
        }
    }
    *(real_T *)ssGetOutputPortSignal(S, b->count+0) = frame_size(b,b->plan[b->phase].type);
    b->attempts++;
    b->last_tx = clock_now();
    if (b->attempts == 1) b->first_tx = b->last_tx;
}

/* 中文导读：在每拍 PREPARE 前同时锁存上一主步的 21 个状态量和实时输入口 3 的 8 路遥控/制导指令。 */
static int stage_plant_input(SimStruct *S, Bench *b, Stamp now) {
    if (!b->grid_start) b->grid_start = now;
    const double *wire = ssGetInputPortSignal(S, 2);
    for (unsigned k = 0; k < 7*b->count; k++) {
        int row = (int)(k % 7);
        double v = wire[k];
        if (!isfinite(v) || (row == 6 ? (v < 0 || v > 1000) : fabs(v) > (row < 3 ? 3600 : 10000))) {
            failed(b, "Plant state outside CoFly wire contract.");
            return 1;
        }
    }
    memcpy(b->wire, wire, 7*b->count*sizeof(*wire));

    const double *rc = ssGetInputPortSignal(S, 3);
    for (unsigned ch = 0; ch < 8; ch++) {
        double v = rc[ch];
        if (!isfinite(v)) {
            failed(b, "Radio command contains non-finite value.");
            return 1;
        }
        if (v > 1.0) v = 1.0;
        if (v < -1.0) v = -1.0;
        b->live_radio[ch] = (float)v;
        b->radio_log[(size_t)local_step(b) * 8 + ch] = (float)v;
    }
    return 1;
}

static void mdlInitializeSizes(SimStruct *S) {
    int params=ssGetSFcnParamsCount(S);
    if(params<4 || params>9){ssSetErrorStatus(S,"Expected 4 to 9 parameters.");return;}
    ssSetNumSFcnParams(S,params);
    int monitor=params>=5, nodes=3; // existing three-board SLX files
    if(params>=7) {
        if(params==9) ssSetSFcnParamTunable(S,8,SS_PRM_NOT_TUNABLE);
        if(params>=8) ssSetSFcnParamTunable(S,7,SS_PRM_NOT_TUNABLE);
        monitor=mxGetScalar(ssGetSFcnParam(S,4))==1;
        ssSetSFcnParamTunable(S,6,SS_PRM_NOT_TUNABLE);
    }
    if(params>=6) {
        const mxArray *arg=ssGetSFcnParam(S,5);
        double n=mxIsDouble(arg)&&!mxIsComplex(arg)&&mxGetNumberOfElements(arg)==1?mxGetScalar(arg):0;
        if(n!=1 && n!=3 && n!=4 && n!=5 && n!=7){ssSetErrorStatus(S,"Invalid aircraft count."); return;}
        nodes=(int)n;
        ssSetSFcnParamTunable(S,5,SS_PRM_NOT_TUNABLE);
    }
    ssSetSFcnParamTunable(S, 0, SS_PRM_NOT_TUNABLE);
    ssSetSFcnParamTunable(S, 1, SS_PRM_NOT_TUNABLE);
    ssSetSFcnParamTunable(S, 2, SS_PRM_NOT_TUNABLE);
    ssSetSFcnParamTunable(S, 3, SS_PRM_NOT_TUNABLE);

    if (!ssSetNumInputPorts(S, 4)) return;
    ssSetInputPortWidth(S, 0, RX_CAPACITY);
    ssSetInputPortDataType(S, 0, SS_UINT8);
    ssSetInputPortWidth(S, 1, 1);
    ssSetInputPortDataType(S, 1, SS_UINT16);
    ssSetInputPortWidth(S, 2, 7*nodes);
    ssSetInputPortDataType(S, 2, SS_DOUBLE);
    ssSetInputPortWidth(S, 3, 8);
    ssSetInputPortDataType(S, 3, SS_DOUBLE);
    for (int p = 0; p < 4; p++) {
        ssSetInputPortRequiredContiguous(S, p, 1);
        ssSetInputPortDirectFeedThrough(S, p, 1);
    }

    if (!ssSetNumOutputPorts(S, nodes + (monitor ? 7 : 6))) return;
    ssSetOutputPortWidth(S, ssGetNumOutputPorts(S)-1, 4*nodes);
    ssSetOutputPortDataType(S, ssGetNumOutputPorts(S)-1, SS_DOUBLE);
    if (params>=5) ssSetSFcnParamTunable(S, 4, SS_PRM_NOT_TUNABLE);
    if (monitor) {
        ssSetOutputPortWidth(S, nodes+5, 1);
        ssSetOutputPortDataType(S, nodes+5, SS_DOUBLE);
    }
    for (int p = 0; p < nodes; p++) {
        ssSetOutputPortWidth(S, p, MAX_FRAME);
        ssSetOutputPortDataType(S, p, SS_UINT8);
    }
    ssSetOutputPortWidth(S, nodes+0, 1);
    ssSetOutputPortDataType(S, nodes+0, SS_DOUBLE);
    ssSetOutputPortWidth(S, nodes+1, nodes);
    ssSetOutputPortDataType(S, nodes+1, SS_BOOLEAN);
    ssSetOutputPortWidth(S, nodes+2, 1);
    ssSetOutputPortDataType(S, nodes+2, SS_BOOLEAN);
    ssSetOutputPortWidth(S, nodes+3, 1);
    ssSetOutputPortDataType(S, nodes+3, SS_BOOLEAN);
    ssSetOutputPortWidth(S, nodes+4, 5*nodes);
    ssSetOutputPortDataType(S, nodes+4, SS_UINT16);

    ssSetNumSampleTimes(S, 1);
    ssSetNumPWork(S, 1);
    ssSetOptions(S, 0);
}

static void mdlInitializeSampleTimes(SimStruct *S) {
    ssSetSampleTime(S, 0, INHERITED_SAMPLE_TIME);
    ssSetOffsetTime(S, 0, 0);
}

#define MDL_START
static void mdlStart(SimStruct *S) {
    if (ssGetNumSFcnParams(S) >= 5) {
        const mxArray *opt = ssGetSFcnParam(S, 4);
        if (!mxIsDouble(opt) || mxIsComplex(opt) || mxGetNumberOfElements(opt) != 1 ||
            (mxGetScalar(opt)!=1.0 && !(ssGetNumSFcnParams(S)>=7 && mxGetScalar(opt)==0.0))) {
            ssSetErrorStatus(S, "Invalid timing output flag.");
            return;
        }
    }
    const mxArray *argSid = ssGetSFcnParam(S, 0);
    if (!mxIsDouble(argSid) || mxIsComplex(argSid) || mxGetNumberOfElements(argSid) != 1) {
        ssSetErrorStatus(S, "SessionId must be a real scalar double (0 for auto).");
        return;
    }
    double sidVal = mxGetScalar(argSid);
    if (!isfinite(sidVal) || sidVal < 0.0 || sidVal > 4294967294.0 || sidVal != floor(sidVal)) {
        ssSetErrorStatus(S, "SessionId must be 0 or an integer in [1, 4294967294].");
        return;
    }

    const mxArray *argDt = ssGetSFcnParam(S, 2);
    if (!mxIsDouble(argDt) || mxIsComplex(argDt) || mxGetNumberOfElements(argDt) != 1) {
        ssSetErrorStatus(S, "HilStep_s must be a scalar double.");
        return;
    }
    double dt = mxGetScalar(argDt);
    if (dt != 0.002) {
        ssSetErrorStatus(S, "CoFly V2 requires a 2 ms HIL step (0.002).");
        return;
    }

    const mxArray *argCount = ssGetSFcnParam(S, 1);
    if (!mxIsDouble(argCount) || mxIsComplex(argCount) || mxGetNumberOfElements(argCount) != 1) {
        ssSetErrorStatus(S, "TickCount must be a real scalar double (0 for StopTime auto).");
        return;
    }
    double countVal = mxGetScalar(argCount);
    int target = 0, continuous=0;
    if (countVal == 0.0) {
        double tFinal = (double)ssGetTFinal(S);
        if (!isfinite(tFinal) || tFinal <= 0.0) {
            target = WINDOW_STEPS;
            continuous=1;
        } else {
            double steps = tFinal / dt;
            if (steps > (double)MAX_STEPS + 0.5) {
                ssSetErrorStatus(S, "StopTime exceeds 600 s maximum (300000 steps @ 2 ms).");
                return;
            }
            target = (int)llround(steps);
        }
    } else {
        if (!isfinite(countVal) || countVal < 1.0 || countVal > (double)MAX_STEPS || countVal != floor(countVal)) {
            ssSetErrorStatus(S, "TickCount must be an integer in [1, 300000] or 0 for auto.");
            return;
        }
        target = (int)countVal;
    }
    if (target < 1 || target > MAX_STEPS) {
        ssSetErrorStatus(S, "Computed target step count must be in [1, 300000].");
        return;
    }

    const mxArray *argRaw = ssGetSFcnParam(S, 3);
    if (!mxIsDouble(argRaw) || mxIsComplex(argRaw) || mxGetNumberOfElements(argRaw) != 1) {
        ssSetErrorStatus(S, "RecordRawPackets must be a scalar double (0 or 1).");
        return;
    }
    int recordRaw = (mxGetScalar(argRaw) != 0.0) ? 1 : 0;
    if (recordRaw && (continuous || target > RAW_MAX_STEPS)) {
        ssSetErrorStatus(S, "RecordRawPackets=1 only supports up to 60 s (30000 steps). Set RecordRawPackets=0 for longer runs.");
        return;
    }

    LARGE_INTEGER freq;
    if (!QueryPerformanceFrequency(&freq) || freq.QuadPart <= 0) {
        ssSetErrorStatus(S, "High-resolution Windows clock unavailable.");
        return;
    }

    Bench *b = (Bench *)calloc(1, sizeof(Bench));
    if (!b) {
        ssSetErrorStatus(S, "Bench struct allocation failed.");
        return;
    }

    make_plan(b,ssGetInputPortWidth(S,2)/7);
    b->receiver[0]=100.;
    for (int i=0;i<8;i++) {
        const double defaults[5]={1000,1500,2000,1,10};
        memcpy(b->receiver+1+i*5,defaults,sizeof(defaults));
    }
    if (ssGetNumSFcnParams(S)>=8) {
        const mxArray *map=ssGetSFcnParam(S,7);
        if (!mxIsDouble(map)||mxIsSparse(map)||mxIsComplex(map)||mxGetNumberOfElements(map)!=41) {
            free_bench(b);ssSetErrorStatus(S,"Invalid RC calibration.");return;
        }
        memcpy(b->receiver,mxGetPr(map),sizeof(b->receiver));
        for (int i=0;i<8;i++) {
            const double *a=b->receiver+1+i*5;
            if (!(b->receiver[0]>4 && b->receiver[0]<=500 && a[0]>=800 && a[2]<=2200 &&
                  a[4]>=0 && a[0]<a[1]-a[4] && a[2]>a[1]+a[4] && fabs(a[3])==1)) {
                free_bench(b);ssSetErrorStatus(S,"Invalid RC rate, range, reverse or dead zone.");return;
            }
        }
    }
    if (ssGetNumSFcnParams(S)>=7 && !mxIsEmpty(ssGetSFcnParam(S,6))) {
        const mxArray *files=ssGetSFcnParam(S,6);
        size_t rows=mxGetM(files);
        if (!mxIsUint8(files)||mxIsComplex(files)||!rows||rows>PARAM_LIMIT||mxGetN(files)!=b->count) {
            free_bench(b); ssSetErrorStatus(S,"Invalid virtual parameter file matrix."); return;
        }
        for (unsigned i=0;i<b->count;++i) {
            const uint8_t *data=(const uint8_t *)mxGetData(files)+i*rows;
            size_t size=rows;
            while (size && !data[size-1]) --size;
            if (!size) { free_bench(b); ssSetErrorStatus(S,"Missing virtual parameter file."); return; }
            b->param_file[i]=data;
            b->param_size[i]=(uint32_t)size;
        }
    }
    size_t cap = (size_t)target;
    b->tick_ms      = (double *)calloc(cap, sizeof(double));
    b->tick_at_s    = (double *)calloc(cap, sizeof(double));
    b->plant_ms     = (double *)calloc(cap, sizeof(double));
    b->closure_ms   = (double *)calloc(cap, sizeof(double));
    b->wait_ms      = (double *)calloc(cap * b->rounds, sizeof(double));
    b->attempts_log = (uint8_t *)calloc(cap * b->rounds, sizeof(uint8_t));
    b->mask_log     = (uint8_t *)calloc(cap * 2, sizeof(uint8_t));
    b->pwm          = (uint16_t *)calloc(cap * b->count * 5, sizeof(uint16_t));
    b->radio_log    = (float *)calloc(cap * 8, sizeof(float));

    b->receiver_us=(uint16_t *)calloc(cap*8,sizeof(uint16_t));
    b->log_packets=(uint8_t *)calloc(((cap+LOG_PERIOD-1)/LOG_PERIOD)*b->count,LOG_FRAME);
    int allocOk = b->receiver_us && b->log_packets && b->tick_ms && b->tick_at_s && b->plant_ms && b->closure_ms &&
                  b->wait_ms && b->attempts_log && b->mask_log && b->pwm && b->radio_log;

    if (allocOk && recordRaw) {
        b->part_ms    = (double *)calloc(cap * b->rounds * PART_COUNT, sizeof(double));
        b->tx_raw     = (uint8_t *)calloc(cap * b->rounds * b->count * MAX_WIRE, sizeof(uint8_t));
        b->rx_raw     = (uint8_t *)calloc(cap * b->rounds * b->count * MAX_FRAME, sizeof(uint8_t));
        b->rx_len_log = (uint8_t *)calloc(cap * b->rounds * b->count, sizeof(uint8_t));
        allocOk = b->part_ms && b->tx_raw && b->rx_raw && b->rx_len_log;
    }

    if (!allocOk) {
        free_bench(b);
        ssSetErrorStatus(S, "Failed to allocate HIL trace buffers.");
        return;
    }

    b->dt = dt;
    b->last_boundary = -1;
    b->session = (sidVal == 0.0) ? next_auto_session() : (uint32_t)sidVal;
    b->target = target;
    b->continuous=continuous;
    if (ssGetNumSFcnParams(S)>=9 && !open_live(b,ssGetSFcnParam(S,8))) {
        free_bench(b);
        ssSetErrorStatus(S,"Cannot open simulation logs or local station channel. Check for another running session.");
        return;
    }
    b->record_raw = recordRaw;
    b->ms_per_count = 1000.0 / (double)freq.QuadPart;
    b->failure_step = -1;
    b->failure_phase = -1;
    crc_init(b->crc);
    b->origin = clock_now();
    ssSetPWorkValue(S, 0, b);
}

static void mdlOutputs(SimStruct *S, int_T tid) {
    (void)tid;
    if (!ssIsMajorTimeStep(S)) return;

    Bench *b = (Bench *)ssGetPWorkValue(S, 0);
    if(!b)return;
    boolean_T *gate = (boolean_T *)ssGetOutputPortSignal(S, b->count+1);
    boolean_T *again = (boolean_T *)ssGetOutputPortSignal(S, b->count+2);
    boolean_T *commit = (boolean_T *)ssGetOutputPortSignal(S, b->count+3);
    for(int i=0;i<ssGetInputPortWidth(S,2)/7;++i)gate[i]=0;
    *again = 1;
    *commit = 0;
    if (!b) return;

    Stamp now = clock_now();
    int logical = (int)llround(ssGetT(S) / b->dt);
    if (logical != b->last_boundary) {
        if (logical != b->last_boundary + 1 || logical != b->step) {
            ssSetErrorStatus(S, "Logical boundary advanced without exactly one committed step.");
            return;
        }
        b->last_boundary = logical;
        b->iterations = 0;
        if (b->awaiting_plant) {
            int k = local_step(b) - 1;
            b->plant_ms[k] = elapsed(b, b->commit_at, now);
            b->closure_ms[k] = elapsed(b, b->tick_start, now);
            b->plant_steps++;
            b->awaiting_plant = 0;
            slide_window(b);
        }
    }

    if (ssGetNumOutputPorts(S) == b->count + 7) {
        *ssGetOutputPortRealSignal(S, b->count+5) = b->plant_steps ? b->tick_ms[b->plant_steps - b->window_start - 1] : 0.;
    }

    if (++b->iterations >= 20000000) {
        ssSetErrorStatus(S, "UDP iteration limit reached before the plant was released.");
        return;
    }

    if (b->awaiting_plant) {
        *again = 0;
        return;
    }


    int step_before = b->step;
    if (b->active) {
        double rx_ms = 0.0;
        double crc_ms = 0.0;
        int timed = measuring(b);
        int tick = local_step(b);
        int p = b->phase - FIRST_ROUND;
        unsigned n = *(const uint16_T *)ssGetInputPortSignal(S, 1);
        if (n) {
            Stamp start = clock_now();
            accept(b, (const uint8_t *)ssGetInputPortSignal(S, 0), n, now, &crc_ms);
            rx_ms = elapsed(b, start, clock_now());
            if (timed && b->record_raw) {
                size_t base_part = ((size_t)tick * b->rounds + (size_t)p) * PART_COUNT;
                b->part_ms[base_part + RX_PROCESS] += rx_ms;
                b->part_ms[base_part + RX_CRC] += crc_ms;
            }
        }
        if (b->active) {
            uint8_t missing = b->plan[b->phase].nodes & ~b->seen;
            if (!missing) {
                finish_round(b, rx_ms, crc_ms);
            } else if (elapsed(b, b->last_tx, now) >= 100.0) {
                if (b->attempts < 3) {
                    send_requested(S, b, missing);
                    return;
                }
                if (b->phase == b->abort_phase) {
                    b->aborted = b->seen;
                    b->setup_ms[2] = elapsed(b, b->first_tx, now);
                    failed(b, "ABORT timeout.");
                    b->phase = (b->abort_phase+1);
                } else {
                    char label[120];
                    snprintf(label, sizeof(label), "Missing board mask %u after three attempts.", missing);
                    failed(b, label);
                }
            }
        }
    }

    if (b->step > 0) {
        const uint16_t *raw=b->pwm+(size_t)(local_step(b)-1)*b->count*5;
        memcpy(ssGetOutputPortSignal(S,b->count+4),raw,5*b->count*sizeof(*raw));
        plant_commands(b,ssGetOutputPortRealSignal(S,ssGetNumOutputPorts(S)-1),raw);
    }
    if (b->step != step_before) {
        b->commit_at = clock_now();
        b->awaiting_plant = 1;
        *commit = 1;
        *again = 0;
        return;
    }

    if (b->phase == (b->abort_phase+1)) {
        *again = 0;
        if (b->failure[0]) {
            ssSetErrorStatus(S, "CoFly transaction aborted before solver advance.");
        }
    } else if (!b->active) {
        if (b->phase==FIRST_ROUND) poll_live(b);
        if (b->phase == FIRST_ROUND && !stage_plant_input(S, b, now)) return;
        prepare_round(b);
        send_requested(S, b, b->plan[b->phase].nodes);
    }
}

static void scalar(mxArray *log, const char *name, double v) {
    mxSetField(log, 0, name, mxCreateDoubleScalar(v));
}

static void binary(mxArray *log, const char *name, mxClassID type, mwSize ndim,
                   const mwSize *dims, const void *data, size_t bytes) {
    mxArray *a = mxCreateNumericArray(ndim, dims, type, mxREAL);
    if (bytes > 0 && data != NULL) {
        memcpy(mxGetData(a), data, bytes);
    }
    mxSetField(log, 0, name, a);
}

static mxArray *make_log(const Bench *b) {
    const mwSize n = (mwSize)local_step(b);
    const char *names[] = {
        "Session", "Completed", "TargetSteps", "PlantSteps", "RecordRawPackets",
        "Aborted", "Rejected", "Duplicates", "Failure", "FailingStep", "FailingPhase",
        "SetupAbortMs", "PhaseNames", "TickMs", "TickAt", "PhaseMs", "PhaseAttempts",
        "UartMasks", "PwmUs", "RadioCmd", "PlantMs", "ClosedLoopMs",
        "ReceiverUs", "FlightLogPackets", "FlightLog", "FlightLogColumns", "FlightLogInteger",
        "Timing", "TxRaw", "RxRaw", "RxLengths", "LastPreparedWire", "VirtualParamMask", "FirstRecordedStep", "StreamError"
    };
    mxArray *log = mxCreateStructMatrix(1, 1, sizeof(names) / sizeof(names[0]), names);
    scalar(log, "Session", (double)b->session);
    scalar(log, "VirtualParamMask", (double)b->imported);
    scalar(log, "Completed", (double)b->step);
    scalar(log, "TargetSteps", b->continuous ? mxGetInf() : (double)b->target);
    scalar(log, "FirstRecordedStep", b->window_start);
    scalar(log, "StreamError", b->live.io_error);
    scalar(log, "PlantSteps", (double)b->plant_steps);
    scalar(log, "RecordRawPackets", (double)b->record_raw);
    scalar(log, "Aborted", (double)b->aborted);
    scalar(log, "Rejected", (double)b->rejected);
    scalar(log, "Duplicates", (double)b->duplicates);
    scalar(log, "FailingStep", (double)b->failure_step);
    scalar(log, "FailingPhase", (double)b->failure_phase);
    mxSetField(log, 0, "Failure", mxCreateString(b->failure));

    const mwSize three[] = {1, 3};
    const mwSize wireDims[] = {7*b->count, 1};
    binary(log, "LastPreparedWire", mxDOUBLE_CLASS, 2, wireDims, b->wire, 7*b->count*sizeof(double));
    const mwSize tickDims[] = {n, 1};
    const mwSize pwmDims[] = {5, b->count, n};
    const mwSize radioDims[] = {8, n};

    binary(log, "SetupAbortMs", mxDOUBLE_CLASS, 2, three, b->setup_ms, sizeof(b->setup_ms));
    binary(log, "TickMs", mxDOUBLE_CLASS, 2, tickDims, b->tick_ms, (size_t)n * sizeof(double));
    binary(log, "TickAt", mxDOUBLE_CLASS, 2, tickDims, b->tick_at_s, (size_t)n * sizeof(double));
    binary(log, "PlantMs", mxDOUBLE_CLASS, 2, tickDims, b->plant_ms, (size_t)n * sizeof(double));
    binary(log, "ClosedLoopMs", mxDOUBLE_CLASS, 2, tickDims, b->closure_ms, (size_t)n * sizeof(double));
    binary(log, "PwmUs", mxUINT16_CLASS, 3, pwmDims, b->pwm, (size_t)n * b->count * 5 * sizeof(uint16_t));
    binary(log, "RadioCmd", mxSINGLE_CLASS, 2, radioDims, b->radio_log, (size_t)n * 8 * sizeof(float));

    binary(log,"ReceiverUs",mxUINT16_CLASS,2,radioDims,b->receiver_us,(size_t)n*8*sizeof(uint16_t));
    const mwSize logDims[]={FlightLogWidth,b->count,b->log_rows};
    mxArray *rows=mxCreateNumericArray(3,logDims,mxDOUBLE_CLASS,mxREAL);
    mxArray *columns=mxCreateCellMatrix(1,FlightLogWidth);
    mxArray *integer=mxCreateLogicalMatrix(1,FlightLogWidth);
    for (int j=0;j<FlightLogWidth;j++) {
        mxSetCell(columns,j,mxCreateString(log_columns[j].name));
        ((mxLogical *)mxGetData(integer))[j]=log_columns[j].integer;
    }
    for (size_t i=0;i<(size_t)b->log_rows*b->count;i++) {
        const uint8_t *data=b->log_packets+i*LOG_FRAME+17;
        for (int j=0;j<FlightLogWidth;j++) {
            uint32_t bits=read32(data+4*j);
            float f;memcpy(&f,&bits,4);
            mxGetPr(rows)[i*FlightLogWidth+j]=log_columns[j].integer ? (double)bits : (double)f;
        }
    }
    mxSetField(log,0,"FlightLog",rows);
    mxSetField(log,0,"FlightLogColumns",columns);
    mxSetField(log,0,"FlightLogInteger",integer);
    const mwSize packetDims[]={LOG_FRAME,b->count,b->record_raw?b->log_rows:0};
    binary(log,"FlightLogPackets",mxUINT8_CLASS,3,packetDims,b->log_packets,packetDims[2]*b->count*LOG_FRAME);
    mxArray *phase = mxCreateDoubleMatrix(n, b->rounds, mxREAL);
    mxArray *tries = mxCreateDoubleMatrix(n, b->rounds, mxREAL);
    mxArray *masks = mxCreateDoubleMatrix(n, 2, mxREAL);
    double *phasePr = mxGetPr(phase);
    double *triesPr = mxGetPr(tries);
    double *masksPr = mxGetPr(masks);
    for (mwSize k = 0; k < n; k++) {
        masksPr[k] = (double)b->mask_log[k * 2 + 0];
        masksPr[k + n] = (double)b->mask_log[k * 2 + 1];
        for (int p = 0; p < b->rounds; p++) {
            size_t idx = (size_t)k * b->rounds + (size_t)p;
            phasePr[k + n * (mwSize)p] = b->wait_ms[idx];
            triesPr[k + n * (mwSize)p] = (double)b->attempts_log[idx];
        }
    }
    mxSetField(log, 0, "PhaseMs", phase);
    mxSetField(log, 0, "PhaseAttempts", tries);
    mxSetField(log, 0, "UartMasks", masks);

    mxArray *labels = mxCreateCellMatrix(1, b->rounds);
    for (int p = 0; p < b->rounds; p++) {
        mxSetCell(labels, p, mxCreateString(b->plan[FIRST_ROUND+p].label));
    }
    mxSetField(log, 0, "PhaseNames", labels);

    if (b->record_raw) {
        const mwSize rxDims[] = {MAX_FRAME, b->count, b->rounds, n};
        const mwSize txDims[] = {MAX_WIRE, b->count, b->rounds, n};
        const mwSize lenDims[] = {b->count, b->rounds, n};
        const mwSize timeDims[] = {n, b->rounds, PART_COUNT};
        binary(log, "TxRaw", mxUINT8_CLASS, 4, txDims, b->tx_raw,
               (size_t)n * b->rounds * b->count * MAX_WIRE);
        binary(log, "RxRaw", mxUINT8_CLASS, 4, rxDims, b->rx_raw,
               (size_t)n * b->rounds * b->count * MAX_FRAME);
        binary(log, "RxLengths", mxUINT8_CLASS, 3, lenDims, b->rx_len_log,
               (size_t)n * b->rounds * b->count);

        mxArray *timing = mxCreateNumericArray(3, timeDims, mxDOUBLE_CLASS, mxREAL);
        double *timingPr = mxGetPr(timing);
        for (mwSize k = 0; k < n; k++) {
            for (int p = 0; p < b->rounds; p++) {
                for (int q = 0; q < PART_COUNT; q++) {
                    size_t src = ((size_t)k * b->rounds + (size_t)p) * PART_COUNT + (size_t)q;
                    timingPr[k + n * ((mwSize)p + b->rounds * (mwSize)q)] = b->part_ms[src];
                }
            }
        }
        mxSetField(log, 0, "Timing", timing);
    } else {
        const mwSize empty0[] = {0, 0};
        binary(log, "TxRaw", mxUINT8_CLASS, 2, empty0, NULL, 0);
        binary(log, "RxRaw", mxUINT8_CLASS, 2, empty0, NULL, 0);
        binary(log, "RxLengths", mxUINT8_CLASS, 2, empty0, NULL, 0);
        binary(log, "Timing", mxDOUBLE_CLASS, 2, empty0, NULL, 0);
    }
    return log;
}

static void mdlTerminate(SimStruct *S) {
    Bench *b = (Bench *)ssGetPWorkValue(S, 0);
    if (!b) return;
    close_live(&b->live);
    mxArray *log = make_log(b);
    mexPutVariable("base", "CoFlyLockstepTrace", log);
    mxDestroyArray(log);
    free_bench(b);
    ssSetPWorkValue(S, 0, NULL);
}

#include "simulink.c"
#endif
