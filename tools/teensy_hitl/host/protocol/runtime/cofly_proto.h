/* 中文导读：CoFly UDP V2 帧格式与字节序辅助函数。 */
#ifndef COFLY_BENCH_PROTO_H
#define COFLY_BENCH_PROTO_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "flight_log.h"

enum { HELLO=1, HELLO_ACK, PREPARE, PREPARED, PHASE, PHASE_ACK, RUN, RESULT,
       ERROR_FRAME, ABORT, ABORTED, QUIESCE, QUIESCED, COMMIT, COMMITTED,
       PARAM_CHUNK, PARAM_ACK, TUNE, TUNED };
enum { PARAM_BYTES=124, PARAM_LIMIT=16384, VIRTUAL_SUPPORTED=64, VIRTUAL_ACTIVE=128, VIRTUAL_TUNING=1u<<24 };
enum { USB_TUNING=1u<<26, USB_RECORD=64, USB_CONTROL=4 };
enum { ARM_UP=1, TX_UP, VERIFY_UP, ARM_DOWN, TX_DOWN, VERIFY_DOWN };
enum { MAX_FRAME=147, RX_CAPACITY=1025, MAX_WIRE=83, VERSION=2 };
#define NO_STEP UINT32_MAX
#define SCHEMA UINT32_C(0x43460004)

static const uint8_t payload_sizes[]={0,16,64,64,4,28,36,0,12,8,0,0,0,4,0,0,128,64,64,68};
/* 中文导读：按协议小端顺序从两个字节拼出 16 位值，避免对网络地址做未对齐的指针转换。 */
static uint16_t read16(const uint8_t *p) {
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}
/* 中文导读：按协议小端顺序从四个字节拼出 32 位值，会话号、拍号和 CAN 帧摘要均使用此函数。 */
static uint32_t read32(const uint8_t *p) {
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
/* 中文导读：把 16 位字段写成协议小端字节；长度、PWM 和 CRC 都采用这个顺序。 */
static void write16(uint8_t *p,uint16_t a) {
    p[0]=(uint8_t)a; p[1]=(uint8_t)(a>>8);
}
/* 中文导读：把 32 位字段写成协议小端字节。binary32 状态也先复制位模式，再走此函数。 */
static void write32(uint8_t *p,uint32_t a) {
    for (int i=0;i<4;i++) p[i]=(uint8_t)(a>>(i*8));
}
/* 中文导读：生成 CRC-16/CCITT-FALSE 查找表。多项式为 0x1021，接收和发送共用此表。 */
static void crc_init(uint16_t table[256]) {
    for(unsigned b=0;b<256;b++) {
        uint16_t v=(uint16_t)(b<<8);
        for(int k=0;k<8;k++) v=(uint16_t)((v<<1)^((v&0x8000)?0x1021:0));
        table[b]=v;
    }
}
/* 中文导读：初值为 0xFFFF。从 Version 字节开始，长度不含 2 字节同步头和末尾 2 字节 CRC。调用方负责传入这段范围。 */
static uint16_t crc_compute(const uint16_t table[256],const uint8_t *p,size_t n) {
    uint16_t v=0xffff;
    for(size_t i=0;i<n;i++) v=(uint16_t)((v<<8)^table[(v>>8)^p[i]]);
    return v;
}
/* 中文导读：计算 PREPARE 载荷的 FNV-1a 32 位摘要。它用于把 PREPARED 与本拍实际发出的状态对应起来；传输错误仍由 CRC 检测。 */
static uint32_t fnv(const uint8_t *p,size_t n) {
    uint32_t h=UINT32_C(2166136261);
    for(size_t i=0;i<n;i++) h=(h^p[i])*UINT32_C(16777619);
    return h;
}
/* 中文导读：构造固定帧头和类型相关载荷，并预留 CRC 字段。局部源 NodeId 为 0，目标用 A/B/C 的 NodeId 1/2/3。返回实际发送长度，发送缓冲区可能比帧更长。 */
static size_t build_body(uint8_t *p,uint8_t type,uint8_t dst,uint32_t sid,uint32_t step,
                         uint8_t action,uint8_t mask,const uint32_t hashes[6], unsigned count) {
    size_t n=payload_sizes[type];
    memset(p,0,n+19);
    p[0]=0xa5; p[1]=0x5a; p[2]=VERSION; p[3]=type; p[6]=dst;
    write16(p+7,(uint16_t)n);
    write32(p+9,sid);
    write32(p+13,step);
    if(type==HELLO) {
        write32(p+17,2000); write32(p+21,SCHEMA); write32(p+25,10000); write32(p+29,count);
    } else if(type==PREPARE) {
        /* Fixed 10 m/s as binary32 with remaining state, radio and permit all zero. */
        write32(p+17+24,UINT32_C(0x41200000));
    } else if(type==PHASE) {
        p[17]=action; p[18]=mask;
        for(unsigned i=0;i<6;++i) write32(p+21+4*i,hashes[i]);
    }
    return n+19;
}
/* 中文导读：在读取更深字段之前核验同步字、版本、保留标志、合法消息类型和实际字节数。UDP Receive 输出的有效长度用于界定校验范围。 */
static int valid_header(const uint8_t *p,size_t n) {
    if(n<19 || n>=RX_CAPACITY || p[0]!=0xa5 || p[1]!=0x5a || p[2]!=VERSION || p[4]) return 0;
    uint8_t type=p[3];
    if(type==COMMITTED && n==LOG_FRAME) return read16(p+7)==LOG_FRAME-19;
    if(type==COMMITTED && n==19+USB_RECORD) return read16(p+7)==USB_RECORD;
    if(type==COMMIT && n==19+USB_CONTROL) return read16(p+7)==USB_CONTROL;
    return type>=1 && type<=TUNED && n==(size_t)payload_sizes[type]+19 && read16(p+7)==payload_sizes[type];
}
#endif
