#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

enum { FRAME = 47, BATCH = 9, RADIO_BYTES = 4 + FRAME * BATCH,
       CMD = 1, FORWARDED = 2, STM_REPLY = 3, TIMEOUT = 4, CONTROL_BYTES = 12 };
typedef struct { uint8_t b[CONTROL_BYTES]; } Control;
typedef struct { Control frame; int64_t when; } TimedControl;

static inline uint8_t crc8(const uint8_t *p, size_t count) {
    uint8_t crc = 0;
    while (count--) {
        crc ^= *p++;
        for (int i=0; i<8; i++)
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0x4d : 0));
    }
    return crc;
}

static inline uint16_t crc16(const uint8_t *p, size_t count) {
    uint16_t crc = 0xffff;
    while (count--) {
        crc ^= (uint16_t)*p++ << 8;
        for (int i=0; i<8; i++)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

static inline void seal(Control *c, uint8_t kind) {
    c->b[2] = kind;
    uint16_t check = crc16(c->b,10);
    c->b[10] = (uint8_t)check;
    c->b[11] = check >> 8;
}

static inline bool valid(const uint8_t *v) {
    int speed=(int8_t)v[7], turn=(int8_t)v[8];
    return v[0]=='L' && v[1]=='C' && v[2]>=CMD && v[2]<=TIMEOUT && v[9]==0 &&
           speed>=-100 && speed<=100 && turn>=-100 && turn<=100 &&
           crc16(v,10)==(v[10] | v[11]<<8);
}

// Recover at the next header even after a missing byte or a partial read.
static inline bool feed(uint8_t *buf, size_t *used, uint8_t byte, bool radar) {
    const size_t len=radar ? FRAME : CONTROL_BYTES;
    const uint8_t first=radar ? 0x54 : 'L', second=radar ? 0x2c : 'C';
    if (*used==0 && byte!=first) return false;
    buf[(*used)++]=byte;
    if (*used==2 && byte!=second) { *used=(byte==first); return false; }
    if (*used<len) return false;
    *used=0;
    if (radar ? crc8(buf,FRAME-1)==buf[FRAME-1] : valid(buf)) return true;
    for (size_t i=1; i<len; i++) {
        if (buf[i]==first && (i+1==len || buf[i+1]==second)) {
            *used=len-i;
            memmove(buf,buf+i,*used);
            break;
        }
    }
    return false;
}

typedef struct { bool active; uint32_t last; int64_t expires; } Lease;
static inline bool admit(Lease *s, const TimedControl *in, int64_t now) {
    const uint8_t *b=in->frame.b;
    if (!valid(b) || b[2]!=CMD || now-in->when>100000) return false;
    uint32_t seq;
    memcpy(&seq,b+3,4); // ESP32-S3 is little-endian
    const bool stop=!b[7] && !b[8];
    if (!stop && (!s->active || now>=s->expires || (int32_t)(seq-s->last)<=0))
        return false;
    s->active=true;
    s->last=seq;
    s->expires=in->when+300000;
    return true;
}
