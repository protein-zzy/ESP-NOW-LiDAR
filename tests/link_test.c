#include "../main/link.h"
#define CHECK(expr) do { if (!(expr)) return __LINE__; } while(0)
int main(void) {
    CHECK(crc16((const uint8_t*)"123456789",9)==0x29b1);
    TimedControl c={.frame={{'L','C',CMD,255,255,255,255,0,0,0}},.when=10};
    Lease lease={0};
    seal(&c.frame,CMD);
    CHECK(valid(c.frame.b));
    CHECK(admit(&lease,&c,10));
    memset(c.frame.b+3,0,4);
    c.frame.b[7]=25;
    seal(&c.frame,CMD);
    CHECK(admit(&lease,&c,20));
    CHECK(!admit(&lease,&c,30)); // duplicate
    c.frame.b[3]=1;
    seal(&c.frame,CMD);
    CHECK(!admit(&lease,&c,100011)); // stale in queue
    c.when=310000;
    CHECK(!admit(&lease,&c,310001)); // expired, need STOP
    c.frame.b[7]=0;
    seal(&c.frame,CMD);
    CHECK(admit(&lease,&c,310002));
    c.frame.b[7]=101;
    seal(&c.frame,CMD);
    CHECK(!valid(c.frame.b));
    c.frame.b[7]=0;
    seal(&c.frame,STM_REPLY);
    uint8_t buf[47]={0};
    size_t used=0;
    CHECK(!feed(buf,&used,'L',false));
    for (int i=0;i<12;i++)
        CHECK(feed(buf,&used,c.frame.b[i],false)==(i==11));
    c.frame.b[7]^=1;
    CHECK(!valid(c.frame.b));
    uint8_t radar[47]={0x54,0x2c};
    radar[46]=crc8(radar,46);
    for (int i=0;i<47;i++)
        CHECK(feed(buf,&used,radar[i],true)==(i==46));
    return 0;
}
