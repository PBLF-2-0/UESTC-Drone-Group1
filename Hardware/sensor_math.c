#include "gy86.h"
uint8_t ms5611_crc4(const uint16_t prom[8])
{
    uint16_t remainder=0;
    for (unsigned byte=0; byte<16; ++byte) {
        uint16_t word=prom[byte/2];
        if (byte/2==7) word &= 0xff00u;
        remainder ^= (byte & 1u) ? word & 0xffu : word >> 8;
        for (unsigned bit=0; bit<8; ++bit)
            remainder = (uint16_t)((remainder & 0x8000u) ?
                         ((uint32_t)remainder << 1) ^ 0x3000u : (uint32_t)remainder << 1);
    }
    return (uint8_t)((remainder >> 12) & 15u);
}
bool ms5611_compensate(const uint16_t c[8], uint32_t d1, uint32_t d2,
                      int32_t *temperature, int32_t *pressure)
{
    if (!temperature || !pressure || !d1 || !d2 || d1>=0xffffffu || d2>=0xffffffu)
        return false;
    /* 先转换为有符号64位再减，避免原实现 d2 无符号下溢。 */
    int64_t dt=(int64_t)d2-(int64_t)c[5]*256;
    int64_t temp=2000+((dt*c[6]) >> 23);
    int64_t off=(int64_t)c[2]*65536+((dt*c[4]) >> 7);
    int64_t sens=(int64_t)c[1]*32768+((dt*c[3]) >> 8);
    if (temp<2000) {
        int64_t square=(temp-2000)*(temp-2000);
        int64_t off2=5*square/2, sens2=5*square/4;
        if (temp < -1500) {
            square=(temp+1500)*(temp+1500);
            off2+=7*square; sens2+=11*square/2;
        }
        temp-=(dt*dt) >> 31;
        off-=off2; sens-=sens2;
    }
    int64_t pa=(((int64_t)d1*sens >> 21)-off) >> 15;
    if (temp < -4000 || temp>8500 || pa<1000 || pa>120000) return false;
    *temperature=(int32_t)temp; *pressure=(int32_t)pa;
    return true;
}
