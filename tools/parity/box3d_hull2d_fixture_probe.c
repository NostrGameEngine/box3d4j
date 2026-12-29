// Generate with Box3D f36d061ba26998c87cb7dc593a4065aaa03fb7eb.
// Compile with -ffp-contract=off and link the corresponding native library.
#include "box3d/collision.h"
#include "box3d/constants.h"
#include <stdint.h>
#include <stdio.h>

static uint32_t state = 0x1234abcd;
static uint32_t random32(void) {
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}
static void write32(uint32_t value) {
    uint8_t bytes[4] = {(uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16), (uint8_t)(value >> 24)};
    fwrite(bytes, 1, 4, stdout);
}
static void writePoint(b3Point2D point) {
    union { float value; uint32_t bits; } x = {point.p.x}, y = {point.p.y}, separation = {point.separation};
    write32(x.bits); write32(y.bits); write32(separation.bits); write32((uint32_t)point.originalIndex);
}
int main(void) {
    b3SetLengthUnitsPerMeter(1.0f);
    write32(128);
    for (int sample = 0; sample < 128; sample++) {
        int count = sample % 65;
        int target = 3 + sample % 10;
        b3Point2D points[65] = {0}, hull[130] = {0};
        write32((uint32_t)count); write32((uint32_t)target);
        for (int i = 0; i < count; i++) {
            float x = (float)((int)(random32() & 0xffff) - 32768) * (1.0f / 1024.0f);
            float y = (float)((int)(random32() & 0xffff) - 32768) * (1.0f / 1024.0f);
            if (sample % 7 == 0) y = 0;
            if (sample % 11 == 0) x = y = 0;
            if (i > 0 && i % 5 == 0) {
                x = points[i-1].p.x;
                y = points[i-1].p.y + .1f * B3_LINEAR_SLOP;
            }
            points[i] = (b3Point2D){{x,y}, -(float)i * (1.0f / 128.0f), i};
            writePoint(points[i]);
        }
        int hullCount = b3Hull2D(points,count,hull);
        write32((uint32_t)hullCount);
        for(int i = 0; i < hullCount; i++) writePoint(hull[i]);
        int simplified = b3SimplifyHull2D(hull,hullCount,target);
        write32((uint32_t)simplified);
        for(int i = 0; i < simplified; i++) writePoint(hull[i]);
    }
    return ferror(stdout) ? 1 : 0;
}
