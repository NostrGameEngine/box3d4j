// Generate against Box3D 804557e with -DNDEBUG and -ffp-contract=off.
#include "box3d/math_functions.h"
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
static void write32(uint32_t v) {
    uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};
    fwrite(b,1,4,stdout);
}
static void writeFloat(float v) {union {float f;uint32_t u;} x={v};write32(x.u);}
static void writeVec(b3Vec3 v) {writeFloat(v.x);writeFloat(v.y);writeFloat(v.z);}
static void sample(b3Vec3 value) {
    float length=-1;
    b3Vec3 unit=b3GetLengthAndNormalize(&length,value);
    writeVec(value);writeFloat(length);writeVec(unit);
}
int main(void) {
    write32(1140);
    for(int e=-149;e<=127;e++)for(int variant=0;variant<4;variant++) {
        float x=ldexpf(.75f,e),y=ldexpf(.25f,e),z=ldexpf(.5f,e);
        sample((b3Vec3){(variant&1)?-x:x,y,(variant&2)?z:-z});
    }
    union {float f;uint32_t u;} threshold={sqrtf(1000.f*FLT_MIN)};
    for(int i=-16;i<16;i++) {
        union {float f;uint32_t u;} near={.u=threshold.u+(uint32_t)i};
        sample((b3Vec3){near.f,0,0});
    }
    return ferror(stdout)?1:0;
}
