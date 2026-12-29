// Generate against Box3D 804557e with scalar C, -DNDEBUG and -ffp-contract=off.
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include <stdint.h>
#include <stdio.h>
static void write32(uint32_t v) {
    uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};
    fwrite(b,1,4,stdout);
}
static void writeFloat(float v) {union {float f;uint32_t u;} x={v};write32(x.u);}
static void writeVec(b3Vec3 v) {writeFloat(v.x);writeFloat(v.y);writeFloat(v.z);}
static void writeCache(const b3SimplexCache* cache) {
    writeFloat(cache->metric);write32(cache->count);
    for(int j=0;j<4;j++) {write32(cache->indexA[j]);write32(cache->indexB[j]);}
}
int main(void) {
    write32(128);
    for(int i=0;i<128;i++) {
        b3BoxHull a=b3MakeBoxHull(1,.75f,1.25f),b=b3MakeBoxHull(.5f,.5f,.5f);
        b3Vec3 segment[]={{.125f,-.5f,0},{.125f,.5f,0},{0,.25f,.25f}};
        b3DistanceInput input={0};
        input.proxyA=(b3ShapeProxy){b3GetHullPoints(&a.base),8,(i&8)? .1f:0};
        input.proxyB=(b3ShapeProxy){(i%4==3)?b3GetHullPoints(&b.base):segment,(i%4==3)?8:1+i%4,(i&4)?.125f:0};
        float offsets[]={0,.001f,.25f,1,1.5f,3,-.5f,-.999f};
        input.transform=(b3Transform){{offsets[i%8],.125f*(i%3),0},
            b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){1,2,3}),.125f*(i%11))};
        input.useRadii=(i&1)!=0;
        b3SimplexCache cache={0};
        if(i&32) {
            input.transform.p.x+=2;
            b3ShapeDistance(&input,&cache,NULL,0);
            input.transform.p.x-=2;
        }
        write32((uint32_t)i);
        write32(input.proxyA.count);writeFloat(input.proxyA.radius);
        for(int j=0;j<input.proxyA.count;j++)writeVec(input.proxyA.points[j]);
        write32(input.proxyB.count);writeFloat(input.proxyB.radius);
        for(int j=0;j<input.proxyB.count;j++)writeVec(input.proxyB.points[j]);
        writeVec(input.transform.p);writeVec(input.transform.q.v);writeFloat(input.transform.q.s);
        write32(input.useRadii?1:0);writeCache(&cache);write32((i&16)?40:0);
        b3Simplex simplexes[40];
        b3DistanceOutput output=b3ShapeDistance(&input,&cache,(i&16)?simplexes:NULL,(i&16)?40:0);
        writeVec(output.pointA);writeVec(output.pointB);writeVec(output.normal);writeFloat(output.distance);
        write32(output.iterations);write32(output.simplexCount);writeCache(&cache);
    }
    return ferror(stdout)?1:0;
}
