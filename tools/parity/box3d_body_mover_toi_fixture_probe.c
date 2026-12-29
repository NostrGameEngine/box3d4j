// Compile with 804557e's include and test directories, scalar C, -ffp-contract=off.
// The output path is argv[1]. Captures every input/output of its eleven mover TOI subtests.
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include <stdint.h>
#include <stdio.h>
static FILE* fixture;
static uint32_t caseCount,group;
static void write32(uint32_t v) {
    uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};
    fwrite(b,1,4,fixture);
}
static void write64(uint64_t v) {write32((uint32_t)v);write32((uint32_t)(v>>32));}
static void writeFloat(float v) {union {float f;uint32_t u;} x={v};write32(x.u);}
static void writeVec(b3Vec3 v) {writeFloat(v.x);writeFloat(v.y);writeFloat(v.z);}
static void writePos(b3Pos v) {writeFloat((float)v.x);writeFloat((float)v.y);writeFloat((float)v.z);}
static void writeTransform(b3WorldTransform t) {writePos(t.p);writeVec(t.q.v);writeFloat(t.q.s);}
static b3BodyTOIResult capture(b3BodyId body,b3Pos origin,const b3Capsule* mover,b3Vec3 translation,
    b3QueryFilter filter,b3WorldTransform first,b3WorldTransform second) {
    b3BodyTOIResult output=b3Body_TimeOfImpactMover(body,origin,mover,translation,filter,first,second);
    write32(group);
    b3ShapeId shapes[16];int count=b3Body_GetShapes(body,shapes,16),hit=-1;
    write32((uint32_t)count);
    for(int i=0;i<count;i++) {
        b3ShapeType type=b3Shape_GetType(shapes[i]);write32((uint32_t)type);
        if(type==b3_hullShape) {
            const b3HullData* hull=b3Shape_GetHull(shapes[i]);
            writeVec(b3AABB_Center(hull->aabb));writeVec(b3AABB_Extents(hull->aabb));writeFloat(0);
        } else if(type==b3_sphereShape) {
            b3Sphere sphere=b3Shape_GetSphere(shapes[i]);writeVec(sphere.center);writeFloat(sphere.radius);
            writeFloat(0);writeFloat(0);writeFloat(0);
        } else return (b3BodyTOIResult){0};
        if(output.shapeId.index1==shapes[i].index1)hit=i;
    }
    writePos(origin);writeVec(mover->center1);writeVec(mover->center2);writeFloat(mover->radius);
    writeVec(translation);write64(filter.categoryBits);write64(filter.maskBits);
    writeTransform(first);writeTransform(second);
    writeFloat(output.fraction);writePos(output.point);writeVec(output.normal);write32((uint32_t)hit);
    caseCount++;
    return output;
}
#define b3Body_TimeOfImpactMover capture
#include "test_body_query.c"
#undef b3Body_TimeOfImpactMover
int main(int argc,char** argv) {
    if(argc!=2)return 2;
    fixture=fopen(argv[1],"wb");if(fixture==NULL)return 3;
    write32(0);
    int (*tests[])(void)={MoverTOIHitsBox,MoverTOISeparated,MoverTOIOverlapped,MoverTOIClosestShape,
        MoverTOIKeepsHitAfterMiss,MoverTOIMoverOffset,MoverTOIRotatingBody,MoverTOIFarFromOrigin,
        MoverTOIFilter,MoverTOIOverlapSkipsShape,MoverTOIMatchesSweep};
    for(group=0;group<11;group++)if(tests[group]()!=0)return 4;
    if(fseek(fixture,0,SEEK_SET)!=0)return 5;
    write32(caseCount);
    return fclose(fixture)==0?0:6;
}
