// Generate against Box3D f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include <stdint.h>
#include <stdio.h>

static void write32(uint32_t value) {
    uint8_t bytes[4] = {(uint8_t)value,(uint8_t)(value>>8),(uint8_t)(value>>16),(uint8_t)(value>>24)};
    fwrite(bytes,1,4,stdout);
}
static void writeFloat(float value) {
    union {float value;uint32_t bits;} bits = {value};
    write32(bits.bits);
}
static uint32_t state=0x32f5a7bc;
static uint32_t random32(void) {
    state^=state<<13;state^=state>>17;state^=state<<5;return state;
}
int main(void) {
    write32(20);
    for(int i=0;i<20;i++) {
        int kind=i<8?0:i<12?1:i<16?2:3;
        float params[64]={0};
        int paramCount=3;
        params[0]=.25f*(float)(i+1);params[1]=.5f+.125f*(float)i;params[2]=1.5f;
        b3HullData* allocated=NULL;
        b3BoxHull box;
        const b3HullData* hull;
        if(kind==0) {
            box=b3MakeBoxHull(params[0],params[1],params[2]);hull=&box.base;
        } else if(kind==1||kind==2) {
            b3Transform transform={.p={.125f*(float)i,-.25f*(float)i,.5f},
                .q=b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){1,2,-.5f}),.125f*(float)i)};
            params[3]=transform.p.x;params[4]=transform.p.y;params[5]=transform.p.z;
            params[6]=transform.q.v.x;params[7]=transform.q.v.y;params[8]=transform.q.v.z;params[9]=transform.q.s;
            paramCount=10;
            if(kind==1) {
                box=b3MakeTransformedBoxHull(params[0],params[1],params[2],transform);hull=&box.base;
            } else {
                b3Vec3 scale={.8f+.05f*(float)i,1.25f,.75f};
                if(i&1)scale.x=-scale.x;if(i&2)scale.y=-scale.y;if(i&4)scale.z=-scale.z;
                params[10]=scale.x;params[11]=scale.y;params[12]=scale.z;paramCount=13;
                box=b3MakeBoxHull(params[0],params[1],params[2]);
                allocated=b3CloneAndTransformHull(&box.base,transform,scale);hull=allocated;
            }
        } else {
            int count=i;
            b3Vec3 points[20];paramCount=3*count;
            for(int j=0;j<count;j++) {
                float x=(float)((int)(random32()&255)-128)*(1.f/16.f);
                float y=(float)((int)(random32()&255)-128)*(1.f/16.f);
                float z=(float)((int)(random32()&255)-128)*(1.f/16.f);
                points[j]=(b3Vec3){x,y,z};params[3*j]=x;params[3*j+1]=y;params[3*j+2]=z;
            }
            allocated=b3CreateHull(points,count,count);hull=allocated;
        }
        if(hull==NULL)return 2;
        write32((uint32_t)kind);write32((uint32_t)paramCount);
        for(int j=0;j<paramCount;j++)writeFloat(params[j]);
        write32((uint32_t)hull->byteCount);
        fwrite(hull,1,(size_t)hull->byteCount,stdout);
        if(allocated!=NULL)b3DestroyHull(allocated);
    }
    return ferror(stdout)?1:0;
}
