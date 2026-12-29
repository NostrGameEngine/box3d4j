// Generate against Box3D f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include <stdint.h>
#include <stdio.h>
static void write32(uint32_t v) {
    uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};
    fwrite(b,1,4,stdout);
}
static void writeFloat(float v) {union {float value;uint32_t bits;} b={v};write32(b.bits);}
int main(void) {
    write32(20);
    for(int i=0;i<20;i++) {
        int kind=i<8?0:i<16?1:2;
        int rows=2+i%7,columns=3+(3*i)%8;
        b3Vec3 scale={.5f+.125f*(float)i,.75f,1.25f};
        float params[256]={(float)rows,(float)columns,scale.x,scale.y,scale.z,(i&2)?1.f:0.f};
        int paramCount=6;
        b3HeightFieldData* field;
        if(kind==0) field=b3CreateGrid(rows,columns,scale,(i&2)!=0);
        else if(kind==1) {
            params[6]=.25f*(float)i;params[7]=.125f*(float)i;paramCount=8;
            field=b3CreateWave(rows,columns,scale,params[6],params[7],(i&2)!=0);
        } else {
            int heightCount=rows*columns,cellCount=(rows-1)*(columns-1);
            float heights[100];uint8_t materials[100];
            params[5]=(i&1)?1.f:0.f;params[6]=-2.f;params[7]=2.f;
            for(int j=0;j<heightCount;j++) {heights[j]=(float)((3*j+i)%17-8)*.25f;params[8+j]=heights[j];}
            for(int j=0;j<cellCount;j++) {
                materials[j]=(j%4==0)?B3_HEIGHT_FIELD_HOLE:(uint8_t)(j%8);
                params[8+heightCount+j]=(float)materials[j];
            }
            paramCount=8+heightCount+cellCount;
            b3HeightFieldDef def={.heights=heights,.materialIndices=materials,.scale=scale,.countX=columns,.countZ=rows,
                .globalMinimumHeight=-2.f,.globalMaximumHeight=2.f,.clockwiseWinding=(i&1)!=0};
            field=b3CreateHeightField(&def);
        }
        if(field==NULL)return 2;
        write32((uint32_t)kind);write32((uint32_t)paramCount);
        for(int j=0;j<paramCount;j++)writeFloat(params[j]);
        write32((uint32_t)field->byteCount);fwrite(field,1,(size_t)field->byteCount,stdout);
        b3DestroyHeightField(field);
    }
    return ferror(stdout)?1:0;
}
