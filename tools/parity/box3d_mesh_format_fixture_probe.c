// Generate against Box3D 804557e with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static void write32(uint32_t v) {
    uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};
    fwrite(b,1,4,stdout);
}
int main(void) {
    write32(32);
    for(int i=0;i<32;i++) {
        b3MeshData* mesh;
        int diagnostics[2]={-1,123};
        if(i<4) mesh=b3CreateGridMesh(2+i,3,.5f,3,true);
        else if(i<8) mesh=b3CreateWaveMesh(2+i,3,.5f,.25f,.125f*(i-3),.25f);
        else if(i<12) mesh=b3CreateTorusMesh(4+i%3,5,2.f,.5f);
        else if(i==12) mesh=b3CreateBoxMesh((b3Vec3){.5f,-1.f,2.f},(b3Vec3){1.f,2.f,3.f},true);
        else if(i==13) mesh=b3CreateHollowBoxMesh((b3Vec3){.5f,-1.f,2.f},(b3Vec3){1.f,2.f,3.f});
        else if(i<16) mesh=b3CreatePlatformMesh((b3Vec3){.5f,-1.f,2.f},2.f,1.f,3.f);
        else {
            b3Vec3 vertices[]={{0,0,0},{1,0,0},{0,0,1},{1,0,1},{.0001f,0,0},{2,0,0},{3,0,0}};
            int indices[]={0,2,1,1,2,3,4,2,1,0,1,5,1,5,6,0,0,1};
            uint8_t materials[]={0,255,2,3,4,5};
            size_t stride=(i%4==0)?0:(size_t)(12+4*(i%3));
            size_t recordSize=stride==0?12:stride;
            float alignedStorage[7*5]={0};
            uint8_t* storage=(uint8_t*)alignedStorage;
            for(int j=0;j<7;j++)memcpy(storage+j*recordSize,vertices+j,sizeof(b3Vec3));
            b3MeshDef def={.vertices=(b3Vec3*)storage,.stride=stride,.indices=indices,.materialIndices=materials,
                .vertexCount=7,.triangleCount=6,.weldTolerance=.001f,.weldVertices=(i&4)!=0,
                .useMedianSplit=(i&2)!=0,.identifyEdges=(i&8)!=0,.clockWiseWinding=(i&1)!=0};
            mesh=b3CreateMesh(&def,diagnostics,1);
        }
        if(mesh==NULL)return 2;
        write32((uint32_t)i);write32((uint32_t)diagnostics[0]);write32((uint32_t)diagnostics[1]);
        write32((uint32_t)mesh->byteCount);fwrite(mesh,1,(size_t)mesh->byteCount,stdout);
        b3DestroyMesh(mesh);
    }
    return ferror(stdout)?1:0;
}
