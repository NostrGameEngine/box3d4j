// Generate against Box3D f36d061 with scalar C, -DNDEBUG and -ffp-contract=off.
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include <stdint.h>
#include <stdio.h>
static void write32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static b3SurfaceMaterial material(int id){
 b3SurfaceMaterial m={0};m.friction=.25f+.125f*(id%5);m.restitution=.125f*(id%3);m.rollingResistance=.0625f*(id%7);
 m.tangentVelocity=(b3Vec3){.25f*(id%3),0,-.125f*(id%5)};m.userMaterialId=0x0102030400000000ull+(uint64_t)(id%17);m.customColor=(b3HexColor)(id%11);return m;
}
int main(void){
 write32(24);
 for(int sample=0;sample<24;sample++){
  int kind=sample%6,nc=kind==0?sample%7+1:kind>=4?2:0,nh=kind==2?sample%5+1:kind>=4?3:0,nm=kind==3?1:kind==5?2:0,ns=kind==1?sample%7+1:kind>=4?3:0;
  b3CompoundCapsuleDef capsules[16]={0};b3CompoundHullDef hulls[16]={0};b3CompoundMeshDef meshes[2]={0};b3CompoundSphereDef spheres[16]={0};
  b3BoxHull h0=b3MakeBoxHull(1,.5f,.75f),h1=b3MakeBoxHull(.5f,1,.5f);
  int materialCount=sample==3?256:5+sample%9;
  b3Vec3 vertices[]={{0,0,0},{1,0,0},{0,0,1},{1,0,1}};int32_t indices[]={0,2,1,1,2,3};uint8_t map[]={0,(uint8_t)(materialCount-1)};
  b3MeshDef meshDef={.vertices=vertices,.vertexCount=4,.indices=indices,.triangleCount=2,.materialIndices=map,.identifyEdges=true};
  b3MeshData* mesh=b3CreateMesh(&meshDef,NULL,0);b3SurfaceMaterial materials[256];for(int j=0;j<materialCount;j++)materials[j]=material(j);
  for(int j=0;j<nc;j++)capsules[j]=(b3CompoundCapsuleDef){.capsule={{.75f*j,0,0},{.75f*j,1+.25f*(j%2),0},.2f},.material=material(j%3)};
  for(int j=0;j<nh;j++)hulls[j]=(b3CompoundHullDef){.hull=(j&1)?&h1.base:&h0.base,.transform={{.25f*j,0,.125f*sample},b3MakeQuatFromAxisAngle((b3Vec3){0,1,0},.125f*j)},.material=material(j%3)};
  for(int j=0;j<nm;j++)meshes[j]=(b3CompoundMeshDef){.meshData=mesh,.transform={{2.f*j,.5f,-1},b3MakeQuatFromAxisAngle((b3Vec3){0,0,1},.25f*j)},.scale=(j&1)?(b3Vec3){-1,1.5f,.5f}:(b3Vec3){1,1,1},.materials=materials,.materialCount=materialCount};
  for(int j=0;j<ns;j++)spheres[j]=(b3CompoundSphereDef){.sphere={{.5f*j,2+.125f*sample,1},.25f+.0625f*j},.material=material(j%3)};
  b3CompoundDef def={.capsules=capsules,.capsuleCount=nc,.hulls=hulls,.hullCount=nh,.meshes=meshes,.meshCount=nm,.spheres=spheres,.sphereCount=ns};
  b3CompoundData* compound=b3CreateCompound(&def);if(compound==NULL)return 2;
  write32(sample);write32(compound->byteCount);fwrite(compound,1,(size_t)compound->byteCount,stdout);
  b3DestroyCompound(compound);b3DestroyMesh(mesh);
 }
 return ferror(stdout)?1:0;
}
