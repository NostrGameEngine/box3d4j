// Generate against f36d061 with scalar C, -DNDEBUG and -ffp-contract=off.
#include "box3d/box3d.h"
#include "manifold.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void axis(b3SeparatingAxis a){wv(a.normal);wf(a.separation);w32((uint32_t)a.indexA);w32((uint32_t)a.indexB);w32((uint32_t)a.type);}
static uint32_t state=0x836fd91a;
static uint32_t random32(void){state^=state<<13;state^=state>>17;state^=state<<5;return state;}
static float randomFloat(void){return(float)((int)(random32()&65535)-32768)*(1.f/8192.f);}
int main(void){
 const int count=12;const b3HullData* hulls[12]={0};b3BoxHull boxes[4];b3HullData* allocated[8]={0};w32(count);
 for(int i=0;i<count;i++){
  if(i<4){boxes[i]=b3MakeOffsetBoxHull(.25f+.125f*(float)i,.5f+.25f*(float)i,.75f+.125f*(float)i,(b3Vec3){.125f*(float)i,-.25f,.5f});hulls[i]=&boxes[i].base;}
  else{b3Vec3 points[80];int n=12+8*(i-4);for(int j=0;j<n;j++)points[j]=(b3Vec3){randomFloat(),randomFloat(),randomFloat()};allocated[i-4]=b3CreateHull(points,n,48);hulls[i]=allocated[i-4];if(hulls[i]==NULL)return 2;}
  w32((uint32_t)hulls[i]->byteCount);fwrite(hulls[i],1,(size_t)hulls[i]->byteCount,stdout);
 }
 w32(1024);
 for(int sample=0;sample<1024;sample++){
  int a=sample%count,b=(sample*7+3)%count;b3Transform xf={.p={randomFloat(),randomFloat(),randomFloat()},.q=b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){randomFloat(),randomFloat(),randomFloat()}),randomFloat())};
  if(sample%8==0)xf.q=b3Quat_identity;if(sample%13==0)xf.p=b3Vec3_zero;
  w32((uint32_t)a);w32((uint32_t)b);wv(xf.p);wv(xf.q.v);wf(xf.q.s);
  for(int early=0;early<2;early++){b3AxisQuery query=b3ComputeSeparatingAxisAtWidth(hulls[a],hulls[b],xf,early!=0,4);axis(query.faceA);axis(query.faceB);axis(query.edge);w32((uint32_t)query.separatedFeature);}
 }
 for(int i=0;i<8;i++)b3DestroyHull(allocated[i]);return ferror(stdout)?1:0;
}
