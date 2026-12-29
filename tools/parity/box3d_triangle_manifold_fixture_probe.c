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
static void manifold(b3LocalManifold m){
 wv(m.normal);wv(m.triangleNormal);w32((uint32_t)m.pointCount);w32((uint32_t)m.triangleIndex);w32((uint32_t)m.i1);w32((uint32_t)m.i2);w32((uint32_t)m.i3);wf(m.squaredDistance);w32((uint32_t)m.feature);w32((uint32_t)m.triangleFlags);
 for(int i=0;i<m.pointCount;i++){wv(m.points[i].point);wf(m.points[i].separation);w32(b3MakeFeatureId(m.points[i].pair));w32((uint32_t)m.points[i].triangleIndex);}
}
int main(void){
 const int count=12;const b3HullData* hulls[12]={0};b3BoxHull boxes[4];b3HullData* allocated[8]={0};w32(count);
 for(int i=0;i<count;i++){
  if(i<4){boxes[i]=b3MakeOffsetBoxHull(.25f+.125f*(float)i,.5f+.25f*(float)i,.75f+.125f*(float)i,(b3Vec3){.125f*(float)i,-.25f,.5f});hulls[i]=&boxes[i].base;}
  else{b3Vec3 points[80];int n=12+8*(i-4);for(int j=0;j<n;j++)points[j]=(b3Vec3){randomFloat(),randomFloat(),randomFloat()};allocated[i-4]=b3CreateHull(points,n,48);hulls[i]=allocated[i-4];if(hulls[i]==NULL)return 2;}
  w32((uint32_t)hulls[i]->byteCount);fwrite(hulls[i],1,(size_t)hulls[i]->byteCount,stdout);
 }
 w32(1024);
 for(int sample=0;sample<1024;sample++){
  int hull=sample%count,flags=sample%64,initial=sample%4==0?b3_invalidAxis:sample%4==1?b3_manualFaceAxisA:sample%4==2?b3_manualFaceAxisB:b3_manualEdgePairAxis;
  bool speculative=(sample&1)==0;
  b3Vec3 tri[3]={{-2,-2,randomFloat()},{3.f+randomFloat()*.125f,-2,randomFloat()*.125f},{-2,3.f+randomFloat()*.125f,randomFloat()*.125f}};
  b3Sphere sphere={{randomFloat(),randomFloat(),randomFloat()*.25f},.0625f+.0625f*(float)(sample%8)};
  b3Capsule capsule={{randomFloat()*.5f,randomFloat()*.5f,randomFloat()*.25f},{randomFloat()*.5f,randomFloat()*.5f,randomFloat()*.25f},.0625f+.0625f*(float)(sample%8)};
  if(sample%32<4){tri[0]=(b3Vec3){0,0,0};tri[1]=(b3Vec3){2,0,0};tri[2]=(b3Vec3){0,2,0};float tiny=1e-30f;capsule=(b3Capsule){{sample%32==1?tiny:0.f,.5f,.1f},{-tiny,.75f,.1f},.25f};if(sample%32==3)capsule=(b3Capsule){{0,.25f,0},{0,1.25f,0},.25f};}
  w32((uint32_t)hull);w32((uint32_t)flags);w32((uint32_t)initial);w32(speculative?1:0);wv(sphere.center);wf(sphere.radius);wv(capsule.center1);wv(capsule.center2);wf(capsule.radius);
  b3SimplexCache gjk={0};b3SATCache sat={0};sat.type=(uint8_t)initial;
  for(int pass=0;pass<4;pass++){
   if(pass>0)for(int i=0;i<3;i++){tri[i].x+=.0005f*(float)pass;tri[i].y-=.00025f*(float)pass;}
   for(int i=0;i<3;i++)wv(tri[i]);
   b3LocalManifoldPoint points[4]={0};b3LocalManifold m={.points=points};b3CollideTriangleAndSphere(&m,4,tri,&sphere);manifold(m);
   b3LocalManifoldPoint cp[4]={0};m=(b3LocalManifold){.points=cp};b3CollideTriangleAndCapsule(&m,4,tri,&capsule,&gjk);manifold(m);w32(gjk.count);for(int i=0;i<3;i++)w32(gjk.indexA[i]);for(int i=0;i<3;i++)w32(gjk.indexB[i]);
   b3LocalManifoldPoint hp[4]={0};m=(b3LocalManifold){.points=hp};b3CollideTriangleAndHull(&m,4,tri[0],tri[1],tri[2],flags,hulls[hull],&sat,speculative);manifold(m);wf(sat.separation);w32(sat.type);w32(sat.indexA);w32(sat.indexB);w32(sat.hit);
  }
 }

 for(int i=0;i<8;i++)b3DestroyHull(allocated[i]);return ferror(stdout)?1:0;
}
