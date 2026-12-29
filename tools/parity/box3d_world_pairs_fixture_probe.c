// Generate against 804557e with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "broad_phase.h"
#include "contact.h"
#include "dynamic_tree.h"
#include "physics_world.h"
#include "pairs_probe.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static uint32_t seed=0xf1e234bc;
static uint32_t rng(void){seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;return seed;}
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void w64(uint64_t v){w32((uint32_t)v);w32((uint32_t)(v>>32));}
static void wf(float v){union{float f;uint32_t u;} x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static int callbackPairs[100000][2],callbackCount;
static bool filter(b3ShapeId a,b3ShapeId b,void* context){(void)context;callbackPairs[callbackCount][0]=a.index1;callbackPairs[callbackCount++][1]=b.index1;return(a.index1+b.index1)%5!=0;}
static void dumpState(b3World* world){
  w32((uint32_t)callbackCount);for(int i=0;i<callbackCount;i++){w32((uint32_t)callbackPairs[i][0]);w32((uint32_t)callbackPairs[i][1]);}
  int contacts=0;for(int i=0;i<world->contacts.count;i++)if(world->contacts.data[i].contactId!=-1)contacts++;w32((uint32_t)contacts);
  for(int i=0;i<world->contacts.count;i++){b3Contact* c=world->contacts.data+i;if(c->contactId==-1)continue;w32((uint32_t)c->shapeIdA);w32((uint32_t)c->shapeIdB);w32((uint32_t)c->childIndex);}
}
int main(void){
 w32(32);
 for(int sample=0;sample<32;sample++){
  b3WorldDef wd=b3DefaultWorldDef();b3WorldId id=b3CreateWorld(&wd);b3World_SetCustomFilterCallback(id,filter,NULL);b3BodyId bodies[128];
  int count=32+16*(sample%4);w32((uint32_t)sample);w32((uint32_t)count);b3CompoundData* compound=NULL;
  for(int i=0;i<count;i++){
   b3BodyDef bd=b3DefaultBodyDef();bd.type=i==0?b3_staticBody:(b3BodyType)(rng()%3);
   float spread=sample%7==0?2.f:.25f;bd.position=(b3Pos){spread*(float)((int)(rng()%17)-8),spread*(float)((int)(rng()%9)-4),spread*(float)((int)(rng()%9)-4)};
   bodies[i]=b3CreateBody(id,&bd);int shapes=i%7==0?2:1;w32((uint32_t)bd.type);wv((b3Vec3){bd.position.x,bd.position.y,bd.position.z});w32((uint32_t)shapes);
   for(int j=0;j<shapes;j++){
    b3ShapeDef sd=b3DefaultShapeDef();sd.filter.categoryBits=1ull<<(rng()%8);sd.filter.maskBits=rng()%256;sd.filter.groupIndex=i%11==0?1:i%13==0?-1:0;
    sd.isSensor=(i+j)%13==0;sd.enableCustomFiltering=(i+j)%3==0;int kind=i==0&&j==0&&(sample&1)?1:0;if(kind)sd.isSensor=false;
    w32((uint32_t)kind);w64(sd.filter.categoryBits);w64(sd.filter.maskBits);w32((uint32_t)sd.filter.groupIndex);w32(sd.isSensor?1:0);w32(sd.enableCustomFiltering?1:0);
    if(kind){
     b3CompoundSphereDef spheres[3]={0};for(int k=0;k<3;k++){spheres[k].sphere=(b3Sphere){{1.25f*(float)(k-1),0,0},.75f};spheres[k].material=b3DefaultSurfaceMaterial();}
     b3CompoundDef cd={.spheres=spheres,.sphereCount=3};compound=b3CreateCompound(&cd);w32((uint32_t)compound->byteCount);fwrite(compound,1,(size_t)compound->byteCount,stdout);b3CreateBakedCompoundShape(bodies[i],&sd,compound);
    }else{
     b3Sphere sphere={{.25f*(float)j,0,0},.125f*(float)(1+rng()%8)};wv(sphere.center);wf(sphere.radius);b3CreateSphereShape(bodies[i],&sd,&sphere);
    }
   }
  }
  int joints=sample%3==0?2:0;w32((uint32_t)joints);for(int i=0;i<joints;i++){int a=1+2*i,b=2+3*i;w32((uint32_t)a);w32((uint32_t)b);b3FilterJointDef jd=b3DefaultFilterJointDef();jd.base.bodyIdA=bodies[a];jd.base.bodyIdB=bodies[b];b3CreateFilterJoint(id,&jd);}
  callbackCount=0;b3World* world=b3GetWorldFromId(id);UpdatePairs(world);
  dumpState(world);
  for(int type=0;type<3;type++){
   b3DynamicTree* tree=world->broadPhase.trees+type;
   for(int proxy=0;proxy<tree->proxyCapacity;proxy++)if(tree->proxies[proxy].node!=-1)b3DynamicTree_MarkProxyMovedSerial(tree,proxy);
  }
  callbackCount=0;UpdatePairs(world);dumpState(world);
  b3DestroyWorld(id);if(compound)b3DestroyCompound(compound);
 }
 return ferror(stdout)?1:0;
}
