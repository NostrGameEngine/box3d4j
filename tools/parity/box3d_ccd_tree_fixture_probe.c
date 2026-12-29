// Generate against 804557e with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "physics_world.h"
#include "body.h"
#include "shape.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void wq(b3Quat q){wv(q.v);wf(q.s);}
static void wb(b3AABB b){wv(b.lowerBound);wv(b.upperBound);}
static void wp(b3Pos p){wv((b3Vec3){p.x,p.y,p.z});}
static int calls[8192][3],count,phase;
static bool filter(b3ShapeId a,b3ShapeId b,void*ctx){(void)ctx;calls[count][0]=phase;calls[count][1]=a.index1;calls[count++][2]=b.index1;return (a.index1%7)!=0;}
static bool pre(b3ShapeId a,b3ShapeId b,b3Pos p,b3Vec3 n,void*ctx){(void)p;(void)n;(void)ctx;calls[count][0]=2;calls[count][1]=a.index1;calls[count++][2]=b.index1;return (a.index1%11)!=0;}
int main(void){w32(48);for(int sample=0;sample<48;sample++){
 b3WorldDef wd=b3DefaultWorldDef();wd.gravity=(b3Vec3){1,-10,-2};wd.enableSleep=false;b3WorldId world=b3CreateWorld(&wd);b3World_SetCustomFilterCallback(world,filter,NULL);b3World_SetPreSolveCallback(world,pre,NULL);
 b3ShapeDef sd=b3DefaultShapeDef();sd.enableCustomFiltering=true;sd.enablePreSolveEvents=true;sd.enableSensorEvents=true;
 // Dense tree with leaf order different from shape allocation order, sensors and filtered shapes.
 for(int i=0;i<24;i++){
  b3BodyDef d=b3DefaultBodyDef();d.position=(b3Pos){((i*13)%17-8)*.375f,(i%4)*.125f,((i*7)%11-5)*.25f};
  if(sample&1){d.type=(i%3==0)?b3_kinematicBody:(i%3==1)?b3_dynamicBody:b3_staticBody;d.linearVelocity=(b3Vec3){(i%3-1)*3.f,0,0};}
  b3BodyId b=b3CreateBody(world,&d);sd.isSensor=i%5==0;
  if(i%3==0){b3Sphere s={{0,0,0},.375f};b3CreateSphereShape(b,&sd,&s);}
  else if(i%3==1){b3Capsule s={{-.25f,0,0},{.25f,0,0},.25f};b3CreateCapsuleShape(b,&sd,&s);}
  else{b3BoxHull h=b3MakeBoxHull(.5f,.125f,.5f);b3CreateHullShape(b,&sd,&h.base);}
 }
 sd.isSensor=false;
 b3BodyDef groundDef=b3DefaultBodyDef();b3BodyId ground=b3CreateBody(world,&groundDef);
 b3MeshData*mesh=b3CreateGridMesh(8,8,.75f,1,true);b3HeightFieldData*height=b3CreateWave(8,8,(b3Vec3){.75f,.15f,.75f},1.f,2.f,1.f);
 b3CompoundData*compound=NULL;
 if(sample%4==0){b3BoxHull h=b3MakeBoxHull(4,.1f,4);b3CreateHullShape(ground,&sd,&h.base);}
 else if(sample%4==1)b3CreateMeshShape(ground,&sd,mesh,(b3Vec3){1,1,1});
 else if(sample%4==2)b3CreateHeightFieldShape(ground,&sd,height);
 else{b3CompoundMeshDef md={0};md.meshData=mesh;md.scale=(b3Vec3){1,1,1};md.transform=b3Transform_identity;b3SurfaceMaterial mat=b3DefaultSurfaceMaterial();md.materials=&mat;md.materialCount=1;
 b3CompoundSphereDef sp={0};sp.sphere=(b3Sphere){{0,0,0},.5f};sp.material=b3DefaultSurfaceMaterial();
 b3CompoundDef cd={0};cd.meshes=&md;cd.meshCount=1;cd.spheres=&sp;cd.sphereCount=1;compound=b3CreateCompound(&cd);b3CreateBakedCompoundShape(ground,&sd,compound);}
 b3BodyId fast[2];
 for(int k=0;k<2;k++){
 b3BodyDef d=b3DefaultBodyDef();d.type=b3_dynamicBody;d.isBullet=(sample&2)!=0;d.position=(b3Pos){-.5f+k,3.f+.25f*k,0};d.linearVelocity=(b3Vec3){2.f-k,-90.f,-.5f};d.angularVelocity=(b3Vec3){.25f,.5f,.75f};d.allowFastRotation=true;d.safetyFactor=sample%6==0?100.f:.5f;fast[k]=b3CreateBody(world,&d);
 if(sample%3==0){b3Sphere s={{-.25f,0,.125f},.2f};b3CreateSphereShape(fast[k],&sd,&s);}
 else if(sample%3==1){b3Capsule s={{-.25f,-.25f,.125f},{-.25f,.25f,.125f},.2f};b3CreateCapsuleShape(fast[k],&sd,&s);}
 else{b3BoxHull h=b3MakeOffsetBoxHull(.25f,.2f,.3f,(b3Vec3){-.25f,0,.125f});b3CreateHullShape(fast[k],&sd,&h.base);}
 }
 w32(sample);if(sample%4==1){w32(mesh->byteCount);fwrite(mesh,1,mesh->byteCount,stdout);}else if(sample%4==2){w32(height->byteCount);fwrite(height,1,height->byteCount,stdout);}else if(sample%4==3){w32(compound->byteCount);fwrite(compound,1,compound->byteCount,stdout);}else w32(0);
 for(int frame=0;frame<6;frame++){
 count=0;phase=frame;b3World_Step(world,1.f/20.f,(sample&4)?4:1);b3World*w=b3GetWorldFromId(world);
 w32(w->bodies.count);for(int i=0;i<w->bodies.count;i++){b3Body*b=w->bodies.data+i;b3BodySim*s=b3GetBodySim(w,b);wp(s->transform.p);wq(s->transform.q);wv(b3Body_GetLinearVelocity((b3BodyId){i+1,world.index1-1,b->generation}));wv(b3Body_GetAngularVelocity((b3BodyId){i+1,world.index1-1,b->generation}));}
 w32(w->shapes.count);for(int i=0;i<w->shapes.count;i++){wb(w->shapes.data[i].aabb);wb(w->fatAABBs.data[i]);}
 b3Counters counters=b3World_GetCounters(world);w32(counters.distanceIterations);w32(counters.pushBackIterations);w32(counters.rootIterations);
 w32(count);for(int i=0;i<count;i++){w32(calls[i][0]);w32(calls[i][1]);w32(calls[i][2]);}
 b3SensorEvents e=b3World_GetSensorEvents(world);w32(e.beginCount);for(int i=0;i<e.beginCount;i++){w32(e.beginEvents[i].sensorShapeId.index1);w32(e.beginEvents[i].visitorShapeId.index1);}w32(e.endCount);for(int i=0;i<e.endCount;i++){w32(e.endEvents[i].sensorShapeId.index1);w32(e.endEvents[i].visitorShapeId.index1);}
 }
 b3DestroyWorld(world);if(compound)b3DestroyCompound(compound);b3DestroyMesh(mesh);b3DestroyHeightField(height);
 }return ferror(stdout)?1:0;}
