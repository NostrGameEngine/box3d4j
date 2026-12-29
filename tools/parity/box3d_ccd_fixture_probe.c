// Generate against f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "physics_world.h"
#include "body.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;} x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void wq(b3Quat q){wv(q.v);wf(q.s);}
static int filterCount;static int filterCalls[32][2];
static bool filter(b3ShapeId a,b3ShapeId b,void* context){(void)context;if(filterCount>=32)return false;filterCalls[filterCount][0]=a.index1;filterCalls[filterCount][1]=b.index1;filterCount++;return false;}
int main(void){w32(192);for(int sample=0;sample<192;sample++){
 b3WorldDef wd=b3DefaultWorldDef();wd.gravity=(b3Vec3){1.f,-10.f,-2.f};wd.enableSleep=false;
 b3WorldId world=b3CreateWorld(&wd);b3BodyDef groundDef=b3DefaultBodyDef();b3BodyId ground=b3CreateBody(world,&groundDef);
 b3ShapeDef sd=b3DefaultShapeDef();b3BoxHull floor=b3MakeBoxHull(20.f,.1f,20.f);b3CreateHullShape(ground,&sd,&floor.base);
 b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){0,2.f+.125f*(float)(sample%4),0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.0625f*(float)(sample%8));bd.linearVelocity=(b3Vec3){.125f*(float)(sample%5),-80.f,.25f};bd.angularVelocity=(b3Vec3){.125f,.25f,.375f};bd.safetyFactor=(sample%4==0)?0.f:(sample%4==1)?.5f:(sample%4==2)?100.f:1.f;bd.isBullet=(sample&4)!=0;bd.allowFastRotation=true;bd.motionLocks.linearX=(sample&8)!=0;bd.motionLocks.linearZ=(sample&16)!=0;
 w32((uint32_t)sample);wv(wd.gravity);wv((b3Vec3){bd.position.x,bd.position.y,bd.position.z});wq(bd.rotation);wv(bd.linearVelocity);wv(bd.angularVelocity);wf(bd.safetyFactor);w32(bd.isBullet);w32(bd.motionLocks.linearX);w32(bd.motionLocks.linearZ);int kind=sample%3;w32((uint32_t)kind);
 b3BodyId body=b3CreateBody(world,&bd);
 if(kind==0){b3Sphere shape={{-.5f,0,.25f},.25f};b3CreateSphereShape(body,&sd,&shape);}
 else if(kind==1){b3Capsule shape={{-.5f,-.5f,.25f},{-.5f,.5f,.25f},.25f};b3CreateCapsuleShape(body,&sd,&shape);}
 else{b3BoxHull box=b3MakeOffsetBoxHull(.5f,.25f,.375f,(b3Vec3){-.5f,0,.25f});b3CreateHullShape(body,&sd,&box.base);}
 float dt=(sample&32)?1.f/30.f:1.f/20.f;int substeps=(sample&64)?4:1;wf(dt);w32((uint32_t)substeps);b3World_Step(world,dt,substeps);
 for(int frame=0;frame<2;frame++){
 b3Pos p=b3Body_GetPosition(body);wv((b3Vec3){p.x,p.y,p.z});wq(b3Body_GetRotation(body));wv(b3Body_GetLinearVelocity(body));wv(b3Body_GetAngularVelocity(body));b3World* w=b3GetWorldFromId(world);b3Body* b=b3GetBodyFullId(w,body);b3BodySim* sim=b3GetBodySim(w,b);w32(b->flags);w32(sim->flags);b3BodyEvents events=b3World_GetBodyEvents(world);w32((uint32_t)events.moveCount);wv((b3Vec3){events.moveEvents[0].transform.p.x,events.moveEvents[0].transform.p.y,events.moveEvents[0].transform.p.z});wq(events.moveEvents[0].transform.q);
 if(frame==0){b3Body_SetTransform(body,(b3Pos){100,2,0},b3Quat_identity);b3Body_SetLinearVelocity(body,b3Vec3_zero);b3Body_SetAngularVelocity(body,b3Vec3_zero);b3World_Step(world,dt,substeps);}
 }
 b3DestroyWorld(world);
}
 w32(16);
 for(int sample=0;sample<16;sample++){
  b3WorldDef wd=b3DefaultWorldDef();wd.gravity=b3Vec3_zero;wd.enableSleep=false;b3WorldId world=b3CreateWorld(&wd);b3World_SetCustomFilterCallback(world,filter,NULL);
  b3ShapeDef sd=b3DefaultShapeDef();sd.enableCustomFiltering=true;b3BodyDef groundDef=b3DefaultBodyDef();b3BodyId ground=b3CreateBody(world,&groundDef);
  b3BoxHull box=b3MakeCubeHull(20.f);b3CreateHullShape(ground,&sd,&box.base);
  b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){0,2,0};bd.angularVelocity=(b3Vec3){0,0,2};bd.safetyFactor=sample%3==0?0.f:sample%3==1?.5f:100.f;b3BodyId body=b3CreateBody(world,&bd);
  b3Sphere near={{0,0,0},.25f},far={{10,0,0},.25f};b3CreateSphereShape(body,&sd,&near);b3CreateSphereShape(body,&sd,&far);
  b3Body_SetMassData(body,(b3MassData){.mass=1,.inertia=b3Mat3_identity});filterCount=0;
  b3World_Step(world,1.f/20.f,4);w32((uint32_t)sample);wf(bd.safetyFactor);w32((uint32_t)filterCount);for(int i=0;i<filterCount;i++){w32((uint32_t)filterCalls[i][0]);w32((uint32_t)filterCalls[i][1]);}
  b3DestroyWorld(world);
 }
 return ferror(stdout)?1:0;}
