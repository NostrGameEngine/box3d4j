// Generate against 804557e, scalar C, -DNDEBUG and -ffp-contract=off.
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void dump(b3BodyId id){b3Pos p=b3Body_GetPosition(id);wv((b3Vec3){p.x,p.y,p.z});b3Quat q=b3Body_GetRotation(id);wv(q.v);wf(q.s);wv(b3Body_GetLinearVelocity(id));wv(b3Body_GetAngularVelocity(id));}
int main(void){
 w32(96);
 for(int sample=0;sample<96;sample++){
  int iterations[]={0,1,2,4,63};int count=sample%4==0?8:1;
  b3WorldDef wd=b3DefaultWorldDef();wd.gravity=(b3Vec3){0,-10,0};wd.enableSleep=false;wd.enableContinuous=false;wd.restitutionIterations=iterations[sample%5];wd.enableRestitutionPropagation=(sample&4)!=0;
  b3WorldId world=b3CreateWorld(&wd);int kind=sample%3;float e=.25f*(sample%5);int substeps=(sample&8)?1:4;
  w32((uint32_t)sample);w32((uint32_t)wd.restitutionIterations);w32(wd.enableRestitutionPropagation);w32((uint32_t)count);w32((uint32_t)kind);wf(e);w32((uint32_t)substeps);w32((sample&16)!=0);
  b3BodyDef groundDef=b3DefaultBodyDef();groundDef.position=(b3Pos){0,-.5f,0};b3BodyId ground=b3CreateBody(world,&groundDef);
  b3ShapeDef sd=b3DefaultShapeDef();sd.baseMaterial.friction=(sample&32)?.25f:0;sd.baseMaterial.rollingResistance=(sample&64)?.125f:0;sd.enableHitEvents=(sample&16)!=0;
  b3BoxHull floor=b3MakeBoxHull(24,.5f,4);b3CreateHullShape(ground,&sd,&floor.base);sd.baseMaterial.restitution=e;
  b3BodyId bodies[8];
  for(int i=0;i<count;i++){
   b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.enableSleep=false;bd.position=(b3Pos){-14.0f+4.0f*i,1.0f+.0625f*i,0};bd.linearVelocity=(b3Vec3){.125f*(sample%3),-5.0f,.25f*(i%3)};bd.angularVelocity=(b3Vec3){.125f*(i%3),.25f*(sample%3),.0625f*i};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.0625f*(i%5));
   bodies[i]=b3CreateBody(world,&bd);
   if(kind==0){b3Sphere s={{0,0,0},.5f};b3CreateSphereShape(bodies[i],&sd,&s);}
   else if(kind==1){b3Capsule c={{0,-.25f,0},{0,.25f,0},.25f};b3CreateCapsuleShape(bodies[i],&sd,&c);}
   else{b3BoxHull h=b3MakeBoxHull(.375f,.5f,.625f);b3CreateHullShape(bodies[i],&sd,&h.base);}
  }
  for(int frame=0;frame<64;frame++){
   b3World_Step(world,1.0f/60.0f,substeps);
   for(int i=0;i<count;i++)dump(bodies[i]);
   b3ContactEvents events=b3World_GetContactEvents(world);w32((uint32_t)events.hitCount);
   b3ContactData data[16];int contacts=b3Body_GetContactData(bodies[0],data,16);w32((uint32_t)contacts);
   for(int i=0;i<contacts;i++){
    w32((uint32_t)data[i].manifoldCount);
    for(int j=0;j<data[i].manifoldCount;j++){
     const b3Manifold* m=data[i].manifolds+j;wv(m->normal);wf(m->twistImpulse);wv(m->frictionImpulse);wv(m->rollingImpulse);w32((uint32_t)m->pointCount);
     for(int k=0;k<m->pointCount;k++){const b3ManifoldPoint* p=m->points+k;wf(p->normalImpulse);wf(p->totalNormalImpulse);wf(p->normalVelocity);}
    }
   }
  }
  b3DestroyWorld(world);
 }
 return ferror(stdout)?1:0;
}
