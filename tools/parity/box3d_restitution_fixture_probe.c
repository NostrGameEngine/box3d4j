// Generate the full f36d061 restitution battery with observable state after every step.
// Compile with -DNDEBUG -ffp-contract=off and -I upstream/test.
#include "box3d/box3d.h"
#include "body.h"
#include "physics_world.h"
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
static b3BodyId traceBodies[128];static int traceBodyCount,traceWorldCount,traceStepCount;
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void wq(b3Quat q){wv(q.v);wf(q.s);}
static void logMessage(const char* message){fprintf(stderr,"%s\n",message);}
static int measurementLog(const char* format,...){va_list a;va_start(a,format);int n=vfprintf(stderr,format,a);va_end(a);return n;}
static b3WorldId traceCreateWorld(const b3WorldDef* d){
 w32(1);wv(d->gravity);w32((uint32_t)d->restitutionIterations);w32(d->enableRestitutionPropagation);w32(d->enableSleep);w32(d->enableContinuous);wf(d->isotropicInertiaTolerance);w32((uint32_t)d->workerCount);
 traceBodyCount=0;traceWorldCount++;return b3CreateWorld(d);
}
static void traceDestroyWorld(b3WorldId id){w32(2);b3DestroyWorld(id);traceBodyCount=0;}
static b3BodyId traceCreateBody(b3WorldId world,const b3BodyDef* d){
 w32(3);w32((uint32_t)d->type);wv((b3Vec3){d->position.x,d->position.y,d->position.z});wq(d->rotation);wv(d->linearVelocity);wv(d->angularVelocity);wf(d->safetyFactor);w32(d->enableSleep);w32(d->isBullet);
 b3BodyId id=b3CreateBody(world,d);w32((uint32_t)id.index1);traceBodies[traceBodyCount++]=id;return id;
}
static void shapeDef(const b3ShapeDef* d){
 wf(d->density);wf(d->baseMaterial.friction);wf(d->baseMaterial.restitution);wf(d->baseMaterial.rollingResistance);wv(d->baseMaterial.tangentVelocity);w32(d->enableHitEvents);w32(d->enableSpeculativeContact);
}
static b3ShapeId traceCreateHull(b3BodyId body,const b3ShapeDef* d,const b3HullData* h){
 w32(4);w32((uint32_t)body.index1);shapeDef(d);w32((uint32_t)h->byteCount);fwrite(h,1,(size_t)h->byteCount,stdout);return b3CreateHullShape(body,d,h);
}
static b3ShapeId traceCreateSphere(b3BodyId body,const b3ShapeDef* d,const b3Sphere* sphere){
 w32(5);w32((uint32_t)body.index1);shapeDef(d);wv(sphere->center);wf(sphere->radius);return b3CreateSphereShape(body,d,sphere);
}
static void traceSetVelocity(b3BodyId body,b3Vec3 velocity){w32(6);w32((uint32_t)body.index1);wv(velocity);b3Body_SetLinearVelocity(body,velocity);}
static void traceStep(b3WorldId world,float dt,int substeps){
 w32(7);wf(dt);w32((uint32_t)substeps);b3World_Step(world,dt,substeps);traceStepCount++;w32((uint32_t)traceBodyCount);
 for(int i=0;i<traceBodyCount;i++){
  b3BodyId id=traceBodies[i];b3Pos p=b3Body_GetPosition(id);wv((b3Vec3){p.x,p.y,p.z});wq(b3Body_GetRotation(id));wv(b3Body_GetLinearVelocity(id));wv(b3Body_GetAngularVelocity(id));
  b3Matrix3 inertia=b3Body_GetWorldInverseRotationalInertia(id);wv(inertia.cx);wv(inertia.cy);wv(inertia.cz);
  b3World* w=b3GetWorldFromId(world);b3Body* b=b3GetBodyFullId(w,id);b3BodySim* sim=b3GetBodySim(w,b);w32((sim->flags&b3_hadTimeOfImpact)!=0);
  b3ContactData contacts[64];int count=b3Body_GetContactData(id,contacts,64);w32((uint32_t)count);
  for(int j=0;j<count;j++){
   b3ContactData* c=contacts+j;w32((uint32_t)c->shapeIdA.index1);w32((uint32_t)c->shapeIdB.index1);w32((uint32_t)c->manifoldCount);
   for(int k=0;k<c->manifoldCount;k++){
    const b3Manifold* m=c->manifolds+k;wv(m->normal);w32((uint32_t)m->pointCount);
    for(int l=0;l<m->pointCount;l++){const b3ManifoldPoint* q=m->points+l;wv(q->anchorA);wv(q->anchorB);wf(q->separation);wf(q->baseSeparation);w32(q->featureId);w32(q->persisted);wf(q->normalImpulse);wf(q->totalNormalImpulse);wf(q->normalVelocity);}
    wf(m->twistImpulse);wv(m->frictionImpulse);wv(m->rollingImpulse);
   }
  }
 }
}
#define b3CreateWorld traceCreateWorld
#define b3DestroyWorld traceDestroyWorld
#define b3CreateBody traceCreateBody
#define b3CreateHullShape traceCreateHull
#define b3CreateSphereShape traceCreateSphere
#define b3Body_SetLinearVelocity traceSetVelocity
#define b3World_Step traceStep
#define printf measurementLog
#include "test_restitution.c"
int main(void){
 b3SetLogFcn(logMessage);w32(0x52535436);w32(14);
 int (*tests[])(void)={HeadOnTest,PhaseTest,SupportedTest,FlatLandingTest,SpinTest,DropTest,SingleBoxTest,ThresholdTest,RestingTest,NormalVelocityTest,OvershootTest,EnergyTest,ImpulseTest,WorkerParityTest};
 for(int i=0;i<14;i++){w32(8);w32((uint32_t)i);int result=tests[i]();fprintf(stderr,"subtest %d: %d\n",i,result);if(result)return 2;}
 w32(0);w32((uint32_t)traceWorldCount);w32((uint32_t)traceStepCount);return ferror(stdout)?1:0;
}
