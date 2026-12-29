// SPDX-License-Identifier: MIT
// Generate against 804557e scalar C with -DNDEBUG and -ffp-contract=off.
#include "box3d/box3d.h"
#include "body.h"
#include "contact.h"
#include "physics_world.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static uint32_t bits(float v){uint32_t b;memcpy(&b,&v,4);return b;}
static void wf(float v){w32(bits(v));}static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}static void wq(b3Quat q){wv(q.v);wf(q.s);}
static void blob(const void*p,int n){w32(n);fwrite(p,1,(size_t)n,stdout);}
static uint32_t calls[16384];static int callCount,frame,reject;
static void push(uint32_t v){calls[callCount++]=v;}
static float friction(float a,uint64_t ia,float b,uint64_t ib){push(0);push((uint32_t)ia);push((uint32_t)ib);push(bits(a));push(bits(b));return .1f*a+.2f*b+.001f*(float)ia+.002f*(float)ib;}
static float restitution(float a,uint64_t ia,float b,uint64_t ib){push(1);push((uint32_t)ia);push((uint32_t)ib);push(bits(a));push(bits(b));return .02f*a+.03f*b+.0001f*(float)ia+.0002f*(float)ib;}
static bool pre(b3ShapeId a,b3ShapeId b,b3Pos p,b3Vec3 n,void*ctx){(void)ctx;push(2);push(a.index1);push(b.index1);push(bits(p.x));push(bits(p.y));push(bits(p.z));push(bits(n.x));push(bits(n.y));push(bits(n.z));return !(reject&&frame==0);}
static void bodyDef(b3BodyDef d){w32(d.type);wv((b3Vec3){d.position.x,d.position.y,d.position.z});wq(d.rotation);wv(d.linearVelocity);wv(d.angularVelocity);}
static void state(b3BodyId id){b3WorldTransform x=b3Body_GetTransform(id);wv((b3Vec3){x.p.x,x.p.y,x.p.z});wq(x.q);wv(b3Body_GetLinearVelocity(id));wv(b3Body_GetAngularVelocity(id));}
static void dump(b3WorldId id){b3World*w=b3GetWorldFromId(id);int count=0;for(int i=0;i<w->contacts.count;i++)if(w->contacts.data[i].contactId!=-1)count++;w32(count);
for(int i=0;i<w->contacts.count;i++){b3Contact*c=w->contacts.data+i;if(c->contactId==-1)continue;w32(c->shapeIdA);w32(c->shapeIdB);w32(c->childIndex);wf(c->friction);wf(c->restitution);wf(c->rollingResistance);wv(c->tangentVelocity);w32(0);w32(c->manifoldCount);
for(int j=0;j<c->manifoldCount;j++){const b3Manifold*m=c->manifolds+j;wv(m->normal);wf(m->twistImpulse);wv(m->frictionImpulse);wv(m->rollingImpulse);w32(m->pointCount);for(int k=0;k<m->pointCount;k++){const b3ManifoldPoint*p=m->points+k;wv(p->anchorA);wv(p->anchorB);wf(p->separation);wf(p->normalImpulse);wf(p->totalNormalImpulse);wf(p->normalVelocity);wf(p->baseSeparation);w32(p->featureId);w32(p->triangleIndex);w32(p->persisted?1:0);}}}
for(int i=0;i<B3_GRAPH_COLOR_COUNT;i++){b3GraphColor*c=w->constraintGraph.colors+i;w32(c->convexContacts.count);for(int j=0;j<c->convexContacts.count;j++)w32(c->convexContacts.data[j]);w32(c->contacts.count);for(int j=0;j<c->contacts.count;j++)w32(c->contacts.data[j].contactId);}}
int main(void){w32(36);for(int sample=0;sample<36;sample++){
int child=sample%3,other=(sample/3)%3,scenario=sample/9,substeps=sample%2?4:1;reject=scenario==3;
b3WorldDef wd=b3DefaultWorldDef();wd.enableSleep=false;wd.enableContinuous=false;wd.frictionCallback=friction;wd.restitutionCallback=restitution;b3WorldId world=b3CreateWorld(&wd);b3World_SetPreSolveCallback(world,pre,NULL);b3World_SetContactRecycleDistance(world,0);
b3SurfaceMaterial ma=b3DefaultSurfaceMaterial();ma.userMaterialId=101;ma.friction=.25f;ma.restitution=.125f;ma.rollingResistance=.125f;ma.tangentVelocity=(b3Vec3){.125f,.25f,-.375f};
b3CompoundSphereDef sp[2];b3CompoundCapsuleDef cp[2];b3CompoundHullDef hp[2];b3BoxHull h=b3MakeBoxHull(.75f,.75f,.75f);
for(int i=0;i<2;i++){float x=i?0.f:-4.f;sp[i]=(b3CompoundSphereDef){{{x,0,0},.75f},ma};cp[i]=(b3CompoundCapsuleDef){{{x-.25f,0,0},{x+.25f,0,0},.75f},ma};hp[i]=(b3CompoundHullDef){&h.base,{{x,0,0},b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.125f)},ma};if(i==0){sp[i].material.userMaterialId=77;cp[i].material.userMaterialId=77;hp[i].material.userMaterialId=77;}}
b3CompoundDef cd={0};if(child==0){cd.spheres=sp;cd.sphereCount=2;}else if(child==1){cd.capsules=cp;cd.capsuleCount=2;}else{cd.hulls=hp;cd.hullCount=2;}b3CompoundData*compound=b3CreateCompound(&cd);
b3BodyDef a=b3DefaultBodyDef();a.type=scenario==3?b3_staticBody:scenario;a.position=(b3Pos){3,-2,5};a.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisY,.125f*(sample%3));if(a.type==b3_kinematicBody)a.linearVelocity=(b3Vec3){.125f,0,-.25f};a.allowFastRotation=true;
b3BodyDef b=b3DefaultBodyDef();b.type=b3_dynamicBody;b.position=(b3Pos){3,-.65f,5};b.rotation=b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){1,2,3}),.0625f*(sample%4));b.linearVelocity=(b3Vec3){.5f,-1,.25f};b.angularVelocity=(b3Vec3){.125f,.25f,-.125f};b.allowFastRotation=true;
w32(sample);w32(child);w32(other);w32(reject);w32(substeps);w32(16);bodyDef(a);bodyDef(b);blob(compound,compound->byteCount);blob(&h,h.base.byteCount);
b3BodyId ba=b3CreateBody(world,&a),bb=b3CreateBody(world,&b);b3ShapeDef sd=b3DefaultShapeDef();sd.enablePreSolveEvents=true;b3CreateBakedCompoundShape(ba,&sd,compound);sd.baseMaterial.userMaterialId=202;sd.baseMaterial.friction=.5f;sd.baseMaterial.restitution=.25f;sd.baseMaterial.rollingResistance=.25f;sd.baseMaterial.tangentVelocity=(b3Vec3){-.25f,.375f,.5f};if(other==0){b3Sphere s={{0,0,0},.75f};b3CreateSphereShape(bb,&sd,&s);}else if(other==1){b3Capsule c={{-.25f,0,0},{.25f,0,0},.75f};b3CreateCapsuleShape(bb,&sd,&c);}else b3CreateHullShape(bb,&sd,&h.base);
for(frame=0;frame<16;frame++){callCount=0;b3World_Step(world,frame==0?0.f:1.f/60.f,substeps);w32(callCount);for(int i=0;i<callCount;i++)w32(calls[i]);state(ba);state(bb);dump(world);}
b3DestroyWorld(world);b3DestroyCompound(compound);}return 0;}
