// Generate against d421e45 or f36d061 with scalar C and -ffp-contract=off.
// Both native revisions produce identical fixtures for these anisotropic inertias.
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;} x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void wq(b3Quat q){wv(q.v);wf(q.s);}
static void wm(b3Matrix3 m){wv(m.cx);wv(m.cy);wv(m.cz);}
int main(void){
 w32(1);
 for(int sample=0;sample<1;sample++){
  b3WorldDef wd=b3DefaultWorldDef();wd.gravity=b3Vec3_zero;wd.enableSleep=false;wd.enableContinuous=false;
  b3WorldId world=b3CreateWorld(&wd);b3BodyId bodies[32];w32((uint32_t)sample);wf(.2f);w32(32);
  for(int i=0;i<32;i++){
   b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){10.f*(float)i,.25f*(float)i,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){1,2,3}),.025f*(float)i);bd.linearVelocity=(b3Vec3){.01f*(float)i,.05f,.02f};bd.angularVelocity=(b3Vec3){.25f+.001f*(float)i,-.5f,.75f};bd.linearDamping=.1f;bd.angularDamping=.2f;bd.enableSleep=false;
   b3MassData mass={.mass=2.f,.center={.1f,-.2f,.3f},.inertia={ {1,0,0},{0,2,0},{0,0,3} }};
   bodies[i]=b3CreateBody(world,&bd);b3Body_SetMassData(bodies[i],mass);
   wv((b3Vec3){bd.position.x,bd.position.y,bd.position.z});wq(bd.rotation);wv(bd.linearVelocity);wv(bd.angularVelocity);wf(bd.linearDamping);wf(bd.angularDamping);wf(mass.mass);wv(mass.center);wm(mass.inertia);
  }
  w32(64);
  for(int frame=0;frame<64;frame++){
   for(int i=0;i<32;i++)b3Body_ApplyTorque(bodies[i],(b3Vec3){.125f,-.25f,.375f},false);
   b3World_Step(world,1.f/60.f,4);
   for(int i=0;i<32;i++){b3Pos p=b3Body_GetPosition(bodies[i]);wv((b3Vec3){p.x,p.y,p.z});wq(b3Body_GetRotation(bodies[i]));wv(b3Body_GetLinearVelocity(bodies[i]));wv(b3Body_GetAngularVelocity(bodies[i]));}
  }
  b3DestroyWorld(world);
 }
 return ferror(stdout)?1:0;
}
