// Generate against f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "body.h"
#include "physics_world.h"
#include <stdint.h>
#include <stdio.h>
#include <math.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;} x={v};w32(x.u);}
static void wv(b3Vec3 v){wf(v.x);wf(v.y);wf(v.z);}
static void wm(b3Matrix3 m){wv(m.cx);wv(m.cy);wv(m.cz);}
int main(void){
 b3WorldDef wd=b3DefaultWorldDef();b3WorldId id=b3CreateWorld(&wd);b3World* world=b3GetWorldFromId(id);w32(1280);
 float tolerances[]={-1.f,0.f,.0000001f,.01f,.05f,.1f,.2f,.5f,1.f,2.f};
 for(int i=0;i<1280;i++){
  float requested=tolerances[i%10];b3World_SetIsotropicInertiaTolerance(id,requested);float tolerance=b3World_GetIsotropicInertiaTolerance(id);
  b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;if(i%13==0)bd.motionLocks.angularX=bd.motionLocks.angularY=bd.motionLocks.angularZ=true;b3BodyId body=b3CreateBody(id,&bd);
  float d=.5f*sqrtf(3.f)*tolerance;if(i%3==0)d=nextafterf(d,0.f);else if(i%3==2)d=nextafterf(d,INFINITY);
  b3Matrix3 inertia={ {1.f+d,0,0},{0,1,0},{0,0,1.f-d} };
  if(i%5==0)inertia=b3Mat3_identity;
  else if(i%5>=2){b3Quat q=b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){1,2,3}),.0125f*(float)i);b3Matrix3 r=b3MakeMatrixFromQuat(q);inertia=b3MulMM(b3MulMM(r,inertia),b3Transpose(r));}
  b3MassData mass={.mass=1,.center={.1f,-.2f,.3f},.inertia=inertia};b3Body_SetMassData(body,mass);
  b3Body* cold=b3GetBodyFullId(world,body);b3BodySim* sim=b3GetBodySim(world,cold);
  wf(requested);w32(bd.motionLocks.angularX?1:0);wm(inertia);wf(tolerance);wm(sim->inertia);w32((cold->flags&b3_enableGyroscopicTorque)?1:0);
  b3DestroyBody(body);
 }
 b3DestroyWorld(id);return ferror(stdout)?1:0;
}
