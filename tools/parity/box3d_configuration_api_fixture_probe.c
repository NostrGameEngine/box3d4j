// Generate against 804557e with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include "physics_world.h"
#include "body.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void logMessage(const char* message){fprintf(stderr,"%s\n",message);}
int main(void){b3SetLogFcn(logMessage);b3WorldDef wd=b3DefaultWorldDef();wd.gravity=b3Vec3_zero;wd.enableSleep=false;b3WorldId world=b3CreateWorld(&wd);
 b3BodyId bodies[3];b3BodyDef bd=b3DefaultBodyDef();b3ShapeDef sd=b3DefaultShapeDef();sd.filter.maskBits=0;
 for(int i=0;i<3;i++){bd.type=i;bodies[i]=b3CreateBody(world,&bd);b3BoxHull box=b3MakeBoxHull(1,1,1);b3CreateHullShape(bodies[i],&sd,&box.base);}
 b3Recording*rec=b3CreateRecording(64);b3World_StartRecording(world,rec);int start=b3Recording_GetSize(rec);
 int iterations[]={-9,0,1,63,64,7};float tolerances[]={-1,0,.2f,.999f,1,2};float factors[]={0,.1f,.5f,1,2,100};w32(6);
 for(int i=0;i<6;i++){
  b3World_SetRestitutionIterations(world,iterations[i]);b3World_SetRestitutionIterations(world,iterations[i]);
  b3World_EnableRestitutionPropagation(world,i%3==0);b3World_EnableRestitutionPropagation(world,i%3==0);
  b3World_SetIsotropicInertiaTolerance(world,tolerances[i]);
  w32(b3World_GetRestitutionIterations(world));w32(b3World_IsRestitutionPropagationEnabled(world));wf(b3World_GetIsotropicInertiaTolerance(world));
  for(int k=0;k<3;k++){
   b3Body_AllowFastRotation(bodies[k],i%2!=0);b3Body_AllowFastRotation(bodies[k],i%2!=0);b3Body_SetSafetyFactor(bodies[k],factors[i]);
   w32(b3Body_IsFastRotationAllowed(bodies[k]));wf(b3Body_GetSafetyFactor(bodies[k]));
   b3World*w=b3GetWorldFromId(world);b3Body*b=b3GetBodyFullId(w,bodies[k]);w32(b->flags);w32(b3GetBodySim(w,b)->flags);
  }
 }
 int size=b3Recording_GetSize(rec);w32(size-start);fwrite((const char*)b3Recording_GetData(rec)+start,1,(size_t)(size-start),stdout);
 b3World_StopRecording(world);b3DestroyWorld(world);b3DestroyRecording(rec);return ferror(stdout)?1:0;}
