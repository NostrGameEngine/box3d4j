#include "box3d/box3d.h"
#include <float.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static uint32_t B(float v){uint32_t x;memcpy(&x,&v,4);return x;}
static b3BodyId D(b3WorldId w,b3Pos p){b3BodyDef d=b3DefaultBodyDef();d.type=b3_dynamicBody;d.position=p;b3BodyId b=b3CreateBody(w,&d);b3ShapeDef sd=b3DefaultShapeDef();b3Sphere s={{0,0,0},.25f};b3CreateSphereShape(b,&sd,&s);return b;}
static void P(const char*n,b3JointEvents e){printf("%s %d %d %d\n",n,e.count,e.count>0?e.jointEvents[0].jointId.index1:0,e.count>1?e.jointEvents[1].jointId.index1:0);}
int main(void){b3WorldDef wd=b3DefaultWorldDef();wd.gravity=(b3Vec3){0,0,0};wd.enableSleep=false;b3WorldId w=b3CreateWorld(&wd);b3BodyDef sd=b3DefaultBodyDef();b3BodyId a=b3CreateBody(w,&sd),b=D(w,(b3Pos){1,0,0}),c=D(w,(b3Pos){0,1,0});b3DistanceJointDef d=b3DefaultDistanceJointDef();printf("defaults %08x %08x\n",B(d.base.forceThreshold),B(d.base.torqueThreshold));d.base.bodyIdA=a;d.base.bodyIdB=b;d.base.forceThreshold=0;b3JointId j1=b3CreateDistanceJoint(w,&d);d=b3DefaultDistanceJointDef();d.base.bodyIdA=a;d.base.bodyIdB=c;b3JointId j2=b3CreateDistanceJoint(w,&d);b3World_Step(w,1.0f/60.0f,4);P("first",b3World_GetJointEvents(w));b3Joint_SetForceThreshold(j1,FLT_MAX);b3Joint_SetForceThreshold(j2,0);b3World_Step(w,1.0f/60.0f,4);P("second",b3World_GetJointEvents(w));b3Joint_SetForceThreshold(j1,0);b3Joint_SetTorqueThreshold(j2,0);b3World_Step(w,1.0f/60.0f,4);P("both",b3World_GetJointEvents(w));b3DestroyWorld(w);return 0;}
