// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t B(float v){uint32_t x;memcpy(&x,&v,4);return x;}
static b3WorldId W(void){b3WorldDef d=b3DefaultWorldDef();d.gravity=(b3Vec3){0,0,0};d.enableSleep=false;return b3CreateWorld(&d);}
static b3BodyId Body(b3WorldId w,b3BodyType type,b3Pos p){b3BodyDef d=b3DefaultBodyDef();d.type=type;d.position=p;b3BodyId b=b3CreateBody(w,&d);if(type==b3_dynamicBody){b3ShapeDef sd=b3DefaultShapeDef();b3Sphere s={{0,0,0},.5f};b3CreateSphereShape(b,&sd,&s);}return b;}
static void Print(const char*name,b3JointId j,b3BodyId b){b3Pos p=b3Body_GetPosition(b);b3Quat q=b3Body_GetRotation(b);b3Vec3 v=b3Body_GetLinearVelocity(b),w=b3Body_GetAngularVelocity(b),f=b3Joint_GetConstraintForce(j);printf("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",name,B(p.x),B(p.y),B(p.z),B(q.v.x),B(q.v.y),B(q.v.z),B(q.s),B(v.x),B(v.y),B(v.z),B(w.x),B(w.y),B(w.z),B(b3DistanceJoint_GetCurrentLength(j)),B(f.x),B(f.y),B(b3DistanceJoint_GetMotorForce(j)));}
static b3JointId Joint(b3WorldId w,b3BodyId a,b3BodyId b){b3DistanceJointDef d=b3DefaultDistanceJointDef();d.base.bodyIdA=a;d.base.bodyIdB=b;return b3CreateDistanceJoint(w,&d);}

int main(void){
 b3DistanceJointDef defaults=b3DefaultDistanceJointDef();printf("defaults %08x %08x %08x %08x %08x %08x %d %d %d\n",B(defaults.length),B(defaults.lowerSpringForce),B(defaults.upperSpringForce),B(defaults.maxLength),B(defaults.base.constraintHertz),B(defaults.base.constraintDampingRatio),defaults.enableSpring,defaults.enableLimit,defaults.enableMotor);
 b3WorldId w=W();b3BodyId a=Body(w,b3_staticBody,(b3Pos){0,0,0}),b=Body(w,b3_dynamicBody,(b3Pos){2,0,0});b3JointId j=Joint(w,a,b);printf("life %d %d %d %d %d\n",b3Joint_IsValid(j),b3Joint_GetType(j),b3Body_GetJointCount(a),b3Body_GetJointCount(b),b3Joint_GetCollideConnected(j));b3World_Step(w,1.0f/60.0f,4);Print("rigid",j,b);b3DestroyJoint(j,true);printf("dead %d %d %d\n",b3Joint_IsValid(j),b3Body_GetJointCount(a),b3Body_GetJointCount(b));b3FilterJointDef fd=b3DefaultFilterJointDef();fd.base.bodyIdA=a;fd.base.bodyIdB=b;j=b3CreateFilterJoint(w,&fd);b3Vec3 ff=b3Joint_GetConstraintForce(j);printf("filter %d %d %d %d %08x %08x %08x\n",b3Joint_IsValid(j),b3Joint_GetType(j),b3Body_GetJointCount(a),b3Joint_GetCollideConnected(j),B(ff.x),B(b3Joint_GetLinearSeparation(j)),B(b3Joint_GetAngularSeparation(j)));b3DestroyWorld(w);
 w=W();a=Body(w,b3_staticBody,(b3Pos){0,0,0});b=Body(w,b3_dynamicBody,(b3Pos){2,0,0});b3DistanceJointDef d=b3DefaultDistanceJointDef();d.base.bodyIdA=a;d.base.bodyIdB=b;d.enableSpring=true;d.length=1;d.hertz=3;d.dampingRatio=.7f;d.lowerSpringForce=-100;d.upperSpringForce=100;j=b3CreateDistanceJoint(w,&d);b3World_Step(w,1.0f/60.0f,4);Print("spring",j,b);b3DestroyWorld(w);
 w=W();a=Body(w,b3_staticBody,(b3Pos){0,0,0});b=Body(w,b3_dynamicBody,(b3Pos){2,0,0});d=b3DefaultDistanceJointDef();d.base.bodyIdA=a;d.base.bodyIdB=b;d.enableSpring=true;d.enableLimit=true;d.minLength=1;d.maxLength=3;d.enableMotor=true;d.motorSpeed=-1;d.maxMotorForce=10;j=b3CreateDistanceJoint(w,&d);b3World_Step(w,1.0f/60.0f,4);Print("motor",j,b);b3DestroyWorld(w);
 w=W();a=Body(w,b3_staticBody,(b3Pos){0,0,0});b=Body(w,b3_dynamicBody,(b3Pos){2,0,0});d=b3DefaultDistanceJointDef();d.base.bodyIdA=a;d.base.bodyIdB=b;d.base.localFrameB.p=(b3Vec3){0,.5f,0};d.length=1;j=b3CreateDistanceJoint(w,&d);b3World_Step(w,1.0f/60.0f,4);Print("offset",j,b);b3DestroyWorld(w);return 0;
}
