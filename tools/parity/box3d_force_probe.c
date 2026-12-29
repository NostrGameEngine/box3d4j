// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static uint32_t B(float v){uint32_t x;memcpy(&x,&v,4);return x;}static void V(const char*n,b3Vec3 v){printf("%s %08x %08x %08x\n",n,B(v.x),B(v.y),B(v.z));}
int main(void){b3WorldDef wd=b3DefaultWorldDef();wd.gravity=b3Vec3_zero;b3WorldId w=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;b3BodyId b=b3CreateBody(w,&bd);b3ShapeDef sd=b3DefaultShapeDef();sd.density=2;b3Sphere s={{0,0,0},1};b3CreateSphereShape(b,&sd,&s);b3Body_ApplyLinearImpulseToCenter(b,(b3Vec3){0,3,0},true);b3Body_ApplyAngularImpulse(b,(b3Vec3){0,0,4},true);b3Body_ApplyLinearImpulse(b,(b3Vec3){0,2,0},(b3Pos){1,0,0},true);V("beforeV",b3Body_GetLinearVelocity(b));V("beforeW",b3Body_GetAngularVelocity(b));b3Body_ApplyForceToCenter(b,(b3Vec3){10,0,0},true);b3Body_ApplyTorque(b,(b3Vec3){0,2,0},true);b3Body_ApplyForce(b,(b3Vec3){3,0,0},(b3Pos){0,1,0},true);b3World_Step(w,.25f,2);V("afterV",b3Body_GetLinearVelocity(b));V("afterW",b3Body_GetAngularVelocity(b));b3Pos p=b3Body_GetPosition(b);printf("pos %08x %08x %08x\n",B(p.x),B(p.y),B(p.z));b3DestroyWorld(w);return 0;}
