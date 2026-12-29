#include "tree_probe.h"
// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include "physics_world.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static uint32_t B(float v){uint32_t x;memcpy(&x,&v,4);return x;}static void V(const char*n,b3Vec3 v){printf("%s %08x %08x %08x\n",n,B(v.x),B(v.y),B(v.z));}
int main(void){b3WorldDef wd=b3DefaultWorldDef();wd.gravity=(b3Vec3){0,-10,2};b3WorldId w=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position=(b3Pos){10,20,30};bd.linearVelocity=(b3Vec3){1,2,3};bd.angularVelocity=(b3Vec3){.1f,-.2f,.3f};bd.linearDamping=.25f;bd.angularDamping=.5f;bd.gravityScale=1.5f;bd.motionLocks.linearZ=true;void*ud=(void*)(uintptr_t)77;bd.userData=ud;b3BodyId b=b3CreateBody(w,&bd);b3ShapeDef sd=b3DefaultShapeDef();sd.density=2;b3Sphere sphere={{1,0,0},.75f};b3ShapeId s=b3CreateSphereShape(b,&sd,&sphere);b3World_Step(w,1.0f/60.0f,4);b3Pos p=b3Body_GetPosition(b);b3Quat q=b3Body_GetRotation(b);printf("pose %08x %08x %08x %08x %08x %08x %08x\n",B(p.x),B(p.y),B(p.z),B(q.v.x),B(q.v.y),B(q.v.z),B(q.s));V("linear",b3Body_GetLinearVelocity(b));V("angular",b3Body_GetAngularVelocity(b));b3BodyEvents e=b3World_GetBodyEvents(w);printf("events %d %d %d %d\n",e.moveCount,e.moveEvents[0].bodyId.index1,e.moveEvents[0].userData==ud,e.moveEvents[0].fellAsleep);b3AABB a=b3Shape_GetAABB(s);printf("aabb %08x %08x %08x %08x %08x %08x moves %d\n",B(a.lowerBound.x),B(a.lowerBound.y),B(a.lowerBound.z),B(a.upperBound.x),B(a.upperBound.y),B(a.upperBound.z),CountMoved(&b3GetWorld(w.index1-1)->broadPhase));b3DestroyWorld(w);return 0;}
