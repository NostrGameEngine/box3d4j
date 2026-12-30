#include "box3d/box3d.h"
#include "body.h"
#include "physics_world.h"
#include <stdio.h>
#include <stdint.h>
static void u(uint32_t n){fwrite(&n,4,1,stdout);}static void f(float n){fwrite(&n,4,1,stdout);}
void Emit(b3WorldId id,int frame){b3World*w=b3GetWorldFromId(id);b3Counters c=b3World_GetCounters(id);u(frame);u(c.bodyCount);u(c.shapeCount);u(c.jointCount);u(c.contactCount);u(b3World_GetAwakeBodyCount(id));for(int i=0;i<w->bodies.count;i++){if(w->bodies.data[i].id==-1)continue;b3BodyId body=b3MakeBodyId(w,i);b3WorldTransform x=b3Body_GetTransform(body);f((float)x.p.x);f((float)x.p.y);f((float)x.p.z);fwrite(&x.q,16,1,stdout);b3Vec3 v=b3Body_GetLinearVelocity(body),a=b3Body_GetAngularVelocity(body);fwrite(&v,12,1,stdout);fwrite(&a,12,1,stdout);b3MassData m=b3Body_GetMassData(body);f(m.mass);fwrite(&m.center,12,1,stdout);fwrite(&m.inertia,36,1,stdout);}}
