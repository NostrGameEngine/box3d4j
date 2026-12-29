// SPDX-License-Identifier: MIT

#include "box3d/box3d.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value){uint32_t bits;memcpy(&bits,&value,4);return bits;}
static void Vec(const char* name,b3Vec3 v){printf("%s %08x %08x %08x\n",name,Bits(v.x),Bits(v.y),Bits(v.z));}
static void Pos(const char* name,b3Pos v){printf("%s %08x %08x %08x\n",name,Bits(v.x),Bits(v.y),Bits(v.z));}

int main(void)
{
    b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);
    b3BodyDef sd=b3DefaultBodyDef();sd.position=(b3Pos){1,2,3};sd.linearVelocity=(b3Vec3){4,5,6};sd.name="12345678901234567890";sd.userData=(void*)(uintptr_t)123;
    b3BodyId s=b3CreateBody(world,&sd);
    printf("static %d %u %u %d %d %d %d %d %d %s %d\n",s.index1,s.world0,s.generation,b3Body_IsValid(s),b3Body_GetType(s),b3Body_IsAwake(s),b3Body_IsEnabled(s),b3Body_IsSleepEnabled(s),b3Body_IsContactRecyclingEnabled(s),b3Body_GetName(s),b3Body_GetUserData(s)==sd.userData);
    Pos("spos",b3Body_GetPosition(s));Vec("svel",b3Body_GetLinearVelocity(s));

    b3BodyDef dd=b3DefaultBodyDef();dd.type=b3_dynamicBody;dd.position=(b3Pos){10,20,30};dd.linearVelocity=(b3Vec3){1,2,3};dd.angularVelocity=(b3Vec3){4,5,6};dd.linearDamping=0.25f;dd.angularDamping=0.5f;dd.gravityScale=-2;dd.sleepThreshold=0.75f;dd.isBullet=true;dd.allowFastRotation=true;dd.motionLocks.angularX=true;
    b3BodyId d=b3CreateBody(world,&dd);b3WorldId owner=b3Body_GetWorld(d);
    printf("dynamic %d %u %u %d %d %d %d %d %d %d owner %u %u\n",d.index1,d.world0,d.generation,b3Body_IsValid(d),b3Body_GetType(d),b3Body_IsAwake(d),b3Body_IsEnabled(d),b3Body_IsBullet(d),b3Body_GetShapeCount(d),b3Body_GetJointCount(d),owner.index1,(unsigned)(owner.generation-world.generation));
    Vec("dlin",b3Body_GetLinearVelocity(d));Vec("dang",b3Body_GetAngularVelocity(d));
    printf("dtune %08x %08x %08x %08x\n",Bits(b3Body_GetLinearDamping(d)),Bits(b3Body_GetAngularDamping(d)),Bits(b3Body_GetGravityScale(d)),Bits(b3Body_GetSleepThreshold(d)));

    b3Body_SetAngularVelocity(d,(b3Vec3){7,8,9});b3Body_SetLinearVelocity(d,(b3Vec3){10,11,12});
    b3MotionLocks locks={.linearY=true,.angularZ=true};b3Body_SetMotionLocks(d,locks);locks=b3Body_GetMotionLocks(d);
    Vec("mlinear",b3Body_GetLinearVelocity(d));Vec("mangular",b3Body_GetAngularVelocity(d));
    printf("locks %d%d%d%d%d%d\n",locks.linearX,locks.linearY,locks.linearZ,locks.angularX,locks.angularY,locks.angularZ);
    b3Body_SetLinearDamping(d,1.25f);b3Body_SetAngularDamping(d,1.5f);b3Body_SetGravityScale(d,3.0f);b3Body_SetSleepThreshold(d,2.25f);b3Body_SetBullet(d,false);b3Body_EnableContactRecycling(d,false);b3Body_SetName(d,NULL);
    printf("changed %08x %08x %08x %08x %d %d name=%s\n",Bits(b3Body_GetLinearDamping(d)),Bits(b3Body_GetAngularDamping(d)),Bits(b3Body_GetGravityScale(d)),Bits(b3Body_GetSleepThreshold(d)),b3Body_IsBullet(d),b3Body_IsContactRecyclingEnabled(d),b3Body_GetName(d));

    b3Body_SetTransform(d,(b3Pos){3,4,5},b3Quat_identity);Pos("transform",b3Body_GetPosition(d));
    Vec("local",b3Body_GetLocalPoint(d,(b3Pos){4,6,8}));Pos("worldp",b3Body_GetWorldPoint(d,(b3Vec3){1,2,3}));
    b3MassData md={.mass=4,.center={1,2,3},.inertia={{2,0,0},{0,4,0},{0,0,8}}};b3Body_SetMassData(d,md);b3MassData got=b3Body_GetMassData(d);
    printf("mass %08x %08x\n",Bits(b3Body_GetMass(d)),Bits(b3Body_GetInverseMass(d)));Vec("center",got.center);Pos("wcenter",b3Body_GetWorldCenter(d));

    b3Body_SetAwake(d,false);printf("sleep %d\n",b3Body_IsAwake(d));Vec("sleepv",b3Body_GetLinearVelocity(d));b3Body_SetAwake(d,true);printf("wake %d\n",b3Body_IsAwake(d));
    b3Body_Disable(d);printf("disabled %d %d\n",b3Body_IsEnabled(d),b3Body_IsAwake(d));b3Body_Enable(d);printf("enabled %d %d\n",b3Body_IsEnabled(d),b3Body_IsAwake(d));
    b3Body_SetType(d,b3_staticBody);printf("type0 %d %d\n",b3Body_GetType(d),b3Body_IsAwake(d));b3Body_SetType(d,b3_dynamicBody);printf("type2 %d %d\n",b3Body_GetType(d),b3Body_IsAwake(d));

    b3DestroyBody(d);printf("dead %d\n",b3Body_IsValid(d));b3BodyId r=b3CreateBody(world,&dd);printf("reused %d %u %u %d\n",r.index1,r.world0,r.generation,b3Body_IsValid(r));
    b3DestroyBody(r);b3DestroyBody(s);b3DestroyWorld(world);return 0;
}
