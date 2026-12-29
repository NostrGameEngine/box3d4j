// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>
#include "human.h"
#include "physics_world.h"
#include "recording.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void PrintWorld(const char* name, b3WorldId world)
{
	b3Counters c=b3World_GetCounters(world); b3AABB a=b3World_GetBounds(world);
	printf("%s %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x\n",name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)),c.bodyCount,c.shapeCount,
		c.contactCount,c.jointCount,Bits(a.lowerBound.x),Bits(a.lowerBound.y),Bits(a.lowerBound.z),
		Bits(a.upperBound.x),Bits(a.upperBound.y),Bits(a.upperBound.z));
}

static void PrintStep(const char* name,b3WorldId world)
{
	b3Counters c=b3World_GetCounters(world);
	printf("step %s %016llx %d %d %d %d\n",name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)),c.bodyCount,
		c.shapeCount,c.contactCount,c.jointCount);
}

static void PrintStableStep(const char* name,b3WorldId world)
{
	b3Counters c=b3World_GetCounters(world);
	printf("stable-step %s %016llx %d %d %d %d\n",name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)),c.bodyCount,
		c.shapeCount,c.contactCount,c.jointCount);
}

static void Step(b3WorldId world,int count)
{
	for(int i=0;i<count;++i)b3World_Step(world,1.0f/60.0f,4);
}

static void AddGround(b3WorldId world)
{
	b3BodyDef bd=b3DefaultBodyDef();bd.position=(b3Pos){0,-1,0};b3BodyId body=b3CreateBody(world,&bd);
	b3BoxHull box=b3MakeBoxHull(20,1,20);b3ShapeDef sd=b3DefaultShapeDef();b3CreateHullShape(body,&sd,&box.base);
}

static void Box(void)
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);AddGround(world);
	Human human={0};CreateHuman(&human,world,(b3Pos){0,2,0},5,1,.7f,1,NULL,false);
	PrintWorld("ragdoll-box",world);Step(world,2);PrintStep("ragdoll-box-step2",world);
	Human_SetJointFrictionTorque(&human,6);Human_SetJointSpringHertz(&human,1.5f);
	Human_SetJointDampingRatio(&human,.8f);DestroyHuman(&human);
	CreateHuman(&human,world,(b3Pos){0,2,0},6,1.5f,.8f,1,NULL,false);
	PrintWorld("ragdoll-box-respawn",world);b3DestroyWorld(world);
}

static b3MeshData* Enclosure(b3WorldId world)
{
	b3BodyDef bd=b3DefaultBodyDef();b3BodyId ground=b3CreateBody(world,&bd);
	b3ShapeDef sd=b3DefaultShapeDef();b3MeshData* mesh=b3CreateGridMesh(20,20,2,2,true);
	b3CreateMeshShape(ground,&sd,mesh,b3Vec3_one);
	b3Transform t=b3Transform_identity;t.p=(b3Vec3){0,5,-20};
	b3BoxHull wall=b3MakeTransformedBoxHull(20,5,.1f,t);b3CreateHullShape(ground,&sd,&wall.base);
	t.p=(b3Vec3){0,5,20};wall=b3MakeTransformedBoxHull(20,5,.1f,t);b3CreateHullShape(ground,&sd,&wall.base);
	t.p=(b3Vec3){-20,5,0};wall=b3MakeTransformedBoxHull(.1f,5,20,t);b3CreateHullShape(ground,&sd,&wall.base);
	t.p=(b3Vec3){20,5,0};wall=b3MakeTransformedBoxHull(.1f,5,20,t);b3CreateHullShape(ground,&sd,&wall.base);
	return mesh;
}

static void Mesh(void)
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);b3MeshData* mesh=Enclosure(world);
	Human human={0};CreateHuman(&human,world,(b3Pos){0,1,0},5,2,.7f,1,NULL,false);
	Human_CreateParallelAnchors(&human,world);PrintWorld("ragdoll-mesh",world);
	Step(world,2);PrintStep("ragdoll-mesh-step2",world);DestroyHuman(&human);
	CreateHuman(&human,world,(b3Pos){0,1,0},5,2,.7f,1,NULL,false);Human_CreateParallelAnchors(&human,world);
	PrintWorld("ragdoll-mesh-respawn",world);b3DestroyWorld(world);b3DestroyMesh(mesh);
}

static void Pile(void)
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);
	b3BodyDef bd=b3DefaultBodyDef();bd.position=(b3Pos){0,-1,0};b3BodyId ground=b3CreateBody(world,&bd);
	b3MeshData* mesh=b3CreateGridMesh(20,20,1,1,true);b3ShapeDef sd=b3DefaultShapeDef();
	b3CreateMeshShape(ground,&sd,mesh,b3Vec3_one);Human humans[8]={0};
	for(int i=0;i<8;++i)CreateHuman(humans+i,world,(b3Pos){.1f*i,2+.5f*i,-.1f*i},10,.5f,.7f,i,NULL,false);
	PrintWorld("ragdoll-pile",world);Step(world,2);PrintStep("ragdoll-pile-step2",world);
	b3DestroyWorld(world);b3DestroyMesh(mesh);
}

static void Incline(void)
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);
	b3MeshData* mesh=b3CreateGridMesh(4,4,2,1,true);b3ShapeDef sd=b3DefaultShapeDef();
	b3BodyDef bd=b3DefaultBodyDef();bd.position=(b3Pos){-10,2,0};
	bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,-.2f*B3_PI);b3BodyId slope=b3CreateBody(world,&bd);
	b3CreateMeshShape(slope,&sd,mesh,b3Vec3_one);bd=b3DefaultBodyDef();b3BodyId floor=b3CreateBody(world,&bd);
	b3CreateMeshShape(floor,&sd,mesh,(b3Vec3){4,4,4});Human human={0};
	CreateHuman(&human,world,(b3Pos){-12,6,0},10,2,.7f,1,NULL,false);
	PrintWorld("ragdoll-incline",world);float time=0;bool motorized=true;
	for(int i=0;i<123;++i){if(time>2&&motorized){Human_SetJointFrictionTorque(&human,.5f);Human_SetJointSpringHertz(&human,.5f);motorized=false;}time+=1.0f/60.0f;b3World_Step(world,1.0f/60.0f,4);}
	PrintStableStep("ragdoll-incline-step123",world);
	b3DestroyWorld(world);b3DestroyMesh(mesh);
}

int main(void){Box();Mesh();Pile();Incline();return 0;}
