// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>
#include "utils.h"

#include <cstdint>
#include <cstdio>
#include <cstring>

struct b3World;
extern "C" b3World* b3GetWorldFromId(b3WorldId id);
extern "C" uint64_t b3HashWorldState(b3World* world);

static uint32_t Bits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void PrintWorld(const char* name, b3WorldId world)
{
	b3Counters c = b3World_GetCounters(world);
	b3AABB a = b3World_GetBounds(world);
	printf("world %s %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x\n", name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)), c.bodyCount,
		c.shapeCount, c.contactCount, c.jointCount, Bits(a.lowerBound.x), Bits(a.lowerBound.y),
		Bits(a.lowerBound.z), Bits(a.upperBound.x), Bits(a.upperBound.y), Bits(a.upperBound.z));
}

struct CastContext
{
	b3Pos point = {};
	b3Vec3 normal = {};
	float fraction = 0.0f;
	int count = 0;
	bool initialOverlap = false;
};

static float Closest(b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
	uint64_t, int, int, void* value)
{
	CastContext* context = static_cast<CastContext*>(value);
	if (context->initialOverlap == false && fraction == 0.0f)
	{
		return -1.0f;
	}
	intptr_t ignore = intptr_t(b3Shape_GetUserData(shapeId));
	if (ignore == 1)
	{
		return -1.0f;
	}
	context->point = point;
	context->normal = normal;
	context->fraction = fraction;
	context->count = 1;
	return fraction;
}

static void CastWorldSetup()
{
	b3WorldDef wd = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&wd);
	b3Sphere sphere = {b3Vec3_zero, 0.9f};
	b3ShapeDef sd = b3DefaultShapeDef();
	b3BodyDef bd = b3DefaultBodyDef();
	bd.gravityScale = 0.0f;
	g_randomSeed = RAND_SEED;
	for (int index = 0; index < 10; ++index)
	{
		if (index % 3 == 0) bd.type = b3_kinematicBody;
		else if (index % 2 == 0) bd.type = b3_dynamicBody;
		else bd.type = b3_staticBody;
		bd.position = b3OffsetPos(b3Pos_zero, RandomVec3Uniform(-20.0f, 20.0f));
		b3Vec3 axis = b3Normalize(RandomVec3Uniform(-1.0f, 1.0f));
		bd.rotation = b3MakeQuatFromAxisAngle(axis, RandomFloatRange(-B3_PI, B3_PI));
		b3BodyId body = b3CreateBody(world, &bd);
		sd.userData = (void*)(intptr_t)(((index & 7) == 7) ? 1 : 0);
		sd.baseMaterial.userMaterialId = 11;
		b3CreateSphereShape(body, &sd, &sphere);
	}
	PrintWorld("collision-cast-world-spheres", world);
	b3DestroyWorld(world);
}

static void MeshScale()
{
	b3WorldDef wd = b3DefaultWorldDef(); b3WorldId world = b3CreateWorld(&wd);
	b3MeshData* mesh = b3CreateBoxMesh({0,0,0}, {.5f,.5f,.5f}, true);
	b3BodyDef bd = b3DefaultBodyDef(); b3BodyId body = b3CreateBody(world, &bd);
	b3ShapeDef sd = b3DefaultShapeDef(); b3CreateMeshShape(body, &sd, mesh, b3Vec3_one);
	PrintWorld("collision-mesh-scale", world);
	CastContext context = {}; b3Vec3 center = b3Vec3_zero;
	b3ShapeProxy proxy = {&center, 1, .25f};
	b3World_CastShape(world, {-2,0,0}, &proxy, {4,0,0}, b3DefaultQueryFilter(), Closest, &context);
	printf("cast mesh-scale %d %08x %08x %08x %08x %08x %08x %08x\n", context.count,
		Bits(context.fraction), Bits(context.point.x), Bits(context.point.y), Bits(context.point.z),
		Bits(context.normal.x), Bits(context.normal.y), Bits(context.normal.z));
	b3DestroyWorld(world); b3DestroyMesh(mesh);
}

static void ShapeCastSetup()
{
	b3WorldDef wd = b3DefaultWorldDef(); b3WorldId world = b3CreateWorld(&wd);
	b3BoxHull box = b3MakeBoxHull(.6f,.6f,.6f); b3MeshData* mesh = b3CreateTorusMesh(10,12,.65f,.35f);
	b3ShapeDef sd = b3DefaultShapeDef();
	for (int index = 0; index < 3; ++index)
	{
		b3BodyDef bd = b3DefaultBodyDef(); bd.position = {-6,3+2.0f*index,0};
		bd.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX,.5f*B3_PI); b3BodyId body=b3CreateBody(world,&bd);
		b3Sphere sphere={b3Vec3_zero,.9f};b3CreateSphereShape(body,&sd,&sphere);
		bd=b3DefaultBodyDef();bd.position={-2,3+2.0f*index,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.25f*B3_PI);
		body=b3CreateBody(world,&bd);b3Capsule capsule={{-.5f,0,0},{.5f,0,0},.7f};b3CreateCapsuleShape(body,&sd,&capsule);
		bd=b3DefaultBodyDef();bd.position={2,3+2.0f*index,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.25f*B3_PI);
		body=b3CreateBody(world,&bd);b3CreateHullShape(body,&sd,&box.base);
		bd=b3DefaultBodyDef();bd.position={6,3+2.0f*index,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisX,.5f*B3_PI);
		body=b3CreateBody(world,&bd);b3CreateMeshShape(body,&sd,mesh,b3Vec3_one);
	}
	PrintWorld("collision-shape-cast",world);b3DestroyWorld(world);b3DestroyMesh(mesh);
}

static void OverlapWorldSetup()
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);b3World_SetGravity(world,b3Vec3_zero);
	b3BoxHull box=b3MakeBoxHull(.6f,.6f,.6f);b3MeshData* mesh=b3CreateTorusMesh(10,12,.65f,.35f);
	b3HeightFieldData* hf=b3CreateWave(10,10,.2f*b3Vec3_one,.03f,.09f,false);b3ShapeDef sd=b3DefaultShapeDef();
	for(int index=0;index<3;++index){b3BodyType type=b3BodyType(index);b3BodyDef bd=b3DefaultBodyDef();
		bd.type=type;bd.position={-6,3+2.0f*index,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisX,.5f*B3_PI);
		b3BodyId body=b3CreateBody(world,&bd);b3Sphere sphere={b3Vec3_zero,.8f};b3CreateSphereShape(body,&sd,&sphere);
		bd.type=type;bd.position={-3,3+2.0f*index,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,.25f*B3_PI);
		body=b3CreateBody(world,&bd);b3Capsule capsule={{-.5f,0,0},{.5f,0,0},.5f};b3CreateCapsuleShape(body,&sd,&capsule);
		bd.type=type;bd.position={0,3+2.0f*index,0};body=b3CreateBody(world,&bd);b3CreateHullShape(body,&sd,&box.base);
		bd.type=type;bd.position={3,3+2.0f*index,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisX,.5f*B3_PI);
		body=b3CreateBody(world,&bd);b3CreateMeshShape(body,&sd,mesh,{-.5f,1.5f,-1});
		bd.type=b3_staticBody;bd.position={5,2+2.0f*index,0};bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisX,-.5f*B3_PI);
		body=b3CreateBody(world,&bd);b3CreateHeightFieldShape(body,&sd,hf);}
	PrintWorld("collision-overlap-world",world);b3DestroyWorld(world);b3DestroyHeightField(hf);b3DestroyMesh(mesh);
}

static void LongRaySetup()
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);b3World_SetGravity(world,b3Vec3_zero);
	b3HullData* hull=b3CreateRock(1);b3MeshData* mesh=b3CreateWaveMesh(8,8,.5f,.25f,.2f,.2f);
	b3Vec3 scale=.5f*b3Vec3_one;b3HeightFieldData* hf=b3CreateWave(9,9,scale,.08f,.16f,false);
	b3Pos target[5];for(int i=0;i<5;++i)target[i]={(i-2)*5.0f,2.5f,0};b3ShapeDef sd=b3DefaultShapeDef();
	b3BodyDef bd=b3DefaultBodyDef();bd.position.x=target[0].x;b3BodyId body=b3CreateBody(world,&bd);
	b3Sphere sphere={b3Vec3_zero,1};b3CreateSphereShape(body,&sd,&sphere);
	bd=b3DefaultBodyDef();bd.position.x=target[1].x;body=b3CreateBody(world,&bd);b3Capsule capsule={{-1,0,0},{1,0,0},.7f};b3CreateCapsuleShape(body,&sd,&capsule);
	bd=b3DefaultBodyDef();bd.position.x=target[2].x;body=b3CreateBody(world,&bd);b3CreateHullShape(body,&sd,hull);
	bd=b3DefaultBodyDef();bd.position.x=target[3].x;body=b3CreateBody(world,&bd);b3CreateMeshShape(body,&sd,mesh,b3Vec3_one);
	bd=b3DefaultBodyDef();bd.position={target[4].x-2,0,-2};body=b3CreateBody(world,&bd);b3CreateHeightFieldShape(body,&sd,hf);
	PrintWorld("collision-long-ray-cast",world);b3DestroyWorld(world);b3DestroyHull(hull);b3DestroyMesh(mesh);b3DestroyHeightField(hf);
}

static void InitialOverlap()
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId world=b3CreateWorld(&wd);int indices[]={0,1,2,2,3,0};
	b3Vec3 vertices[]={{-.5f,.5f,.5f},{-.5f,.5f,-.5f},{-.5f,-.5f,-.5f},{-.5f,-.5f,.5f}};
	b3MeshDef md={};md.triangleCount=2;md.indices=indices;md.vertexCount=4;md.vertices=vertices;md.useMedianSplit=false;
	b3MeshData* mesh=b3CreateMesh(&md,nullptr,0);b3BodyDef bd=b3DefaultBodyDef();
	bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisZ,10*B3_DEG_TO_RAD);b3BodyId body=b3CreateBody(world,&bd);
	b3ShapeDef sd=b3DefaultShapeDef();b3CreateMeshShape(body,&sd,mesh,4*b3Vec3_one);PrintWorld("collision-initial-overlap",world);
	b3Capsule capsule={{-2.1f,-.8f,.95f},{-2.1f,.2f,.95f},.25f};b3ShapeProxy proxy={&capsule.center1,2,capsule.radius};
	CastContext context={};context.initialOverlap=true;b3World_CastShape(world,b3Pos_zero,&proxy,b3Vec3_zero,b3DefaultQueryFilter(),Closest,&context);
	printf("cast initial-overlap %d %08x %08x %08x %08x %08x %08x %08x\n",context.count,Bits(context.fraction),
		Bits(context.point.x),Bits(context.point.y),Bits(context.point.z),Bits(context.normal.x),Bits(context.normal.y),Bits(context.normal.z));
	b3DestroyWorld(world);b3DestroyMesh(mesh);
}

static void ShapeCastDebug()
{
	float scale=.01f;b3Vec3 a[3]={{0,0,0},{0,-6400,0},{6400,0,22.609375f}};for(auto& p:a)p=scale*p;
	b3Vec3 origin=a[0];for(auto& p:a)p-=origin;b3Capsule capsule={scale*b3Vec3{43616.2109375f,-100213,132631.8125f},
		scale*b3Vec3{342231.96875f,359711.6875f,132631.8125f},scale};
	b3ShapeCastPairInput input;input.proxyA={a,3,0};input.proxyB={&capsule.center1,2,capsule.radius};
	input.transform={scale*b3Vec3{-115200,-19200,-202755}-origin,b3Quat_identity};input.translationB=scale*b3Vec3{.008614914f,0,72267.1171875f};
	input.maxFraction=.970617533f;input.canEncroach=false;b3CastOutput o=b3ShapeCast(&input);
	printf("shape-cast-debug %d %08x %08x %08x %08x %08x %08x %08x %d\n",o.hit?1:0,Bits(o.fraction),Bits(o.point.x),Bits(o.point.y),Bits(o.point.z),Bits(o.normal.x),Bits(o.normal.y),Bits(o.normal.z),o.iterations);
}

static void DistanceDebug()
{
	b3BoxHull a=b3MakeBoxHull(40,1,40);b3BoxHull b=b3MakeTransformedBoxHull(.5f,10,.5f,{{0,10,0},b3Quat_identity});
	b3WorldTransform xa=b3WorldTransform_identity; b3WorldTransform xb={{-1.64657831e-6f,1.00989532471f,0},{{0,0,.004947796f},.999987781f}};
	b3DistanceInput input;input.proxyA={a.boxPoints,8,0};input.proxyB={b.boxPoints,8,0};input.transform=b3InvMulWorldTransforms(xa,xb);input.useRadii=false;
	b3SimplexCache cache={};b3Simplex simplexes[32]={};b3DistanceOutput o=b3ShapeDistance(&input,&cache,simplexes,32);
	printf("distance-debug %08x %08x %08x %08x %08x %08x %08x %08x %d %d\n",Bits(o.distance),Bits(o.pointA.x),Bits(o.pointA.y),Bits(o.pointA.z),Bits(o.pointB.x),Bits(o.pointB.y),Bits(o.pointB.z),Bits(o.normal.y),o.iterations,o.simplexCount);
}

static void ShapeDistance()
{
	b3Vec3 triangle[3]={{-1.5f,0,0},{1.5f,0,0},{0,0,2}};b3BoxHull box=b3MakeBoxHull(.125f,.25f,.5f);
	b3DistanceInput input;input.proxyA={triangle,3,0};input.proxyB={box.boxPoints,8,0};
	input.transform={{0,1,0},b3Quat_identity};input.useRadii=false;b3SimplexCache cache={};b3Simplex simplexes[20]={};
	b3DistanceOutput o=b3ShapeDistance(&input,&cache,simplexes,20);
	printf("shape-distance %08x %08x %08x %08x %08x %08x %08x %08x %d %d %d\n",Bits(o.distance),Bits(o.pointA.x),Bits(o.pointA.y),Bits(o.pointA.z),Bits(o.pointB.x),Bits(o.pointB.y),Bits(o.pointB.z),Bits(o.normal.y),o.iterations,o.simplexCount,cache.count);
}

static void TimeOfImpact()
{
	b3Vec3 triangle[3]={{-4,0,-4},{-4,0,-8},{-8,0,-8}};b3Capsule capsule={{0,-.2f,0},{0,.2f,0},.02f};
	b3TOIInput input={};input.proxyA={triangle,3,0};input.proxyB={&capsule.center1,2,capsule.radius};
	input.sweepA.q1.s=1;input.sweepA.q2.s=1;input.sweepB.c1={-4.06512070f,.101333618f,-7.87591267f};
	input.sweepB.c2={-4.15895557f,.0356027633f,-7.69682646f};input.sweepB.q1={{-.860495985f,-.272824734f,.0724888667f},.424097389f};
	input.sweepB.q2={{-.604184389f,-.424355596f,.0457959622f},.672894001f};input.maxFraction=1;
	b3TOIOutput o=b3TimeOfImpact(&input);printf("time-of-impact %d %08x %08x %08x %08x %08x %08x %08x %d %d %d\n",
		o.state,Bits(o.fraction),Bits(o.point.x),Bits(o.point.y),Bits(o.point.z),Bits(o.normal.x),Bits(o.normal.y),Bits(o.normal.z),o.distanceIterations,o.pushBackIterations,o.rootIterations);
}

int main()
{
	setbuf(stdout,nullptr);CastWorldSetup();MeshScale();ShapeCastSetup();OverlapWorldSetup();LongRaySetup();InitialOverlap();ShapeCastDebug();DistanceDebug();ShapeDistance();TimeOfImpact();return 0;
}
