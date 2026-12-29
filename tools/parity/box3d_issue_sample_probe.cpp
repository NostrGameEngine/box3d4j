// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#define TINYOBJLOADER_IMPLEMENTATION
#define TINYOBJLOADER_USE_MAPBOX_EARCUT
#include "tiny_obj_loader.h"

struct b3World;
extern "C" b3World* b3GetWorldFromId(b3WorldId id);
extern "C" uint64_t b3HashWorldState(b3World* world);
extern "C" uint64_t b3HashHullData(const b3HullData* hull);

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

static void Step2(const char* name, b3WorldId world)
{
	b3World_Step(world, 1.0f / 60.0f, 4);
	b3World_Step(world, 1.0f / 60.0f, 4);
	b3Counters c = b3World_GetCounters(world);
	printf("step %s %d %d %d %d\n", name, c.bodyCount, c.shapeCount,
		c.contactCount, c.jointCount);
}

static b3HullData* MakeDumpBox(float x, float y, float z)
{
	b3Vec3 points[8] = {{x,y,z},{-x,y,z},{-x,-y,z},{x,-y,z},
		{x,y,-z},{-x,y,-z},{-x,-y,-z},{x,-y,-z}};
	return b3CreateHull(points, 8, 8);
}

static void AddDumpHull(b3BodyId body, b3HullData* hull)
{
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = 1000.0f;
	sd.baseMaterial.friction = 0.600000024f;
	b3CreateHullShape(body, &sd, hull);
	b3DestroyHull(hull);
}

static void DumpLoader()
{
	b3WorldDef wd = b3DefaultWorldDef(); b3WorldId w = b3CreateWorld(&wd);
	b3World_SetGravity(w, {0,-10,0});
	b3BodyDef bd = b3DefaultBodyDef(); bd.name = "cube"; bd.type = b3_dynamicBody;
	bd.position = {-7.98573353e-7f,.499929696f,-9.86034479e-7f};
	bd.rotation = {{-4.03613463e-8f,.825855613f,4.68083634e-8f},.563881755f};
	bd.linearVelocity = {2.47239775e-8f,-1.7695136e-8f,8.65693384e-9f};
	bd.angularVelocity = {1.73163173e-8f,-4.2026933e-15f,-4.94549042e-8f};
	bd.enableSleep = true; bd.isAwake = true; b3BodyId cube = b3CreateBody(w,&bd);
	AddDumpHull(cube, MakeDumpBox(.5f,.5f,.5f));
	bd = b3DefaultBodyDef(); bd.name = "ground"; bd.position = {0,-1,0}; bd.isAwake = false;
	b3BodyId ground = b3CreateBody(w,&bd); AddDumpHull(ground, MakeDumpBox(15,1,15));
	PrintWorld("issue-dump-loader",w); Step2("issue-dump-loader-step2",w); b3DestroyWorld(w);
}

static void Crash()
{
	b3WorldDef wd=b3DefaultWorldDef(); b3WorldId w=b3CreateWorld(&wd);
	b3BodyDef bd=b3DefaultBodyDef(); bd.position={0,-1,0}; b3BodyId ground=b3CreateBody(w,&bd);
	b3MeshData* mesh=b3CreateGridMesh(20,20,2,0,true); b3ShapeDef sd=b3DefaultShapeDef();
	b3CreateMeshShape(ground,&sd,mesh,b3Vec3_one); b3BoxHull box=b3MakeBoxHull(.5f,.5f,.5f);
	bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position={2,4,0};b3BodyId b1=b3CreateBody(w,&bd);
	b3CreateHullShape(b1,&sd,&box.base);bd.position={-2,4,0};b3BodyId b2=b3CreateBody(w,&bd);
	b3CreateHullShape(b2,&sd,&box.base);PrintWorld("issue-crash",w);
	b3WeldJointDef jd=b3DefaultWeldJointDef();jd.base.bodyIdA=b1;jd.base.bodyIdB=b2;b3CreateWeldJoint(w,&jd);
	PrintWorld("issue-crash-joint",w);Step2("issue-crash-step2",w);b3DestroyWorld(w);b3DestroyMesh(mesh);
}

static void MultiplePrismatic()
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId w=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();
	b3BodyId ground=b3CreateBody(w,&bd);b3ShapeDef sd=b3DefaultShapeDef();b3BoxHull box=b3MakeBoxHull(.5f,.5f,.5f);
	b3PrismaticJointDef jd=b3DefaultPrismaticJointDef();jd.base.bodyIdA=ground;jd.base.localFrameA.p={0,0,0};
	jd.base.localFrameB.p={0,-.6f,0};jd.base.drawScale=2;jd.base.constraintHertz=240;
	jd.lowerTranslation=-6;jd.upperTranslation=6;jd.enableLimit=true;
	for(int i=0;i<6;++i){bd=b3DefaultBodyDef();bd.position={0,.6f+1.2f*i,0};bd.type=b3_dynamicBody;
		b3BodyId body=b3CreateBody(w,&bd);b3CreateHullShape(body,&sd,&box.base);jd.base.bodyIdB=body;
		b3CreatePrismaticJoint(w,&jd);jd.base.bodyIdA=body;jd.base.localFrameA.p={0,.6f,0};}
	PrintWorld("issue-multiple-prismatic",w);Step2("issue-multiple-prismatic-step2",w);b3DestroyWorld(w);
}

static void HullCrash()
{
	b3Vec3 raw[5]={{100,-142.292389f,130.826111f},{99.5354385f,-71.3011093f,130.826111f},
		{99.5930862f,-80.1112213f,-100},{100,-142.292389f,-100},{99.5930862f,-80.1112213f,130.826111f}};
	b3Vec3 points[5];for(int i=0;i<5;++i)points[i]=b3MulSV(.01f,raw[i]);b3HullData* hull=b3CreateHull(points,5,5);
	printf("hull issue-hull-crash %016llx %d %d %08x %08x %08x %08x %08x %08x\n",
		(unsigned long long)(hull?b3HashHullData(hull):0),hull?hull->vertexCount:0,hull?hull->faceCount:0,
		Bits(hull?hull->aabb.lowerBound.x:0),Bits(hull?hull->aabb.lowerBound.y:0),Bits(hull?hull->aabb.lowerBound.z:0),
		Bits(hull?hull->aabb.upperBound.x:0),Bits(hull?hull->aabb.upperBound.y:0),Bits(hull?hull->aabb.upperBound.z:0));
	if(hull)b3DestroyHull(hull);
}

static void AddGround(b3WorldId w)
{
	b3BodyDef bd=b3DefaultBodyDef();bd.position={0,-1,0};b3BodyId body=b3CreateBody(w,&bd);
	b3ShapeDef sd=b3DefaultShapeDef();b3BoxHull box=b3MakeBoxHull(10,1,10);b3CreateHullShape(body,&sd,&box.base);
}

static b3Vec3 Map(float x,float y,float z){return {.01f*x,.01f*z,.01f*y};}
static void AddPointHull(b3BodyId body,b3ShapeDef* sd,b3Vec3* points,int count)
{
	b3HullData* hull=b3CreateHull(points,count,count);b3CreateHullShape(body,sd,hull);b3DestroyHull(hull);
}

static void ConvexJitter()
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId w=b3CreateWorld(&wd);AddGround(w);b3BodyDef bd=b3DefaultBodyDef();
	bd.position=Map(-459.292877f,217.398331f,1.00115335f);bd.position.y+=2;
	bd.rotation={{0,-.707106769f,0},.707106769f};b3BodyId b1=b3CreateBody(w,&bd);b3ShapeDef sd=b3DefaultShapeDef();
	float r1[16][3]={{-44.8770714f,-91.6598053f,-1.92012548f},{-92.5001831f,51.0151291f,15.8006573f},
	{-91.0282211f,-9.44371605f,15.6148796f},{90.2375641f,77.3870087f,15.9356089f},{-85.5353241f,91.3750992f,-1.36629653f},
	{88.9092178f,-87.2975464f,-1.86754704f},{83.7932816f,-89.8572235f,15.4168339f},{87.0243988f,88.9776535f,-1.32423306f},
	{-91.6564941f,-85.4949493f,15.3782759f},{-90.2922516f,-87.2074127f,-1.92012548f},{-87.294487f,89.9510498f,15.9215889f},
	{79.2338104f,89.9690781f,15.972414f},{-91.6744461f,81.0823212f,-1.39959598f},{90.3452759f,-76.445961f,15.4588966f},
	{-87.4021912f,-89.2263107f,15.3677588f},{76.3258057f,92.0059967f,1.82873762f}};
	b3Vec3 p1[16];for(int i=0;i<16;++i)p1[i]=Map(r1[i][0],r1[i][1],r1[i][2]);AddPointHull(b1,&sd,p1,16);
	bd=b3DefaultBodyDef();bd.position=Map(-402.321838f,157.310364f,16.816925f);bd.position.y+=2;
	bd.rotation={{0,-.00152086187f,0},.999998868f};bd.type=b3_dynamicBody;b3BodyId b2=b3CreateBody(w,&bd);
	sd=b3DefaultShapeDef();sd.baseMaterial.rollingResistance=.1f;
	float r2[18][3]={{29.5f,17.1488495f,.175081104f},{29.5f,-17.2990532f,.125f},{29.4840164f,-17.3057766f,24.0200863f},
	{29.4840164f,17.164835f,24.1781254f},{-29.134552f,17.5529804f,.125f},{-29.134552f,17.5529804f,23.7899799f},
	{-29.144104f,16.9679585f,24.375f},{-29.134552f,-17.2990532f,24.375f},{-29.134552f,-17.2990532f,.175081253f},
	{29.0720215f,17.5529785f,.125f},{29.085907f,17.5629406f,23.8120594f},{29.1401348f,-17.2990532f,24.375f},
	{29.1123581f,16.972229f,24.402771f},{29.3944912f,17.2543602f,24.1206398f},{-29.134552f,-17.2990532f,24.075943f},
	{-29.134552f,-16.9722252f,24.402771f},{29.1123619f,-16.9722271f,24.4027729f},{29.5f,17.3429642f,24}};
	b3Vec3 p2[18];for(int i=0;i<18;++i)p2[i]=Map(r2[i][0],r2[i][1],r2[i][2]);AddPointHull(b2,&sd,p2,18);
	PrintWorld("issue-convex-jitter",w);Step2("issue-convex-jitter-step2",w);b3DestroyWorld(w);
}

static void SBoxMover()
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId w=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();
	bd.position={-10,0,-10};b3BodyId terrain=b3CreateBody(w,&bd);b3ShapeDef sd=b3DefaultShapeDef();
	b3HeightFieldData* height=b3CreateGrid(40,40,{.5f,1,.5f},false);b3CreateHeightFieldShape(terrain,&sd,height);
	b3MeshData* grid=b3CreateGridMesh(40,40,.5f,1,true);bd=b3DefaultBodyDef();b3BodyId platform=b3CreateBody(w,&bd);
	b3MeshData* box=b3CreatePlatformMesh({0,.5f,0},1,2,5);b3CreateMeshShape(platform,&sd,box,b3Vec3_one);
	bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position={0,3.5f,0};bd.motionLocks.angularX=true;
	bd.motionLocks.angularY=true;bd.motionLocks.angularZ=true;bd.enableContactRecycling=false;b3BodyId mover=b3CreateBody(w,&bd);
	b3BoxHull hull=b3MakeBoxHull(.25f,1,.25f);b3CreateHullShape(mover,&sd,&hull.base);
	PrintWorld("issue-sbox-mover",w);Step2("issue-sbox-mover-step2",w);b3DestroyWorld(w);
	b3DestroyMesh(box);b3DestroyHeightField(height);b3DestroyMesh(grid);
}

struct TempMesh{std::vector<b3Vec3> vertices;std::vector<int32_t> indices;std::vector<uint8_t> materials;};
static b3MeshData* LoadBuilding(const std::string& path)
{
	tinyobj::ObjReaderConfig config;config.triangulate=true;tinyobj::ObjReader reader;
	if(!reader.ParseFromFile(path,config)){fprintf(stderr,"cannot load %s\n",path.c_str());exit(3);}TempMesh temp;
	const auto& a=reader.GetAttrib();temp.vertices.resize(a.vertices.size()/3);
	for(size_t i=0;i<temp.vertices.size();++i)temp.vertices[i]={a.vertices[3*i],a.vertices[3*i+1],a.vertices[3*i+2]};
	for(const auto& shape:reader.GetShapes())for(const auto& index:shape.mesh.indices)temp.indices.push_back(index.vertex_index);
	temp.materials.resize(temp.indices.size()/3);for(size_t i=0;i<temp.materials.size();++i)temp.materials[i]=uint8_t(i%3);
	b3MeshDef def={};def.vertices=temp.vertices.data();def.vertexCount=(int)temp.vertices.size();def.indices=temp.indices.data();
	def.triangleCount=(int)temp.indices.size()/3;def.materialIndices=temp.materials.data();def.identifyEdges=true;
	def.weldVertices=true;def.weldTolerance=.002f;return b3CreateMesh(&def,nullptr,0);
}

static void CapsuleMesh(const std::string& path)
{
	b3WorldDef wd=b3DefaultWorldDef();b3WorldId w=b3CreateWorld(&wd);b3BodyDef bd=b3DefaultBodyDef();
	b3BodyId ground=b3CreateBody(w,&bd);b3ShapeDef sd=b3DefaultShapeDef();b3BoxHull groundHull=b3MakeBoxHull(50,.1f,50);
	b3CreateHullShape(ground,&sd,&groundHull.base);b3MeshData* building=LoadBuilding(path);bd=b3DefaultBodyDef();bd.position={0,.1f,0};
	b3BodyId buildingBody=b3CreateBody(w,&bd);b3CreateMeshShape(buildingBody,&sd,building,b3Vec3_one);
	bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;bd.position={0,4,10};bd.motionLocks.angularX=true;bd.motionLocks.angularY=true;
	bd.motionLocks.angularZ=true;bd.enableSleep=false;bd.enableContactRecycling=false;b3BodyId capsuleBody=b3CreateBody(w,&bd);
	sd=b3DefaultShapeDef();sd.baseMaterial.friction=.3f;sd.baseMaterial.customColor=b3_colorMagenta;
	b3Capsule capsule={{0,-.5f,0},{0,.5f,0},.3f};b3CreateCapsuleShape(capsuleBody,&sd,&capsule);
	PrintWorld("issue-capsule-mesh",w);Step2("issue-capsule-mesh-step2",w);b3DestroyWorld(w);b3DestroyMesh(building);
}

int main(int argc,char** argv)
{
	setbuf(stdout,nullptr);if(argc!=2)return 2;DumpLoader();Crash();MultiplePrismatic();HullCrash();ConvexJitter();SBoxMover();CapsuleMesh(argv[1]);return 0;
}
