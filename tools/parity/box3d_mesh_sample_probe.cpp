// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>
#include "human.h"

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

struct TempMesh
{
	std::vector<b3Vec3> vertices;
	std::vector<int32_t> indices;
	std::vector<uint8_t> materials;
};

static uint32_t Bits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void PrintWorld(const char* name, b3WorldId worldId)
{
	b3Counters c = b3World_GetCounters(worldId);
	b3AABB a = b3World_GetBounds(worldId);
	printf("world %s %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x\n", name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(worldId)), c.bodyCount,
		c.shapeCount, c.contactCount, c.jointCount, Bits(a.lowerBound.x),
		Bits(a.lowerBound.y), Bits(a.lowerBound.z), Bits(a.upperBound.x),
		Bits(a.upperBound.y), Bits(a.upperBound.z));
}

static void Step2(const char* name, b3WorldId worldId)
{
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	b3Counters c = b3World_GetCounters(worldId);
	printf("step %s %016llx %d %d %d %d\n", name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(worldId)), c.bodyCount,
		c.shapeCount, c.contactCount, c.jointCount);
}

static TempMesh LoadTemp(const char* path, float scale, bool zUp)
{
	tinyobj::ObjReaderConfig config;
	config.triangulate = true;
	tinyobj::ObjReader reader;
	if (!reader.ParseFromFile(path, config))
	{
		fprintf(stderr, "cannot load %s: %s\n", path, reader.Error().c_str());
		exit(3);
	}
	TempMesh result;
	const tinyobj::attrib_t& a = reader.GetAttrib();
	result.vertices.resize(a.vertices.size() / 3);
	for (size_t i = 0; i < result.vertices.size(); ++i)
	{
		b3Vec3 v = {a.vertices[3 * i], a.vertices[3 * i + 1], a.vertices[3 * i + 2]};
		result.vertices[i] = zUp ? b3Vec3{scale * v.y, scale * v.z, scale * v.x}
			: b3MulSV(scale, v);
	}
	for (const tinyobj::shape_t& shape : reader.GetShapes())
	{
		for (const tinyobj::index_t& index : shape.mesh.indices)
		{
			result.indices.push_back(index.vertex_index);
		}
	}
	result.materials.resize(result.indices.size() / 3);
	for (size_t i = 0; i < result.materials.size(); ++i) result.materials[i] = uint8_t(i % 3);
	return result;
}

static b3MeshData* MakeMesh(TempMesh& source, bool median, bool edges,
	bool weld, float tolerance, int* degenerates = nullptr, int capacity = 0)
{
	b3MeshDef def = {};
	def.vertices = source.vertices.data();
	def.vertexCount = (int)source.vertices.size();
	def.indices = source.indices.data();
	def.triangleCount = (int)source.indices.size() / 3;
	def.materialIndices = source.materials.data();
	def.useMedianSplit = median;
	def.identifyEdges = edges;
	def.weldVertices = weld;
	def.weldTolerance = tolerance;
	return b3CreateMesh(&def, degenerates, capacity);
}

static void PrintMesh(const char* name, const b3MeshData* mesh)
{
	printf("mesh %s %016llx %d %d %d %d %d %d %d %08x %08x %08x %08x %08x %08x %08x\n",
		name, (unsigned long long)mesh->hash, mesh->byteCount, mesh->vertexCount, mesh->triangleCount,
		mesh->materialCount, mesh->nodeCount, b3GetHeight(mesh), mesh->degenerateCount,
		Bits(mesh->surfaceArea), Bits(mesh->bounds.lowerBound.x), Bits(mesh->bounds.lowerBound.y),
		Bits(mesh->bounds.lowerBound.z), Bits(mesh->bounds.upperBound.x),
		Bits(mesh->bounds.upperBound.y), Bits(mesh->bounds.upperBound.z));
}

static b3BodyId AddGround(b3WorldId world, float extent)
{
	b3BodyDef bd = b3DefaultBodyDef();
	bd.position = {0.0f, -1.0f, 0.0f};
	b3BodyId body = b3CreateBody(world, &bd);
	b3BoxHull box = b3MakeBoxHull(extent, 1.0f, extent);
	b3ShapeDef sd = b3DefaultShapeDef();
	b3CreateHullShape(body, &sd, &box.base);
	return body;
}

static b3BodyId SpawnBig(b3WorldId world, int type, b3HullData* cylinder)
{
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.position = {0.5f, 0.0f, 0.0f};
	b3BodyId body = b3CreateBody(world, &bd);
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.baseMaterial.rollingResistance = 0.05f;
	if (type == 0)
	{
		b3Sphere s = {b3Vec3_zero, 0.5f}; b3CreateSphereShape(body, &sd, &s);
	}
	else if (type == 1)
	{
		b3SurfaceMaterial m = b3DefaultSurfaceMaterial(); m.rollingResistance = 0.1f;
		sd.materials = &m; sd.materialCount = 1;
		b3Capsule c = {{0,0,1.276f},{0,0,0.476f},0.15f}; b3CreateCapsuleShape(body,&sd,&c);
	}
	else if (type == 2)
	{
		b3BoxHull box = b3MakeBoxHull(0.5f,0.5f,0.5f); b3CreateHullShape(body,&sd,&box.base);
	}
	else b3CreateHullShape(body, &sd, cylinder);
	return body;
}

static void BigBox()
{
	b3WorldDef wd = b3DefaultWorldDef(); b3WorldId w = b3CreateWorld(&wd);
	b3BodyDef bd = b3DefaultBodyDef(); b3BodyId ground = b3CreateBody(w, &bd);
	b3MeshData* mesh = b3CreateBoxMesh({0,-1,0}, {50,1,50}, true);
	b3ShapeDef sd = b3DefaultShapeDef(); sd.baseMaterial.friction = 0.5f;
	b3Vec3 scale = b3Vec3_one;
	b3ShapeId meshShape = b3CreateMeshShape(ground, &sd, mesh, scale);
	b3HullData* cylinder = b3CreateCylinder(0.3f,0.15f,0,32);
	b3BodyId dynamic = SpawnBig(w, 3, cylinder);
	PrintWorld("big-box", w); Step2("big-box-step2", w);
	scale = {-1.5f,1,0.5f}; b3Shape_SetMesh(meshShape, mesh, scale);
	b3DestroyBody(dynamic); dynamic = SpawnBig(w, 1, cylinder);
	PrintWorld("big-box-mutated", w);
	b3DestroyWorld(w); b3DestroyHull(cylinder); b3DestroyMesh(mesh);
}

static b3BodyId SpawnBox(b3WorldId world, int type, b3HullData* cylinder)
{
	b3BodyDef bd = b3DefaultBodyDef(); bd.type = b3_dynamicBody;
	bd.position = {0.0f, type == 3 ? 1.0f : 1.5f, 0.0f};
	b3BodyId body = b3CreateBody(world, &bd); b3ShapeDef sd = b3DefaultShapeDef();
	if (type == 0) { b3Sphere s = {b3Vec3_zero,.5f}; b3CreateSphereShape(body,&sd,&s); }
	else if (type == 1) { b3Capsule c={{-.5f,0,0},{.5f,0,0},.1f}; b3CreateCapsuleShape(body,&sd,&c); }
	else if (type == 2) { b3BoxHull b=b3MakeBoxHull(.5f,.5f,.5f); b3CreateHullShape(body,&sd,&b.base); }
	else b3CreateHullShape(body,&sd,cylinder);
	return body;
}

static void Box()
{
	b3WorldDef wd=b3DefaultWorldDef(); b3WorldId w=b3CreateWorld(&wd); AddGround(w,20);
	b3BodyDef bd=b3DefaultBodyDef(); bd.position={0,-1,0};
	bd.rotation=b3MakeQuatFromAxisAngle(b3Vec3_axisY,.25f*B3_PI);
	b3BodyId ground=b3CreateBody(w,&bd); b3MeshData* mesh=b3CreateBoxMesh({0,1,0},{1,1,1},true);
	b3ShapeDef sd=b3DefaultShapeDef(); b3Vec3 scale=b3Vec3_one;
	b3ShapeId meshShape=b3CreateMeshShape(ground,&sd,mesh,scale);
	b3HullData* cylinder=b3CreateCylinder(1,.75f,0,8); b3BodyId dynamic=SpawnBox(w,2,cylinder);
	PrintWorld("box",w); Step2("box-step2",w);
	scale={-1,1,1.5f}; b3Shape_SetMesh(meshShape,mesh,scale);
	b3DestroyBody(dynamic); dynamic=SpawnBox(w,0,cylinder); PrintWorld("box-mutated",w);
	b3DestroyWorld(w); b3DestroyHull(cylinder); b3DestroyMesh(mesh);
}

static void Viewer(const std::string& root)
{
	TempMesh a=LoadTemp((root+"/voxel_mesh_01.obj").c_str(),.01f,true);
	int deg[64]={}; b3MeshData* mesh=MakeMesh(a,true,true,true,.0015f,deg,64);
	PrintMesh("viewer-default",mesh); b3DestroyMesh(mesh);
	TempMesh b=LoadTemp((root+"/voxel_mesh_02.obj").c_str(),.01f,true);
	mesh=MakeMesh(b,false,false,false,.002f,deg,64);
	PrintMesh("viewer-mutated",mesh); b3DestroyMesh(mesh);
	int total=0;
	for(int i=1;i<=4;++i)
	{
		char name[64]; snprintf(name,sizeof(name),"/voxel_mesh_%02d.obj",i);
		TempMesh t=LoadTemp((root+name).c_str(),.01f,true);
		mesh=MakeMesh(t,true,false,true,.0015f); total+=mesh->triangleCount; b3DestroyMesh(mesh);
	}
	printf("benchmark %d 4\n",total);
}

static void Voxel(const std::string& root)
{
	b3WorldDef wd=b3DefaultWorldDef(); b3WorldId w=b3CreateWorld(&wd);
	b3Pos origin={5000,3500,-7000}; b3BodyDef bd=b3DefaultBodyDef(); bd.name="ground"; bd.position=origin;
	b3BodyId ground=b3CreateBody(w,&bd);
	TempMesh temp=LoadTemp((root+"/collision_mesh_01.obj").c_str(),.01f,true);
	b3MeshData* mesh=MakeMesh(temp,true,true,true,.002f);
	b3ShapeDef sd=b3DefaultShapeDef(); b3CreateMeshShape(ground,&sd,mesh,b3Vec3_one);
	b3Vec3 p[16]={{-3.13548756f,3.81141949f,237.289047f},{-16.2333279f,-23.4977913f,235.486603f},
	{-13.8834839f,6.20244455f,23.7760544f},{14.0794125f,4.63170528f,24.9530792f},
	{3.98322797f,-16.4192238f,236.704071f},{-23.3520412f,-3.26714420f,236.071594f},
	{13.4517860f,-6.94963741f,24.4085312f},{-5.24953651f,13.9316301f,24.5058060f},
	{-4.65071201f,-24.1484108f,235.974121f},{-14.5111103f,-5.37889385f,23.2315063f},
	{6.33307076f,13.2810068f,24.9935150f},{4.81784487f,-14.6788225f,23.6787796f},
	{-14.7180958f,4.46204281f,236.801331f},{-23.9796677f,-14.8484812f,235.527039f},
	{4.61085415f,-4.83788204f,237.248611f},{-6.76476669f,-14.0281992f,23.1910706f}};
	for(int i=0;i<16;++i) p[i]=b3MulSV(.01f,b3Vec3{p[i].y,p[i].z,p[i].x});
	b3HullData* hull=b3CreateHull(p,16,16); bd=b3DefaultBodyDef(); bd.name="cylinder";
	bd.type=b3_dynamicBody; bd.position={5020.27734f,3506.22559f,-6986.48584f};
	bd.rotation={{.664546967f,.669287264f,.135021493f},.303646326f};
	b3BodyId body=b3CreateBody(w,&bd); sd=b3DefaultShapeDef(); sd.baseMaterial.rollingResistance=.1f;
	b3CreateHullShape(body,&sd,hull); b3DestroyHull(hull);
	PrintWorld("voxel",w); Step2("voxel-step2",w);
	b3DestroyWorld(w); b3DestroyMesh(mesh);
}

static void Hollow()
{
	b3WorldDef wd=b3DefaultWorldDef(); b3WorldId w=b3CreateWorld(&wd);
	b3BodyDef bd=b3DefaultBodyDef(); b3BodyId ground=b3CreateBody(w,&bd);
	b3MeshData* mesh=b3CreateHollowBoxMesh({0,0,0},{10,10,10}); b3ShapeDef sd=b3DefaultShapeDef();
	b3CreateMeshShape(ground,&sd,mesh,b3Vec3_one); bd=b3DefaultBodyDef(); bd.type=b3_dynamicBody;
	bd.gravityScale=0; bd.enableSleep=false; b3HullData* cylinder=b3CreateCylinder(1,.25f,0,8);
	b3Pos cp[6]={{0,-10.2f,0},{0,9.2f,0},{-9.8f,0,0},{9.8f,0,0},{0,0,-9.8f},{0,0,9.8f}};
	for(int i=0;i<6;++i){bd.position=cp[i];b3BodyId b=b3CreateBody(w,&bd);b3CreateHullShape(b,&sd,cylinder);} b3DestroyHull(cylinder);
	b3Capsule cap={{0,0,0},{0,1,0},.25f}; b3Pos pp[8]={{0,-10.2f,2},{0,9.2f,2},{0,-9.9f,4},{0,8.9f,4},
	{-9.8f,2,0},{9.8f,2,0},{0,2,-9.8f},{0,2,9.8f}};
	for(int i=0;i<8;++i){bd.position=pp[i];b3BodyId b=b3CreateBody(w,&bd);b3CreateCapsuleShape(b,&sd,&cap);}
	PrintWorld("hollow",w); Step2("hollow-step2",w); b3DestroyWorld(w); b3DestroyMesh(mesh);
}

static void Reflection(const std::string& root)
{
	b3WorldDef wd=b3DefaultWorldDef(); b3WorldId w=b3CreateWorld(&wd);
	b3BodyDef bd=b3DefaultBodyDef(); b3ShapeDef sd=b3DefaultShapeDef();
	b3BodyId gridBody=b3CreateBody(w,&bd); b3MeshData* grid=b3CreateGridMesh(20,20,2,2,true);
	b3CreateMeshShape(gridBody,&sd,grid,b3Vec3_one);
	TempMesh temp=LoadTemp((root+"/building.obj").c_str(),1,false);
	b3MeshData* building=MakeMesh(temp,false,true,true,.002f);
	b3SurfaceMaterial materials[3]={b3DefaultSurfaceMaterial(),b3DefaultSurfaceMaterial(),b3DefaultSurfaceMaterial()};
	materials[0].friction=.6f; materials[1].friction=0; materials[1].restitution=.95f; materials[1].userMaterialId=1;
	materials[2].friction=.2f; materials[2].restitution=.2f; materials[2].userMaterialId=2;
	b3ShapeDef ms=b3DefaultShapeDef(); ms.materials=materials; ms.materialCount=3;
	bd.position={-10,0,0}; b3BodyId left=b3CreateBody(w,&bd); b3CreateMeshShape(left,&ms,building,b3Vec3_one);
	b3Vec3 scale={-1,1,1}; bd.position={10,0,0}; b3BodyId right=b3CreateBody(w,&bd);
	b3ShapeId reflected=b3CreateMeshShape(right,&ms,building,scale);
	bd.type=b3_dynamicBody; bd.position={6,15,0}; b3BodyId sphereBody=b3CreateBody(w,&bd);
	b3Sphere sphere={b3Vec3_zero,.5f}; sd.baseMaterial.rollingResistance=.2f; sd.baseMaterial.userMaterialId=42;
	b3CreateSphereShape(sphereBody,&sd,&sphere); bd.position={9,15,0}; b3BodyId capsuleBody=b3CreateBody(w,&bd);
	b3Capsule capsule={{-.5f,.5f,0},{.5f,0,0},.25f}; sd.baseMaterial.userMaterialId=11; b3CreateCapsuleShape(capsuleBody,&sd,&capsule);
	bd.position={12,15,0}; b3BodyId hullBody=b3CreateBody(w,&bd); b3BoxHull box=b3MakeBoxHull(.25f,.5f,.75f);
	sd.baseMaterial.userMaterialId=555; b3CreateHullShape(hullBody,&sd,&box.base);
	Human humans[20]={}; for(int i=0;i<20;++i) CreateHuman(humans+i,w,{-14+1.5f*i,8,0},5,1,.7f,i,nullptr,false);
	PrintWorld("reflection",w);
	scale={1,-1,1}; b3Shape_SetMesh(reflected,building,scale); PrintWorld("reflection-mutated",w);
	Step2("reflection-step2",w);
	for(int i=0;i<20;++i) DestroyHuman(humans+i);
	b3DestroyWorld(w); b3DestroyMesh(grid); b3DestroyMesh(building);
}

int main(int argc, char** argv)
{
	if(argc!=2) return 2; std::string root=argv[1];
	BigBox(); Box(); Viewer(root); Voxel(root); Hollow(); Reflection(root); return 0;
}
