// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#define TINYOBJLOADER_IMPLEMENTATION
#define TINYOBJLOADER_USE_MAPBOX_EARCUT
#include "tiny_obj_loader.h"

struct b3World;
extern "C" b3World* b3GetWorldFromId(b3WorldId id);
extern "C" uint64_t b3HashWorldState(b3World* world);

static uint32_t FloatBits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static void Print(const char* name, b3WorldId world)
{
	b3Counters counters = b3World_GetCounters(world);
	b3AABB bounds = b3World_GetBounds(world);
	printf("%s %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x\n", name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)),
		counters.bodyCount, counters.shapeCount, counters.contactCount, counters.jointCount,
		FloatBits(bounds.lowerBound.x), FloatBits(bounds.lowerBound.y), FloatBits(bounds.lowerBound.z),
		FloatBits(bounds.upperBound.x), FloatBits(bounds.upperBound.y), FloatBits(bounds.upperBound.z));
}

static b3MeshData* LoadMesh(const char* path)
{
	tinyobj::ObjReaderConfig config;
	config.triangulate = true;
	tinyobj::ObjReader reader;
	if (!reader.ParseFromFile(path, config)) return nullptr;
	const tinyobj::attrib_t& attributes = reader.GetAttrib();
	std::vector<b3Vec3> vertices(attributes.vertices.size() / 3);
	for (size_t i = 0; i < vertices.size(); ++i)
	{
		vertices[i] = {attributes.vertices[3 * i], attributes.vertices[3 * i + 1],
			attributes.vertices[3 * i + 2]};
	}
	std::vector<int32_t> indices;
	for (const tinyobj::shape_t& shape : reader.GetShapes())
	{
		for (const tinyobj::index_t& index : shape.mesh.indices) indices.push_back(index.vertex_index);
	}
	std::vector<uint8_t> materials(indices.size() / 3);
	for (size_t i = 0; i < materials.size(); ++i) materials[i] = uint8_t(i % 3);
	b3MeshDef def = {};
	def.vertices = vertices.data();
	def.vertexCount = int(vertices.size());
	def.indices = indices.data();
	def.triangleCount = int(indices.size() / 3);
	def.materialIndices = materials.data();
	def.weldTolerance = 0.002f;
	def.weldVertices = true;
	def.identifyEdges = true;
	return b3CreateMesh(&def, nullptr, 0);
}

static void SetLevelMaterials(b3SurfaceMaterial materials[3])
{
	for (int i = 0; i < 3; ++i) materials[i] = b3DefaultSurfaceMaterial();
	materials[0].friction = 0.6f;
	materials[1].friction = 0.6f;
	materials[1].restitution = 1.0f;
	materials[1].rollingResistance = 1.0f;
	materials[2].friction = 0.1f;
	materials[2].rollingResistance = 2.0f;
}

static b3BodyId AddObj(b3WorldId world, const char* path, b3Pos position,
	b3Vec3 scale, bool useMaterials)
{
	b3MeshData* mesh = LoadMesh(path);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = position;
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3SurfaceMaterial materials[3];
	if (useMaterials)
	{
		SetLevelMaterials(materials);
		shapeDef.materials = materials;
		shapeDef.materialCount = 3;
	}
	b3CreateMeshShape(body, &shapeDef, mesh, scale);
	b3DestroyMesh(mesh);
	return body;
}

static void CapsulePlaneSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = {0.0f, 1.0f, 1.0f};
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	Print("capsule-plane-world", world);
	b3DestroyWorld(world);
}

static void MoverOverlapSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = {-3.0f, 1.0f, 0.0f};
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3Sphere sphere = {b3Vec3_zero, 0.6f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	bodyDef = b3DefaultBodyDef();
	bodyDef.position = {0.0f, 1.0f, 0.0f};
	body = b3CreateBody(world, &bodyDef);
	b3Capsule capsule = {{0.0f, 0.0f, -0.7f}, {0.0f, 0.0f, 0.7f}, 0.4f};
	b3CreateCapsuleShape(body, &shapeDef, &capsule);
	bodyDef = b3DefaultBodyDef();
	bodyDef.position = {3.0f, 1.0f, 0.0f};
	body = b3CreateBody(world, &bodyDef);
	b3BoxHull box = b3MakeBoxHull(0.6f, 0.6f, 0.6f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	Print("mover-overlap", world);
	b3DestroyWorld(world);
}

static void BasicMoverSetup(const char* root)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	char path[1024];
	snprintf(path, sizeof(path), "%s/test_map01.obj", root);
	b3BodyId levelBody = AddObj(world, path, b3Pos_zero, b3Vec3_one, true);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3SurfaceMaterial materials[3];
	SetLevelMaterials(materials);
	shapeDef.materials = materials;
	shapeDef.materialCount = 3;
	b3Transform transform = {{4.0f, 1.0f, 14.0f}, b3Quat_identity};
	b3BoxHull box = b3MakeTransformedBoxHull(1.0f, 1.0f, 1.0f, transform);
	b3CreateHullShape(levelBody, &shapeDef, &box.base);
	transform.p = {4.0f, 1.0f, 13.95f};
	box = b3MakeTransformedBoxHull(1.0f, 1.0f, 1.0f, transform);
	b3CreateHullShape(levelBody, &shapeDef, &box.base);
	transform.p = {5.8f, 1.0f, 13.7f};
	transform.q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.1f * B3_PI);
	box = b3MakeTransformedBoxHull(1.0f, 1.0f, 1.0f, transform);
	b3CreateHullShape(levelBody, &shapeDef, &box.base);

	snprintf(path, sizeof(path), "%s/stairs.obj", root);
	AddObj(world, path, {-10.0f, 0.0f, 0.0f}, {0.75f, 0.75f, -1.5f}, false);
	b3MeshData* torus = b3CreateTorusMesh(10, 12, 2.0f, 1.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = {-10.0f, 1.0f, -8.0f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI);
	b3BodyId body = b3CreateBody(world, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	b3CreateMeshShape(body, &shapeDef, torus, {-0.75f, 1.5f, 0.5f});
	b3DestroyMesh(torus);

	bodyDef = b3DefaultBodyDef();
	bodyDef.position = {20.0f, 0.0f, 0.0f};
	body = b3CreateBody(world, &bodyDef);
	b3HeightFieldData* height = b3CreateWave(50, 50, b3Vec3_one, 0.02f, 0.04f, true);
	shapeDef = b3DefaultShapeDef();
	SetLevelMaterials(materials);
	shapeDef.materials = materials;
	shapeDef.materialCount = 3;
	b3CreateHeightFieldShape(body, &shapeDef, height);
	b3DestroyHeightField(height);

	b3Capsule moverCapsule = {{0.0f, -0.5f, 0.0f}, {0.0f, 0.5f, 0.0f}, 0.3f};
	bodyDef = b3DefaultBodyDef();
	bodyDef.position = {0.0f, 1.4f, 6.0f};
	body = b3CreateBody(world, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.customColor = b3_colorMediumVioletRed;
	b3CreateCapsuleShape(body, &shapeDef, &moverCapsule);
	bodyDef.position = {0.0f, 1.4f, 5.0f};
	body = b3CreateBody(world, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.filter.categoryBits = 2u;
	shapeDef.baseMaterial.customColor = b3_colorLimeGreen;
	b3CreateCapsuleShape(body, &shapeDef, &moverCapsule);

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = {7.0f, 5.0f, 0.0f};
	body = b3CreateBody(world, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	b3Sphere sphere = {b3Vec3_zero, 0.5f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	bodyDef = b3DefaultBodyDef();
	bodyDef.position = {7.0f, 2.0f, -3.0f};
	body = b3CreateBody(world, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.customColor = b3_colorFloralWhite;
	box = b3MakeBoxHull(0.5f, 0.25f, 0.5f);
	b3CreateHullShape(body, &shapeDef, &box.base);

	bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(world, &bodyDef);
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = {-2.0f, 1.6f, 0.0f};
	bodyDef.gravityScale = 2.0f;
	b3BodyId door = b3CreateBody(world, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1000.0f;
	box = b3MakeBoxHull(0.75f, 1.5f, 0.1f);
	b3CreateHullShape(door, &shapeDef, &box.base);
	b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
	b3Vec3 offset = {-0.75f, 0.0f, 0.0f};
	b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = door;
	jointDef.base.localFrameA.p = b3Add(b3ToVec3(bodyDef.position), offset);
	jointDef.base.localFrameA.q = axisQuat;
	jointDef.base.localFrameB.p = offset;
	jointDef.base.localFrameB.q = axisQuat;
	jointDef.enableLimit = true;
	jointDef.lowerAngle = -90.0f * B3_DEG_TO_RAD;
	jointDef.upperAngle = 90.0f * B3_DEG_TO_RAD;
	jointDef.enableSpring = true;
	jointDef.hertz = 1.0f;
	jointDef.dampingRatio = 0.5f;
	jointDef.maxMotorTorque = 100.0f;
	jointDef.base.drawScale = 2.0f;
	b3CreateRevoluteJoint(world, &jointDef);
	Print("basic-mover", world);
	b3DestroyWorld(world);
}

static b3BodyId CreateRigidCharacter(b3WorldId world)
{
	constexpr float src = 0.0254f;
	constexpr float radius = 16.0f * src;
	constexpr float totalHeight = 72.0f * src;
	constexpr float feetHeight = totalHeight * 0.5f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = {7.5f, 2.0f, 9.0f};
	bodyDef.motionLocks.angularX = true;
	bodyDef.motionLocks.angularY = true;
	bodyDef.motionLocks.angularZ = true;
	bodyDef.enableSleep = false;
	bodyDef.enableContactRecycling = false;
	bodyDef.name = "character";
	bodyDef.gravityScale = 1.5f;
	b3BodyId body = b3CreateBody(world, &bodyDef);
	float hx = radius * 0.5f, hy = feetHeight * 0.5f, hz = radius * 0.5f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.customColor = b3_colorLimeGreen;
	shapeDef.density = (500.0f * 0.4f) / (8.0f * hx * hy * hz);
	b3Transform feetTransform = {{0.0f, -totalHeight * 0.5f + hy, 0.0f}, b3Quat_identity};
	b3BoxHull feet = b3MakeTransformedBoxHull(hx, hy, hz, feetTransform);
	b3CreateHullShape(body, &shapeDef, &feet.base);
	float capsuleRadius = radius * 0.707f;
	float bottom = -totalHeight * 0.5f + feetHeight * 0.5f + capsuleRadius;
	float top = totalHeight * 0.5f - capsuleRadius;
	shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.customColor = b3_colorCornflowerBlue;
	float h = top - bottom;
	float volume = B3_PI * capsuleRadius * capsuleRadius * (h + 4.0f * capsuleRadius / 3.0f);
	shapeDef.density = (500.0f * 0.6f) / volume;
	b3Capsule capsule = {{0.0f, bottom, 0.0f}, {0.0f, top, 0.0f}, capsuleRadius};
	b3CreateCapsuleShape(body, &shapeDef, &capsule);
	b3MassData mass = b3Body_GetMassData(body);
	mass.center = b3Vec3_zero;
	b3Body_SetMassData(body, mass);
	return body;
}

static void AddBox(b3WorldId world, b3BodyDef bodyDef, b3ShapeDef* shapeDef,
	float x, float y, float z)
{
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3BoxHull box = b3MakeBoxHull(x, y, z);
	b3CreateHullShape(body, shapeDef, &box.base);
}

static void RigidBodySetup(const char* root)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	CreateRigidCharacter(world);
	char path[1024];
	snprintf(path, sizeof(path), "%s/test_map01.obj", root);
	AddObj(world, path, b3Pos_zero, b3Vec3_one, true);
	snprintf(path, sizeof(path), "%s/stairs.obj", root);
	AddObj(world, path, {-10.0f, 0.0f, 0.0f}, {0.75f, 0.75f, -1.5f}, false);
	snprintf(path, sizeof(path), "%s/building.obj", root);
	AddObj(world, path, {-5.0f, 0.0f, -10.0f}, b3Vec3_one, false);
	snprintf(path, sizeof(path), "%s/voxel_mesh_01.obj", root);
	AddObj(world, path, {10.0f, 0.0f, -10.0f}, b3Vec3_one, false);
	snprintf(path, sizeof(path), "%s/voxel_mesh_02.obj", root);
	AddObj(world, path, {10.0f, 0.0f, 10.0f}, b3Vec3_one, false);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = {20.0f, 0.0f, 0.0f};
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3HeightFieldData* height = b3CreateWave(50, 50, b3Vec3_one, 0.02f, 0.04f, true);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3SurfaceMaterial materials[3]; SetLevelMaterials(materials);
	shapeDef.materials = materials; shapeDef.materialCount = 3;
	b3CreateHeightFieldShape(body, &shapeDef, height); b3DestroyHeightField(height);

	shapeDef = b3DefaultShapeDef(); shapeDef.baseMaterial.friction = 0.6f;
	bodyDef = b3DefaultBodyDef(); bodyDef.position = {6.0f, 1.0f, 4.0f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -20.0f * B3_DEG_TO_RAD);
	shapeDef.baseMaterial.customColor = b3_colorOliveDrab;
	AddBox(world, bodyDef, &shapeDef, 3.0f, 0.15f, 1.5f);
	bodyDef = b3DefaultBodyDef(); bodyDef.position = {6.0f, 2.0f, -4.0f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -50.0f * B3_DEG_TO_RAD);
	shapeDef.baseMaterial.customColor = b3_colorIndianRed;
	AddBox(world, bodyDef, &shapeDef, 2.5f, 0.15f, 1.5f);
	shapeDef.baseMaterial.customColor = b3_colorSlateGray;
	for (int i = 0; i < 3; ++i) { bodyDef = b3DefaultBodyDef(); bodyDef.position = {-4.0f + 3.5f * i, 1.2f, -5.0f}; AddBox(world, bodyDef, &shapeDef, 1.2f, 0.15f, 1.2f); }
	shapeDef.baseMaterial.customColor = b3_colorCornflowerBlue;
	for (int i = 0; i < 5; ++i) { float lip = 0.05f + 0.08f * i; bodyDef = b3DefaultBodyDef(); bodyDef.position = {-8.0f, lip, -1.0f + 2.0f * i}; AddBox(world, bodyDef, &shapeDef, 1.0f, lip, 0.6f); }
	bodyDef = b3DefaultBodyDef(); bodyDef.position = {0.0f, 1.5f, 10.0f}; shapeDef.baseMaterial.customColor = b3_colorDarkSlateGray; AddBox(world, bodyDef, &shapeDef, 4.0f, 1.5f, 0.2f);
	shapeDef.baseMaterial.customColor = b3_colorGold;
	for (int i = 0; i < 3; ++i) { bodyDef = b3DefaultBodyDef(); bodyDef.type = b3_dynamicBody; bodyDef.position = {3.0f + 1.5f * i, 0.5f, 0.0f}; AddBox(world, bodyDef, &shapeDef, 0.4f, 0.4f, 0.4f); }
	bodyDef = b3DefaultBodyDef(); bodyDef.type = b3_dynamicBody; bodyDef.position = {-3.0f, 1.0f, 0.0f}; body = b3CreateBody(world, &bodyDef); shapeDef.baseMaterial.customColor = b3_colorOrange; b3Sphere sphere = {b3Vec3_zero, 0.5f}; b3CreateSphereShape(body, &shapeDef, &sphere);
	Print("rigid-body-character", world);
	b3DestroyWorld(world);
}

int main(int argc, char** argv)
{
	if (argc != 2) return 2;
	CapsulePlaneSetup();
	MoverOverlapSetup();
	BasicMoverSetup(argv[1]);
	RigidBodySetup(argv[1]);
	return 0;
}
