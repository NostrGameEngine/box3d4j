// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>

#include <cmath>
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

static uint32_t randomSeed = 12345u;

static uint32_t RandomInt()
{
	uint32_t x = randomSeed;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	randomSeed = x;
	return x % 32768u;
}

static float RandomRange(float lower, float upper)
{
	float r = static_cast<float>(RandomInt()) / 32767.0f;
	return (upper - lower) * r + lower;
}

static b3Vec3 RandomVec3(b3Vec3 lower, b3Vec3 upper)
{
	return {RandomRange(lower.x, upper.x), RandomRange(lower.y, upper.y),
		RandomRange(lower.z, upper.z)};
}

static b3MeshData* LoadMesh(const char* path)
{
	tinyobj::ObjReaderConfig config;
	config.triangulate = true;
	tinyobj::ObjReader reader;
	if (!reader.ParseFromFile(path, config)) return nullptr;
	const tinyobj::attrib_t& attributes = reader.GetAttrib();
	std::vector<b3Vec3> vertices(attributes.vertices.size() / 3);
	for (std::size_t i = 0; i < vertices.size(); ++i)
	{
		vertices[i] = {attributes.vertices[3 * i], attributes.vertices[3 * i + 1],
			attributes.vertices[3 * i + 2]};
	}
	std::vector<int32_t> indices;
	for (const tinyobj::shape_t& shape : reader.GetShapes())
	{
		for (const tinyobj::index_t& index : shape.mesh.indices)
		{
			indices.push_back(index.vertex_index);
		}
	}
	std::vector<uint8_t> materials(indices.size() / 3);
	for (std::size_t i = 0; i < materials.size(); ++i) materials[i] = uint8_t(i % 3);
	b3MeshDef def = {};
	def.vertices = vertices.data();
	def.vertexCount = static_cast<int>(vertices.size());
	def.indices = indices.data();
	def.triangleCount = static_cast<int>(indices.size() / 3);
	def.materialIndices = materials.data();
	def.weldTolerance = 0.002f;
	def.weldVertices = true;
	def.identifyEdges = true;
	return b3CreateMesh(&def, nullptr, 0);
}

static uint32_t FloatBits(float value)
{
	uint32_t bits;
	std::memcpy(&bits, &value, sizeof(bits));
	return bits;
}

int main(int argc, char** argv)
{
	if (argc != 2) return 2;
	constexpr int gridCount = 8;
	constexpr float a = 4.0f;
	randomSeed = 12345u;
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	b3BoxHull box = b3MakeBoxHull(a, 0.5f * a, a);
	std::vector<b3CompoundCapsuleDef> capsules(gridCount * gridCount / 8 + 1);
	std::vector<b3CompoundHullDef> hulls(gridCount * gridCount);
	std::vector<b3CompoundSphereDef> spheres(gridCount * gridCount / 8 + 1);
	int capsuleIndex = 0;
	int hullIndex = 0;
	int sphereIndex = 0;
	b3Transform transform = b3Transform_identity;
	for (int i = 0; i < gridCount; ++i)
	{
		transform.p.x = (2.0f * i - gridCount) * a;
		for (int j = 0; j < gridCount; ++j)
		{
			transform.p.z = (2.0f * j - gridCount) * a;
			transform.p.y = RandomRange(-0.25f, 0.125f) * a;
			if ((i & 1) && (j & 1))
			{
				b3Vec3 p1 = b3Add(transform.p,
					RandomVec3({-a, a, -a}, {a, 2.0f * a, a}));
				b3Vec3 p2 = b3Add(transform.p,
					RandomVec3({-a, a, -a}, {a, 2.0f * a, a}));
				float radius = RandomRange(0.1f, 0.5f);
				if (capsuleIndex < sphereIndex)
				{
					capsules[capsuleIndex].capsule = {p1, p2, radius};
					capsules[capsuleIndex].material = material;
					capsuleIndex += 1;
				}
				else
				{
					spheres[sphereIndex].sphere = {p1, radius};
					spheres[sphereIndex].material = material;
					sphereIndex += 1;
				}
			}
			hulls[hullIndex].hull = &box.base;
			hulls[hullIndex].transform = transform;
			hulls[hullIndex].material = material;
			hullIndex += 1;
		}
	}

	b3MeshData* buildingMesh = LoadMesh(argv[1]);
	if (buildingMesh == nullptr) return 3;
	std::vector<b3SurfaceMaterial> meshMaterials(buildingMesh->materialCount);
	for (int i = 0; i < buildingMesh->materialCount; ++i)
	{
		meshMaterials[i] = b3DefaultSurfaceMaterial();
		if (i == 0) meshMaterials[i].friction = 0.0f;
		else if (i == 1) meshMaterials[i].restitution = 0.5f;
		meshMaterials[i].userMaterialId = uint64_t(i + 42);
	}
	constexpr int meshGridCount = gridCount / 4;
	constexpr float b = 4.0f * a;
	std::vector<b3CompoundMeshDef> meshes(meshGridCount * meshGridCount);
	transform = b3Transform_identity;
	int meshIndex = 0;
	for (int i = 0; i < meshGridCount; ++i)
	{
		transform.p.x = (2.0f * i - meshGridCount) * b + 0.5f * b;
		for (int j = 0; j < meshGridCount; ++j)
		{
			transform.p.y = 0.5f * a;
			transform.p.z = (2.0f * j - meshGridCount) * b + 0.5f * b;
			transform.q = b3MakeQuatFromAxisAngle(b3Vec3_axisY,
				RandomRange(-B3_PI, B3_PI));
			meshes[meshIndex].meshData = buildingMesh;
			meshes[meshIndex].transform = transform;
			meshes[meshIndex].scale = RandomVec3({0.5f, 0.5f, 0.5f},
				{2.0f, 2.0f, 2.0f});
			if (meshIndex & 1) meshes[meshIndex].scale.x = -meshes[meshIndex].scale.x;
			if (meshIndex & 3) meshes[meshIndex].scale.z = -meshes[meshIndex].scale.z;
			meshes[meshIndex].materials = meshMaterials.data();
			meshes[meshIndex].materialCount = static_cast<int>(meshMaterials.size());
			meshIndex += 1;
		}
	}

	b3CompoundDef def = {};
	def.capsules = capsules.data();
	def.capsuleCount = capsuleIndex;
	def.hulls = hulls.data();
	def.hullCount = hullIndex;
	def.meshes = meshes.data();
	def.meshCount = meshIndex;
	def.spheres = spheres.data();
	def.sphereCount = sphereIndex;
	b3CompoundData* compound = b3CreateCompound(&def);
	b3DestroyMesh(buildingMesh);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = {-1.0f, -0.5f, 2.0f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -1.15f * B3_PI);
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateBakedCompoundShape(ground, &shapeDef, compound);

	b3Counters counters = b3World_GetCounters(worldId);
	b3AABB bounds = b3World_GetBounds(worldId);
	std::printf("village %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x\n",
		static_cast<unsigned long long>(b3HashWorldState(b3GetWorldFromId(worldId))),
		counters.bodyCount, counters.shapeCount, counters.contactCount, counters.jointCount,
		FloatBits(bounds.lowerBound.x), FloatBits(bounds.lowerBound.y),
		FloatBits(bounds.lowerBound.z), FloatBits(bounds.upperBound.x),
		FloatBits(bounds.upperBound.y), FloatBits(bounds.upperBound.z));
	b3DestroyCompound(compound);
	b3DestroyWorld(worldId);
	return 0;
}
