// SPDX-License-Identifier: MIT

#include <box3d/box3d.h>

#include "body.h"
#include "contact.h"
#include "physics_world.h"
#include "recording.h"
#include "shape.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static b3BodyId AddGround(b3WorldId worldId, float extent)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.name = "ground";
	bodyDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId groundId = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull hull = b3MakeBoxHull(extent, 1.0f, extent);
	b3CreateHullShape(groundId, &shapeDef, &hull.base);
	return groundId;
}

static void Print(const char* name, b3WorldId worldId)
{
	b3Counters counters = b3World_GetCounters(worldId);
	b3AABB bounds = b3World_GetBounds(worldId);
	uint32_t bits[6];
	memcpy(bits + 0, &bounds.lowerBound.x, sizeof(uint32_t));
	memcpy(bits + 1, &bounds.lowerBound.y, sizeof(uint32_t));
	memcpy(bits + 2, &bounds.lowerBound.z, sizeof(uint32_t));
	memcpy(bits + 3, &bounds.upperBound.x, sizeof(uint32_t));
	memcpy(bits + 4, &bounds.upperBound.y, sizeof(uint32_t));
	memcpy(bits + 5, &bounds.upperBound.z, sizeof(uint32_t));
	printf("%s %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x\n", name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(worldId)),
		counters.bodyCount, counters.shapeCount, counters.contactCount, counters.jointCount,
		bits[0], bits[1], bits[2], bits[3], bits[4], bits[5]);
}

static void StepTwiceAndPrint(const char* name, b3WorldId worldId)
{
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	Print(name, worldId);
}

static void PrintBody(const char* name, b3BodyId bodyId)
{
	b3Pos position = b3Body_GetPosition(bodyId);
	b3Quat rotation = b3Body_GetRotation(bodyId);
	b3Vec3 linearVelocity = b3Body_GetLinearVelocity(bodyId);
	b3Vec3 angularVelocity = b3Body_GetAngularVelocity(bodyId);
	uint32_t bits[13];
	memcpy(bits + 0, &position.x, sizeof(uint32_t));
	memcpy(bits + 1, &position.y, sizeof(uint32_t));
	memcpy(bits + 2, &position.z, sizeof(uint32_t));
	memcpy(bits + 3, &rotation.v.x, sizeof(uint32_t));
	memcpy(bits + 4, &rotation.v.y, sizeof(uint32_t));
	memcpy(bits + 5, &rotation.v.z, sizeof(uint32_t));
	memcpy(bits + 6, &rotation.s, sizeof(uint32_t));
	memcpy(bits + 7, &linearVelocity.x, sizeof(uint32_t));
	memcpy(bits + 8, &linearVelocity.y, sizeof(uint32_t));
	memcpy(bits + 9, &linearVelocity.z, sizeof(uint32_t));
	memcpy(bits + 10, &angularVelocity.x, sizeof(uint32_t));
	memcpy(bits + 11, &angularVelocity.y, sizeof(uint32_t));
	memcpy(bits + 12, &angularVelocity.z, sizeof(uint32_t));
	printf("%s %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		name, bodyId.index1, bits[0], bits[1], bits[2], bits[3], bits[4], bits[5], bits[6],
		bits[7], bits[8], bits[9], bits[10], bits[11], bits[12]);
}

static uint32_t FloatBits(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(uint32_t));
	return bits;
}

static void PrintContacts(const char* name, b3BodyId bodyId)
{
	b3ContactData contacts[8];
	int count = b3Body_GetContactData(bodyId, contacts, 8);
	printf("%s %d\n", name, count);
	for (int contactIndex = 0; contactIndex < count; ++contactIndex)
	{
		b3ContactData* contact = contacts + contactIndex;
		for (int manifoldIndex = 0; manifoldIndex < contact->manifoldCount; ++manifoldIndex)
		{
			b3Manifold* manifold = contact->manifolds + manifoldIndex;
			printf("%s-m %d %d %08x %08x %08x\n", name, manifoldIndex, manifold->pointCount,
				FloatBits(manifold->normal.x), FloatBits(manifold->normal.y), FloatBits(manifold->normal.z));
			for (int pointIndex = 0; pointIndex < manifold->pointCount; ++pointIndex)
			{
				b3ManifoldPoint* point = manifold->points + pointIndex;
				printf("%s-p %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %u\n",
					name, manifoldIndex, pointIndex,
					FloatBits(point->anchorA.x), FloatBits(point->anchorA.y), FloatBits(point->anchorA.z),
					FloatBits(point->anchorB.x), FloatBits(point->anchorB.y), FloatBits(point->anchorB.z),
					FloatBits(point->separation), FloatBits(point->normalImpulse),
					FloatBits(point->totalNormalImpulse), point->featureId);
			}
		}
	}
}

static void PrintMass(const char* name, b3BodyId bodyId)
{
	b3MassData mass = b3Body_GetMassData(bodyId);
	printf("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		name, FloatBits(mass.mass), FloatBits(mass.center.x), FloatBits(mass.center.y),
		FloatBits(mass.center.z), FloatBits(mass.inertia.cx.x), FloatBits(mass.inertia.cx.y),
		FloatBits(mass.inertia.cx.z), FloatBits(mass.inertia.cy.x), FloatBits(mass.inertia.cy.y),
		FloatBits(mass.inertia.cy.z), FloatBits(mass.inertia.cz.x), FloatBits(mass.inertia.cz.y),
		FloatBits(mass.inertia.cz.z));
}

static void HighResistance(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 50.0f);
	b3Capsule capsule = {{0.0f, -1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, 0.5f};
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 30.0f * B3_DEG_TO_RAD);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	for (int index = 0; index < 10; ++index)
	{
		bodyDef.position = (b3Vec3){-22.0f + 5.0f * index, 1.5f, 0.0f};
		b3BodyId bodyId = b3CreateBody(worldId, &bodyDef);
		shapeDef.baseMaterial.rollingResistance = 0.2f * index;
		b3CreateCapsuleShape(bodyId, &shapeDef, &capsule);
	}
	Print("high-resistance", worldId);
	b3DestroyWorld(worldId);
}

static void IsotropicFriction(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 100.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.6f;
	b3BoxHull box = b3MakeBoxHull(1.0f, 1.0f, 1.0f);
	for (int index = 0; index < 32; ++index)
	{
		float alpha = B3_PI / 16.0f * index;
		b3CosSin cs = b3ComputeCosSin(alpha);
		bodyDef.position = (b3Vec3){15.0f * cs.cosine, 1.0f, 15.0f * cs.sine};
		bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -alpha);
		bodyDef.linearVelocity = (b3Vec3){25.0f * cs.cosine, 0.0f, 25.0f * cs.sine};
		b3BodyId bodyId = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(bodyId, &shapeDef, &box.base);
	}
	Print("isotropic-friction", worldId);
	b3DestroyWorld(worldId);
}

static void SlideTwist(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 50.0f);
	b3Quat orientation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 20.0f * B3_DEG_TO_RAD);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 1.0f;
	bodyDef.position = (b3Vec3){0.0f, 4.0f, 0.0f};
	bodyDef.rotation = orientation;
	b3BodyId planeId = b3CreateBody(worldId, &bodyDef);
	b3BoxHull plane = b3MakeBoxHull(10.0f, 0.5f, 10.0f);
	shapeDef.baseMaterial.friction = 0.6f;
	b3CreateHullShape(planeId, &shapeDef, &plane.base);
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 5.0f, 0.0f};
	bodyDef.rotation = orientation;
	bodyDef.angularVelocity = b3MulSV(25.0f, b3RotateVector(orientation, b3Vec3_axisY));
	b3BodyId boxId = b3CreateBody(worldId, &bodyDef);
	b3BoxHull box = b3MakeBoxHull(1.0f, 0.5f, 1.0f);
	shapeDef.baseMaterial.friction = 0.3f;
	b3CreateHullShape(boxId, &shapeDef, &box.base);
	Print("slide-twist", worldId);
	b3DestroyWorld(worldId);
}

static void RayCurtain(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BoxHull box = b3MakeBoxHull(0.6f, 0.6f, 0.6f);
	b3MeshData* mesh = b3CreateTorusMesh(10, 12, 0.65f, 0.35f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_kinematicBody;
	bodyDef.angularVelocity = (b3Vec3){0.8f, 0.4f, 0.8f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	bodyDef.position = (b3Vec3){-6.0f, 3.0f, 0.0f};
	b3BodyId sphereBody = b3CreateBody(worldId, &bodyDef);
	b3Sphere sphere = {b3Vec3_zero, 0.9f};
	b3CreateSphereShape(sphereBody, &shapeDef, &sphere);
	bodyDef.position = (b3Vec3){-2.0f, 3.0f, 0.0f};
	b3BodyId capsuleBody = b3CreateBody(worldId, &bodyDef);
	b3Capsule capsule = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.8f};
	b3CreateCapsuleShape(capsuleBody, &shapeDef, &capsule);
	bodyDef.position = (b3Vec3){2.0f, 3.0f, 0.0f};
	b3BodyId hullBody = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(hullBody, &shapeDef, &box.base);
	bodyDef.position = (b3Vec3){6.0f, 3.0f, 0.0f};
	b3BodyId meshBody = b3CreateBody(worldId, &bodyDef);
	b3CreateMeshShape(meshBody, &shapeDef, mesh, b3Vec3_one);
	Print("ray-curtain", worldId);
	b3DestroyWorld(worldId);
	b3DestroyMesh(mesh);
}

static void SimpleCompound(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	float a = 4.0f;
	b3Vec3 extents = {a, 0.125f * a, a};
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	b3BoxHull box = b3MakeBoxHull(extents.x, extents.y, extents.z);
	b3Transform hullTransform;
	hullTransform.p = (b3Vec3){1.0f, -0.125f * a, 0.0f};
	hullTransform.q = b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){1.0f, 0.0f, 1.0f}), 0.0f * B3_PI);
	b3CompoundHullDef hullDef = {
		.hull = &box.base,
		.transform = hullTransform,
		.material = material,
	};
	b3CompoundDef compoundDef = {0};
	compoundDef.hulls = &hullDef;
	compoundDef.hullCount = 1;
	b3CompoundData* compound = b3CreateCompound(&compoundDef);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){2.0f, -1.0f, 0.0f};
	groundDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.25f * B3_PI);
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateBakedCompoundShape(ground, &shapeDef, compound);
	b3World_SetContactRecycleDistance(worldId, 0.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 2.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3Sphere sphere = {b3Vec3_zero, 0.25f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	Print("simple-compound", worldId);
	b3DestroyWorld(worldId);
	b3DestroyCompound(compound);
}

static uint32_t compoundRandomSeed;

static uint32_t CompoundRandomInt(void)
{
	uint32_t x = compoundRandomSeed;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	compoundRandomSeed = x;
	return x % 32768u;
}

static float CompoundRandomRange(float lower, float upper)
{
	float r = (float)CompoundRandomInt() / 32767.0f;
	return (upper - lower) * r + lower;
}

static b3Vec3 CompoundRandomVec3(b3Vec3 lower, b3Vec3 upper)
{
	return (b3Vec3){
		CompoundRandomRange(lower.x, upper.x),
		CompoundRandomRange(lower.y, upper.y),
		CompoundRandomRange(lower.z, upper.z),
	};
}

static b3Quat CompoundRandomQuat(void)
{
	float u1 = CompoundRandomRange(0.0f, 1.0f);
	float u2 = CompoundRandomRange(0.0f, 2.0f * B3_PI);
	float u3 = CompoundRandomRange(0.0f, 2.0f * B3_PI);
	float a = sqrtf(1.0f - u1);
	float b = sqrtf(u1);
	b3CosSin cs2 = b3ComputeCosSin(u2), cs3 = b3ComputeCosSin(u3);
	return (b3Quat){{a * cs2.sine, a * cs2.cosine, b * cs3.sine}, b * cs3.cosine};
}

static void CompoundSpheresSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	compoundRandomSeed = 12345u;
	b3CompoundSphereDef spheres[20];
	for (int i = 0; i < 20; ++i)
	{
		spheres[i].sphere.center = CompoundRandomVec3(
			(b3Vec3){-10.0f, -10.0f, -10.0f}, (b3Vec3){10.0f, 10.0f, 10.0f});
		spheres[i].sphere.radius = CompoundRandomRange(0.1f, 0.5f);
		spheres[i].material = b3DefaultSurfaceMaterial();
	}
	b3CompoundDef def = {0};
	def.spheres = spheres;
	def.sphereCount = 20;
	b3CompoundData* compound = b3CreateCompound(&def);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateBakedCompoundShape(ground, &shapeDef, compound);
	Print("compound-spheres", worldId);
	b3DestroyCompound(compound);
	b3DestroyWorld(worldId);
}

static void CompoundHullsSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	compoundRandomSeed = 12345u;
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	b3BoxHull boxes[20];
	b3CompoundHullDef hulls[20];
	for (int i = 0; i < 20; ++i)
	{
		b3Vec3 extents = {
			CompoundRandomRange(0.1f, 0.5f),
			CompoundRandomRange(0.1f, 0.5f),
			CompoundRandomRange(0.1f, 0.5f),
		};
		boxes[i] = b3MakeBoxHull(extents.x, extents.y, extents.z);
		hulls[i].hull = &boxes[i].base;
		hulls[i].transform.p = CompoundRandomVec3(
			(b3Vec3){-10.0f, -10.0f, -10.0f}, (b3Vec3){10.0f, 10.0f, 10.0f});
		hulls[i].transform.q = CompoundRandomQuat();
		hulls[i].material = material;
	}
	b3CompoundDef def = {0};
	def.hulls = hulls;
	def.hullCount = 20;
	b3CompoundData* compound = b3CreateCompound(&def);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateBakedCompoundShape(ground, &shapeDef, compound);
	Print("compound-hulls", worldId);
	b3DestroyCompound(compound);
	b3DestroyWorld(worldId);
}

static void TileFloorSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	compoundRandomSeed = 12345u;
	const int gridCount = 50;
	const int boxCount = gridCount * gridCount;
	float a = 4.0f;
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	b3BoxHull box = b3MakeBoxHull(a, 0.5f * a, a);
	b3CompoundHullDef* hulls = malloc((size_t)boxCount * sizeof(b3CompoundHullDef));
	b3Transform transform = b3Transform_identity;
	int index = 0;
	for (int i = 0; i < gridCount; ++i)
	{
		transform.p.x = (2.0f * i - gridCount) * a;
		for (int j = 0; j < gridCount; ++j)
		{
			transform.p.z = (2.0f * j - gridCount) * a;
			transform.p.y = CompoundRandomRange(-0.5f, 0.25f) * a;
			hulls[index].hull = &box.base;
			hulls[index].transform = transform;
			hulls[index].material = material;
			index += 1;
		}
	}
	b3CompoundDef def = {0};
	def.hulls = hulls;
	def.hullCount = boxCount;
	b3CompoundData* compound = b3CreateCompound(&def);
	free(hulls);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){-2.0f, 1.0f, -3.0f};
	groundDef.rotation = b3MakeQuatFromAxisAngle(
		b3Normalize((b3Vec3){1.0f, -1.0f, 0.5f}), 0.0f);
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateBakedCompoundShape(ground, &shapeDef, compound);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){3.0f, 12.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3Sphere sphere = {b3Vec3_zero, 0.25f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	Print("tile-floor", worldId);
	b3DestroyCompound(compound);
	b3DestroyWorld(worldId);
}

static void MeshTileSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	compoundRandomSeed = 12345u;
	float a = 4.0f;
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	b3MeshData* box = b3CreateBoxMesh(b3Vec3_zero, (b3Vec3){a, 0.5f * a, a}, true);
	b3CompoundMeshDef meshes[4];
	int index = 0;
	for (int i = 0; i < 2; ++i)
	{
		for (int j = 0; j < 2; ++j)
		{
			meshes[index].meshData = box;
			meshes[index].transform = (b3Transform){
				{(2.0f * i - 2.0f) * a, CompoundRandomRange(-0.5f, 0.25f) * a,
				 (2.0f * j - 2.0f) * a}, b3Quat_identity};
			meshes[index].scale = b3Vec3_one;
			meshes[index].materials = &material;
			meshes[index].materialCount = 1;
			index += 1;
		}
	}
	b3CompoundDef def = {0};
	def.meshes = meshes;
	def.meshCount = 4;
	b3CompoundData* compound = b3CreateCompound(&def);
	b3DestroyMesh(box);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateBakedCompoundShape(ground, &shapeDef, compound);
	Print("mesh-tile", worldId);
	b3DestroyCompound(compound);
	b3DestroyWorld(worldId);
}

static void HeightField(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	int rowCount = 10;
	int columnCount = 10;
	float amplitude = 0.75f;
	b3Vec3 scale = {2.0f, 2.0f * amplitude, 2.0f};
	b3HeightFieldData* heightField = b3CreateWave(
		rowCount, columnCount, scale, 0.1f, 0.03333f, false);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Vec3){
		-0.5f * heightField->scale.x * (columnCount - 1),
		0.0f,
		-0.5f * heightField->scale.z * (rowCount - 1),
	};
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHeightFieldShape(ground, &shapeDef, heightField);
	Print("height-field", worldId);
	b3DestroyWorld(worldId);
	b3DestroyHeightField(heightField);
}

static void GridMesh(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3MeshData* gridMesh = b3CreateGridMesh(20, 20, 1.0f, 0, true);
	b3Vec3 scale = {2.0f, 2.0f, 2.0f};
	b3ShapeDef groundShapeDef = b3DefaultShapeDef();
	b3CreateMeshShape(ground, &groundShapeDef, gridMesh, scale);
	b3HullData* cylinder = b3CreateCylinder(1.0f, 0.25f, 0.0f, 15);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.1f, 1.0f, -0.1f};
	bodyDef.angularDamping = 0.1f;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.02f;
	b3CreateHullShape(body, &shapeDef, cylinder);
	Print("grid-mesh", worldId);
	StepTwiceAndPrint("grid-mesh-step2", worldId);
	b3DestroyWorld(worldId);
	b3DestroyHull(cylinder);
	b3DestroyMesh(gridMesh);
}

static void SingleBox(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BoxHull cube = b3MakeCubeHull(0.5f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.name = "cube";
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 0.5f, 0.0f};
	bodyDef.angularVelocity = (b3Vec3){0.0f, 10.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape(body, &shapeDef, &cube.base);
	Print("single-box", worldId);
	b3DestroyWorld(worldId);
}

static void SphereStack(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 15.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	float radius = 0.5f;
	b3Sphere sphere = {b3Vec3_zero, radius};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.1f;
	float y = 1.5f * radius;
	for (int i = 0; i < 30; ++i)
	{
		bodyDef.name = "sphere";
		bodyDef.position = (b3Vec3){0.0f, y, 0.0f};
		bodyDef.angularVelocity = b3Vec3_zero;
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateSphereShape(body, &shapeDef, &sphere);
		y += 3.0f * radius;
	}
	Print("sphere-stack", worldId);
	StepTwiceAndPrint("sphere-stack-step2", worldId);
	b3DestroyWorld(worldId);
}

static void CapsuleStack(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 40.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.motionLocks.linearZ = true;
	bodyDef.motionLocks.angularX = true;
	bodyDef.motionLocks.angularY = true;
	bodyDef.motionLocks.angularZ = true;
	float radius = 0.5f;
	b3Capsule capsule = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, radius};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	float y = 1.5f * radius;
	for (int i = 0; i < 20; ++i)
	{
		bodyDef.position = (b3Vec3){0.0f, y, 0.0f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateCapsuleShape(body, &shapeDef, &capsule);
		y += 2.0f * radius;
	}
	Print("capsule-stack", worldId);
	StepTwiceAndPrint("capsule-stack-step2", worldId);
	b3DestroyWorld(worldId);
}

static void Cylinder(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	b3HullData* hull = b3CreateCylinder(1.0f, 0.25f, 0.0f, 12);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.name = "cylinder";
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 2.0f, 0.0f};
	bodyDef.linearVelocity = b3Vec3_zero;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.05f;
	b3CreateHullShape(body, &shapeDef, hull);
	Print("cylinder", worldId);
	StepTwiceAndPrint("cylinder-step2", worldId);
	b3DestroyWorld(worldId);
	b3DestroyHull(hull);
}

static void CylinderStack(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	b3HullData* hull = b3CreateCylinder(1.0f, 0.5f, 0.0f, 15);
	b3Vec3 scales[4] = {
		b3Vec3_one,
		{-0.75f, 1.0f, 1.0f},
		{1.2f, 1.0f, -0.9f},
		{0.9f, 0.9f, 0.9f},
	};
	b3BodyId bodies[10];
	for (int i = 0; i < 10; ++i)
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.name = "cylinder";
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Vec3){0.0f, 1.1f * i, 0.0f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		bodies[i] = body;
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3CreateTransformedHullShape(body, &shapeDef, hull, b3Transform_identity, scales[i % 4]);
	}
	Print("cylinder-stack", worldId);
	PrintMass("cylinder-stack-mass", bodies[0]);
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	Print("cylinder-stack-step1", worldId);
	PrintBody("cylinder-stack-focus-step1", bodies[0]);
	PrintContacts("cylinder-stack-contact-step1", bodies[0]);
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	Print("cylinder-stack-step2", worldId);
	for (int i = 0; i < 10; ++i)
	{
		PrintBody("cylinder-stack-body", bodies[i]);
	}
	PrintContacts("cylinder-stack-contact", bodies[0]);
	b3DestroyWorld(worldId);
	b3DestroyHull(hull);
}

static void BoxStack(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 40.0f);
	float a = 0.5f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.name = "cube";
	bodyDef.type = b3_dynamicBody;
	b3BoxHull cube = b3MakeBoxHull(a, a, a);
	for (int i = 0; i < 40; ++i)
	{
		bodyDef.position = (b3Vec3){0.0f, 1.5f * a + 2.5f * a * i, 0.0f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.baseMaterial.rollingResistance = 0.1f;
		b3CreateHullShape(body, &shapeDef, &cube.base);
	}
	Print("box-stack", worldId);
	b3DestroyWorld(worldId);
}

static void Wedge(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3Vec3 vertices[] = {
		{-1.0f, 1.0f, -0.1f}, {1.0f, 1.0f, -0.1f}, {-1.0f, 1.0f, 0.1f},
		{1.0f, 1.0f, 0.1f}, {-0.5f, 0.5f, 0.0f}, {0.5f, 0.5f, 0.0f},
	};
	b3HullData* hull = b3CreateHull(vertices, 6, 6);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 1.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape(body, &shapeDef, hull);
	b3DestroyHull(hull);
	Print("wedge", worldId);
	b3DestroyWorld(worldId);
}

static void Pyramid2D(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 40.0f);
	float a = 1.0f;
	b3BoxHull box = b3MakeBoxHull(a, a, a);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.motionLocks.linearZ = true;
	bodyDef.motionLocks.angularX = true;
	bodyDef.motionLocks.angularY = true;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	for (int row = 0; row < 12; ++row)
	{
		for (int column = 0; column < 12 - row; ++column)
		{
			bodyDef.position = (b3Vec3){(-10.0f + 2.0f * column + row) * a,
				(1.5f + 2.5f * row) * a, 0.0f};
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &box.base);
		}
	}
	Print("pyramid2d", worldId);
	b3DestroyWorld(worldId);
}

static void CardHouseThickVerticalRow(b3WorldId worldId, int count, float startX,
	float offsetX, float startY, float alpha, b3BoxHull* box)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.8f;
	for (int index = 0; index < count; ++index)
	{
		bodyDef.position = (b3Vec3){startX - offsetX, startY, 0.0f};
		bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -alpha);
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box->base);
		bodyDef.position = (b3Vec3){startX + offsetX, startY, 0.0f};
		bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, alpha);
		body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box->base);
		startX += 4.0f * offsetX;
	}
}

static void CardHouseThickHorizontalRow(b3WorldId worldId, int count, float startX,
	float offsetX, float startY, b3BoxHull* box)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.8f;
	for (int index = 0; index < count; ++index)
	{
		bodyDef.position = (b3Vec3){startX + index * offsetX, startY, 0.0f};
		bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box->base);
	}
}

static void CardHouseThick(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	float alpha = 25.0f * B3_DEG_TO_RAD;
	float width = 0.38f;
	float height = 0.98f;
	float depth = 0.08f;
	float offsetX = 0.5f * height * b3Sin(alpha) + 0.045f;
	float offsetY = 0.5f * height * b3Cos(alpha) + 0.035f;
	b3BoxHull box = b3MakeBoxHull(0.5f * depth, 0.5f * height, 0.5f * width);
	CardHouseThickVerticalRow(worldId, 4, -6.0f * offsetX, offsetX, offsetY, alpha, &box);
	CardHouseThickHorizontalRow(worldId, 3, -4.0f * offsetX, 4.0f * offsetX, 2.0f * offsetY + 0.04f, &box);
	CardHouseThickVerticalRow(worldId, 3, -4.0f * offsetX, offsetX, 3.0f * offsetY + 0.08f, alpha, &box);
	CardHouseThickHorizontalRow(worldId, 2, -2.0f * offsetX, 4.0f * offsetX, 4.0f * offsetY + 0.12f, &box);
	CardHouseThickVerticalRow(worldId, 2, -2.0f * offsetX, offsetX, 5.0f * offsetY + 0.16f, alpha, &box);
	CardHouseThickHorizontalRow(worldId, 1, -0.0f * offsetX, 4.0f * offsetX, 6.0f * offsetY + 0.20f, &box);
	CardHouseThickVerticalRow(worldId, 1, -0.0f * offsetX, offsetX, 7.0f * offsetY + 0.24f, alpha, &box);
	Print("card-house-thick", worldId);
	b3DestroyWorld(worldId);
}

static void CardHouse(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.7f;
	float cardHeight = 0.2f;
	float cardThickness = 0.001f;
	float cardDepth = 0.1f;
	float angle0 = 25.0f * B3_PI / 180.0f;
	float angle1 = -25.0f * B3_PI / 180.0f;
	float angle2 = 0.5f * B3_PI;
	b3BoxHull cardBox = b3MakeBoxHull(cardThickness, cardHeight, cardDepth);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	int count = 5;
	float z0 = 0.0f;
	float y = cardHeight - 0.02f;
	while (count != 0)
	{
		float z = z0;
		for (int i = 0; i < count; ++i)
		{
			if (i != count - 1)
			{
				bodyDef.position = (b3Vec3){z + 0.25f, y + cardHeight - 0.015f, 0.0f};
				bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle2);
				b3BodyId body = b3CreateBody(worldId, &bodyDef);
				b3CreateHullShape(body, &shapeDef, &cardBox.base);
			}
			bodyDef.position = (b3Vec3){z, y, 0.0f};
			bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle1);
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &cardBox.base);
			z += 0.175f;
			bodyDef.position = (b3Vec3){z, y, 0.0f};
			bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle0);
			body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &cardBox.base);
			z += 0.175f;
		}
		y += cardHeight * 2.0f - 0.03f;
		z0 += 0.175f;
		--count;
	}
	Print("card-house", worldId);
	b3DestroyWorld(worldId);
}

static void JengaStack(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 60.0f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.01f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BoxHull box = b3MakeBoxHull(2.5f, 0.25f, 0.25f);
	for (int i = 0; i < 40; ++i)
	{
		float alpha = (i & 1) == 1 ? 0.0f : 0.5f * B3_PI;
		float x = (i & 1) == 0 ? 1.75f : 0.0f;
		float z = (i & 1) == 0 ? 0.0f : 1.75f;
		bodyDef.position = (b3Vec3){x, 0.5f * i + 0.25f, z};
		bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, alpha);
		b3BodyId body1 = b3CreateBody(worldId, &bodyDef);
		bodyDef.position = (b3Vec3){-x, 0.5f * i + 0.25f, -z};
		bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, alpha);
		b3BodyId body2 = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body1, &shapeDef, &box.base);
		b3CreateHullShape(body2, &shapeDef, &box.base);
	}
	Print("jenga-stack", worldId);
	b3DestroyWorld(worldId);
}

static void Dominoes(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 80.0f);
	b3BoxHull box = b3MakeBoxHull(0.2f, 0.8f, 0.05f);
	for (int ring = 0; ring < 30; ++ring)
	{
		float radius = 7.0f + 1.1f * ring;
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		for (float alpha = 0.0f; alpha <= 360.0f; alpha += 2.0f)
		{
			b3CosSin cs = b3ComputeCosSin(B3_DEG_TO_RAD * alpha);
			b3Pos position = {radius * cs.cosine, 0.8f, radius * cs.sine};
			b3Vec3 normal = {cs.cosine, 0.0f, cs.sine};
			position = b3OffsetPos(position, b3MulSV(-alpha / 630.0f, normal));
			bodyDef.position = position;
			bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -B3_DEG_TO_RAD * alpha);
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &box.base);
			if (alpha == 0.0f)
			{
				b3Body_ApplyLinearImpulse(body, (b3Vec3){0.0f, 0.0f, 25.0f},
					b3OffsetPos(position, (b3Vec3){0.0f, 0.8f, 0.0f}), true);
			}
		}
	}
	Print("dominoes", worldId);
	b3DestroyWorld(worldId);
}

static void Arch(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 40.0f);
	b3Vec3 ps1[9] = {
		{16.0f, 0.0f, 0.0f}, {14.93803712795643f, 5.133601056842984f, 0.0f},
		{13.79871746027416f, 10.24928069555078f, 0.0f}, {12.56252963284711f, 15.34107019122473f, 0.0f},
		{11.20040987372525f, 20.39856541571217f, 0.0f}, {9.66521217819836f, 25.40369899225096f, 0.0f},
		{7.87179930638133f, 30.3179337000085f, 0.0f}, {5.635199558196225f, 35.03820717801641f, 0.0f},
		{2.405937953536585f, 39.09554102558315f, 0.0f}
	};
	b3Vec3 ps2[9] = {
		{24.0f, 0.0f, 0.0f}, {22.33619528222415f, 6.02299846205841f, 0.0f},
		{20.54936888969905f, 12.00964361211476f, 0.0f}, {18.60854610798073f, 17.9470321677465f, 0.0f},
		{16.46769273811807f, 23.81367936585418f, 0.0f}, {14.05325025774858f, 29.57079353071012f, 0.0f},
		{11.23551045834022f, 35.13775818285372f, 0.0f}, {7.752568160730571f, 40.30450679009583f, 0.0f},
		{3.016931552701656f, 44.28891593799322f, 0.0f}
	};
	for (int i = 0; i < 9; ++i)
	{
		ps1[i].x *= 0.25f; ps1[i].y *= 0.25f;
		ps2[i].x *= 0.25f; ps2[i].y *= 0.25f;
	}
	float halfDepth = 0.5f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 200.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	for (int i = 0; i < 8; ++i)
	{
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3Vec3 points[8] = {
			{ps1[i].x, ps1[i].y, -halfDepth}, {ps2[i].x, ps2[i].y, -halfDepth},
			{ps2[i + 1].x, ps2[i + 1].y, -halfDepth}, {ps1[i + 1].x, ps1[i + 1].y, -halfDepth},
			{ps1[i].x, ps1[i].y, halfDepth}, {ps2[i].x, ps2[i].y, halfDepth},
			{ps2[i + 1].x, ps2[i + 1].y, halfDepth}, {ps1[i + 1].x, ps1[i + 1].y, halfDepth}
		};
		b3HullData* hull = b3CreateHull(points, 8, 8);
		b3CreateHullShape(body, &shapeDef, hull);
		b3DestroyHull(hull);
	}
	for (int i = 0; i < 8; ++i)
	{
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3Vec3 points[8] = {
			{-ps2[i].x, ps2[i].y, -halfDepth}, {-ps1[i].x, ps1[i].y, -halfDepth},
			{-ps1[i + 1].x, ps1[i + 1].y, -halfDepth}, {-ps2[i + 1].x, ps2[i + 1].y, -halfDepth},
			{-ps2[i].x, ps2[i].y, halfDepth}, {-ps1[i].x, ps1[i].y, halfDepth},
			{-ps1[i + 1].x, ps1[i + 1].y, halfDepth}, {-ps2[i + 1].x, ps2[i + 1].y, halfDepth}
		};
		b3HullData* hull = b3CreateHull(points, 8, 8);
		b3CreateHullShape(body, &shapeDef, hull);
		b3DestroyHull(hull);
	}
	{
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3Vec3 points[8] = {
			{ps1[8].x, ps1[8].y, -halfDepth}, {ps2[8].x, ps2[8].y, -halfDepth},
			{-ps2[8].x, ps2[8].y, -halfDepth}, {-ps1[8].x, ps1[8].y, -halfDepth},
			{ps1[8].x, ps1[8].y, halfDepth}, {ps2[8].x, ps2[8].y, halfDepth},
			{-ps2[8].x, ps2[8].y, halfDepth}, {-ps1[8].x, ps1[8].y, halfDepth}
		};
		b3HullData* hull = b3CreateHull(points, 8, 8);
		b3CreateHullShape(body, &shapeDef, hull);
		b3DestroyHull(hull);
	}
	b3BoxHull box = b3MakeBoxHull(2.0f, 0.5f, halfDepth);
	for (int i = 0; i < 4; ++i)
	{
		bodyDef.position = (b3Vec3){0.0f, 0.5f + ps2[8].y + i, 0.0f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box.base);
	}
	Print("arch", worldId);
	b3DestroyWorld(worldId);
}

static void DoubleDomino(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BoxHull box = b3MakeBoxHull(0.125f, 0.5f, 0.25f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.6f;
	shapeDef.density = 4.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	int count = 15;
	float x = -0.5f * count;
	for (int i = 0; i < count; ++i)
	{
		bodyDef.position = (b3Vec3){x, 0.5f, 0.0f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box.base);
		if (i == 0)
		{
			b3Body_ApplyLinearImpulse(body, (b3Vec3){0.2f, 0.0f, 0.0f},
				(b3Vec3){x, 1.0f, 0.0f}, true);
		}
		x += 1.01f;
	}
	Print("double-domino", worldId);
	b3DestroyWorld(worldId);
}

static void SpinningBooks(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	b3BoxHull box = b3MakeBoxHull(0.35f, 0.08f, 0.5f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.gravityScale = 0.0f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	bodyDef.position = (b3Vec3){-2.0f, 2.0f, 0.0f};
	bodyDef.angularVelocity = (b3Vec3){5.0f, 0.01f, 0.01f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	bodyDef.position = (b3Vec3){0.0f, 2.0f, 0.0f};
	bodyDef.angularVelocity = (b3Vec3){0.01f, 5.0f, 0.01f};
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	bodyDef.position = (b3Vec3){2.0f, 2.0f, 0.0f};
	bodyDef.angularVelocity = (b3Vec3){0.01f, 0.01f, -5.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	Print("spinning-books", worldId);
	b3DestroyWorld(worldId);
}

static void LockMixing(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BoxHull cube = b3MakeBoxHull(1.0f, 1.0f, 1.0f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.name = "free";
	bodyDef.position = (b3Vec3){0.0f, 2.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &cube.base);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.name = "angular xz";
	bodyDef.position = (b3Vec3){2.0f, 2.0f, 0.0f};
	bodyDef.motionLocks.angularX = true;
	bodyDef.motionLocks.angularZ = true;
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &cube.base);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.name = "linear xyz";
	bodyDef.position = (b3Vec3){-2.0f, 2.0f, 0.0f};
	bodyDef.motionLocks.linearX = true;
	bodyDef.motionLocks.linearY = true;
	bodyDef.motionLocks.linearZ = true;
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &cube.base);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.name = "full";
	bodyDef.position = (b3Vec3){0.0f, 1.0f, 2.0f};
	bodyDef.motionLocks.linearX = true;
	bodyDef.motionLocks.linearY = true;
	bodyDef.motionLocks.linearZ = true;
	bodyDef.motionLocks.angularX = true;
	bodyDef.motionLocks.angularY = true;
	bodyDef.motionLocks.angularZ = true;
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &cube.base);
	bodyDef = b3DefaultBodyDef();
	bodyDef.name = "static";
	bodyDef.position = (b3Vec3){0.0f, 1.0f, -3.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &cube.base);
	Print("lock-mixing", worldId);
	StepTwiceAndPrint("lock-mixing-step2", worldId);
	b3DestroyWorld(worldId);
}

static void FixedRotation(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3Capsule capsule = {{0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, 0.3f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Vec3){0.0f, 0.5f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3CreateCapsuleShape(body, &shapeDef, &capsule);
	bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Vec3){0.3f, 0.5f, 0.0f};
	bodyDef.type = b3_dynamicBody;
	bodyDef.gravityScale = 0.0f;
	bodyDef.enableSleep = false;
	bodyDef.motionLocks.angularX = true;
	bodyDef.motionLocks.angularY = true;
	bodyDef.motionLocks.angularZ = true;
	capsule.radius = 0.2f;
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateCapsuleShape(body, &shapeDef, &capsule);
	Print("fixed-rotation", worldId);
	StepTwiceAndPrint("fixed-rotation-step2", worldId);
	b3DestroyWorld(worldId);
}

static void ThinWall(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 40.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	bodyDef.position = (b3Vec3){0.0f, 10.0f, 0.0f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 90.0f * B3_DEG_TO_RAD);
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3BoxHull wall = b3MakeBoxHull(10.0f, 0.1f, 10.0f);
	b3CreateHullShape(body, &shapeDef, &wall.base);
	bodyDef.type = b3_dynamicBody;
	bodyDef.rotation = b3Quat_identity;
	shapeDef.baseMaterial.rollingResistance = 0.1f;
	bodyDef.position = (b3Vec3){-5.0f, 10.0f, 20.0f};
	bodyDef.linearVelocity = (b3Vec3){0.0f, 0.0f, -180.0f};
	bodyDef.angularVelocity = (b3Vec3){20.0f, 0.0f, 0.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3Sphere sphere = {b3Vec3_zero, 0.1f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	bodyDef.position = (b3Vec3){0.0f, 10.0f, 20.0f};
	bodyDef.linearVelocity = (b3Vec3){0.0f, 0.0f, -180.0f};
	bodyDef.angularVelocity = (b3Vec3){20.0f, -5.0f, 0.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3Capsule capsule = {{-0.3f, 0.0f, 0.0f}, {0.3f, 0.0f, 0.0f}, 0.1f};
	b3CreateCapsuleShape(body, &shapeDef, &capsule);
	bodyDef.position = (b3Vec3){5.0f, 10.0f, 20.0f};
	bodyDef.linearVelocity = (b3Vec3){0.0f, 0.0f, -180.0f};
	bodyDef.angularVelocity = (b3Vec3){20.0f, 5.0f, 0.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3BoxHull box = b3MakeBoxHull(0.4f, 0.1f, 0.1f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	Print("thin-wall", worldId);
	StepTwiceAndPrint("thin-wall-step2", worldId);
	b3DestroyWorld(worldId);
}

static void HighMassRatio1(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 50.0f);
	float extent = 1.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BoxHull box = b3MakeBoxHull(extent, extent, extent);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	for (int j = 0; j < 3; ++j)
	{
		int count = 10;
		float offset = -20.0f * extent + 2.0f * (count + 1.0f) * extent * j;
		float y = extent;
		while (count > 0)
		{
			for (int i = 0; i < count; ++i)
			{
				float coefficient = i - 0.5f * count;
				float yy = count == 1 ? y + 2.0f : y;
				bodyDef.position = (b3Vec3){2.0f * coefficient * extent + offset, yy, 0.0f};
				b3BodyId body = b3CreateBody(worldId, &bodyDef);
				shapeDef.density = count == 1 ? (j + 1.0f) * 100.0f : 1.0f;
				b3CreateHullShape(body, &shapeDef, &box.base);
			}
			--count;
			y += 2.0f * extent;
		}
	}
	Print("high-mass-ratio-1", worldId);
	StepTwiceAndPrint("high-mass-ratio-1-step2", worldId);
	b3DestroyWorld(worldId);
}

static void TinyPyramid(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	float extent = 0.025f;
	int baseCount = 30;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull(extent, extent, extent);
	for (int i = 0; i < baseCount; ++i)
	{
		float y = (2.0f * i + 1.0f) * extent;
		for (int j = i; j < baseCount; ++j)
		{
			float x = (i + 1.0f) * extent + 2.0f * (j - i) * extent - baseCount * extent;
			bodyDef.position = (b3Vec3){x, y, 0.0f};
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &box.base);
		}
	}
	Print("tiny-pyramid", worldId);
	b3DestroyWorld(worldId);
}

static void OverlapRecovery(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	int baseCount = 4;
	float overlap = 0.25f;
	float extent = 0.5f;
	float speed = 3.0f;
	float hertz = 30.0f;
	float dampingRatio = 10.0f;
	b3World_SetContactTuning(worldId, hertz, dampingRatio, speed);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3BoxHull box = b3MakeBoxHull(extent, extent, extent);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	float fraction = 1.0f - overlap;
	float y = extent;
	for (int i = 0; i < baseCount; ++i)
	{
		float x = fraction * extent * (i - baseCount);
		for (int j = i; j < baseCount; ++j)
		{
			bodyDef.position = (b3Vec3){x, y, 0.0f};
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &box.base);
			x += 2.0f * fraction * extent;
		}
		y += 2.0f * fraction * extent;
	}
	Print("overlap-recovery", worldId);
	b3DestroyWorld(worldId);
}

static void OverflowColorPile(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3BoxHull groundBox = b3MakeBoxHull(20.0f, 1.0f, 20.0f);
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateHullShape(ground, &groundShape, &groundBox.base);
	float hubHalfX = 0.5f;
	float hubHalfY = 2.5f;
	float hubHalfZ = 0.5f;
	b3BodyDef hubDef = b3DefaultBodyDef();
	hubDef.type = b3_dynamicBody;
	hubDef.position = (b3Vec3){0.0f, hubHalfY, 0.0f};
	b3BodyId hub = b3CreateBody(worldId, &hubDef);
	b3BoxHull hubBox = b3MakeBoxHull(hubHalfX, hubHalfY, hubHalfZ);
	b3ShapeDef hubShape = b3DefaultShapeDef();
	hubShape.density = 50.0f;
	b3CreateHullShape(hub, &hubShape, &hubBox.base);
	float neighborHalf = 0.2f;
	float ringRadius = hubHalfX + neighborHalf - 0.03f;
	b3BoxHull neighborBox = b3MakeBoxHull(neighborHalf, neighborHalf, neighborHalf);
	b3ShapeDef neighborShape = b3DefaultShapeDef();
	float ringSpacing = 0.5f;
	float baseY = neighborHalf + 0.05f;
	for (int ring = 0; ring < 5; ++ring)
	{
		float y = baseY + ringSpacing * ring;
		float thetaOffset = (ring & 1) ? B3_PI / 5 : 0.0f;
		for (int slot = 0; slot < 5; ++slot)
		{
			float theta = thetaOffset + (2.0f * B3_PI * slot) / 5;
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = (b3Vec3){ringRadius * cosf(theta), y, ringRadius * sinf(theta)};
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &neighborShape, &neighborBox.base);
		}
	}
	Print("overflow-color-pile", worldId);
	for (int i = 0; i < 10; ++i)
	{
		b3World_Step(worldId, 1.0f / 60.0f, 4);
	}
	b3Counters counters = b3World_GetCounters(worldId);
	printf("overflow-color-pile-step10 %d %d\n", counters.contactCount,
		counters.colorCounts[B3_GRAPH_COLOR_COUNT - 1]);
	b3DestroyWorld(worldId);
}

static void SensorVisitSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 12.5f, 0.0f};
	b3BodyId visitor = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableSensorEvents = true;
	b3BoxHull visitorBox = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	b3CreateHullShape(visitor, &shapeDef, &visitorBox.base);
	bodyDef.type = b3_kinematicBody;
	bodyDef.position = (b3Vec3){0.0f, 2.0f, 0.0f};
	bodyDef.linearVelocity = b3Vec3_zero;
	b3BodyId sensorBody = b3CreateBody(worldId, &bodyDef);
	shapeDef.isSensor = true;
	shapeDef.enableSensorEvents = true;
	b3BoxHull sensorBox = b3MakeBoxHull(2.0f, 2.0f, 2.0f);
	b3CreateHullShape(sensorBody, &shapeDef, &sensorBox.base);
	Print("sensor-visit", worldId);
	b3DestroyWorld(worldId);
}

static void HitEventSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3MeshData* grid = b3CreateGridMesh(20, 20, 8.0f, 6, true);
	b3SurfaceMaterial materials[6];
	for (int i = 0; i < 6; ++i)
	{
		materials[i] = b3DefaultSurfaceMaterial();
		materials[i].userMaterialId = i + 1;
	}
	b3ShapeDef groundShape = b3DefaultShapeDef();
	groundShape.materials = materials;
	groundShape.materialCount = 6;
	b3CreateMeshShape(ground, &groundShape, grid, b3Vec3_one);
	b3WeldJointDef jointDef = b3DefaultWeldJointDef();
	jointDef.angularHertz = 10.0f;
	jointDef.angularDampingRatio = 2.0f;
	float radius = 0.75f;
	float y = radius;
	float length = 1.5f;
	float offset = 0.05f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableHitEvents = true;
	shapeDef.baseMaterial.rollingResistance = 0.2f;
	shapeDef.baseMaterial.userMaterialId = 42;
	shapeDef.updateBodyMass = false;
	b3Pos origin = b3Pos_zero;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = origin;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	float velocityScale = 0.5f;
	for (int i = 0; i < 22; ++i)
	{
		b3Capsule capsule = {{offset, y, 0.0f}, {0.0f, y + length, -offset}, radius};
		b3CreateCapsuleShape(body, &shapeDef, &capsule);
		if ((i + 1) % 3 == 0 || i == 21)
		{
			b3Body_ApplyMassFromShapes(body);
			b3Pos center = b3Body_GetWorldCenter(body);
			b3Vec3 omega = {0.0f, 0.0f, -velocityScale};
			b3Vec3 velocity = b3Cross(omega, b3SubPos(center, origin));
			b3Body_SetAngularVelocity(body, omega);
			b3Body_SetLinearVelocity(body, velocity);
			if (i < 21)
			{
				b3BodyId previous = body;
				body = b3CreateBody(worldId, &bodyDef);
				jointDef.base.bodyIdA = previous;
				jointDef.base.bodyIdB = body;
				jointDef.base.localFrameA.p = (b3Vec3){0.0f, y + length + radius, 0.0f};
				jointDef.base.localFrameB.p = (b3Vec3){0.0f, y + length + radius, 0.0f};
				b3CreateWeldJoint(worldId, &jointDef);
				velocityScale *= 0.75f;
			}
		}
		y += length + 2.0f * radius;
		radius = 0.95f * radius;
		offset = -offset;
	}
	Print("hit-event", worldId);
	b3DestroyWorld(worldId);
	b3DestroyMesh(grid);
}

static void MoveEventSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 40.0f);
	b3Pos pivot = {0.0f, 1.0f, 0.0f};
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = pivot;
	bodyDef.name = "big box";
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.enableHitEvents = true;
	b3Transform transform = {{0.0f, 10.0f, 0.0f}, b3Quat_identity};
	b3BoxHull dynamicBox = b3MakeTransformedBoxHull(0.5f, 10.0f, 0.5f, transform);
	b3CreateHullShape(body, &shapeDef, &dynamicBox.base);
	b3Pos center = b3Body_GetWorldCenter(body);
	b3Vec3 r = b3SubPos(pivot, center);
	float rr = b3LengthSquared(r);
	if (rr > 0.0f)
	{
		b3Vec3 velocity = {-10.0f, 0.0f, 0.0f};
		b3Vec3 omega = b3MulSV(1.0f / rr, b3Cross(velocity, r));
		b3Body_SetAngularVelocity(body, omega);
		b3Body_SetLinearVelocity(body, velocity);
	}
	Print("move-event", worldId);
	b3DestroyWorld(worldId);
}

static void ConfigureJointThreshold(b3JointDef* joint, int index)
{
	joint->forceThreshold = 3000.0f;
	joint->torqueThreshold = 10000.0f;
	joint->collideConnected = true;
	joint->userData = (void*)(intptr_t)index;
}

static void JointEventSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.enableSleep = false;
	b3BoxHull box = b3MakeBoxHull(1.0f, 1.0f, 0.5f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	float x = -12.5f;
	float y = 10.0f;
	bodyDef.position = (b3Vec3){x, y, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3DistanceJointDef distance = b3DefaultDistanceJointDef();
	distance.base.bodyIdA = ground;
	distance.base.bodyIdB = body;
	distance.base.localFrameA.p = b3Body_GetLocalPoint(ground, (b3Vec3){x, y + 3.0f, 0.0f});
	distance.base.localFrameB.p = b3Body_GetLocalPoint(body, (b3Vec3){x, y + 1.0f, 0.0f});
	distance.length = 2.0f;
	ConfigureJointThreshold(&distance.base, 0);
	b3CreateDistanceJoint(worldId, &distance);
	x += 10.0f;
	bodyDef.position = (b3Vec3){x, y, 0.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3Pos pivot = {x - 1.0f, y, 0.0f};
	b3PrismaticJointDef prismatic = b3DefaultPrismaticJointDef();
	prismatic.base.bodyIdA = ground;
	prismatic.base.bodyIdB = body;
	prismatic.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
	prismatic.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
	ConfigureJointThreshold(&prismatic.base, 2);
	b3CreatePrismaticJoint(worldId, &prismatic);
	x += 5.0f;
	bodyDef.position = (b3Vec3){x, y, 0.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	pivot = (b3Pos){x - 1.0f, y, 0.0f};
	b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
	revolute.base.bodyIdA = ground;
	revolute.base.bodyIdB = body;
	revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
	revolute.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
	ConfigureJointThreshold(&revolute.base, 3);
	b3CreateRevoluteJoint(worldId, &revolute);
	x += 5.0f;
	bodyDef.position = (b3Vec3){x, y, 0.0f};
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	pivot = (b3Pos){x - 1.0f, y, 0.0f};
	b3WeldJointDef weld = b3DefaultWeldJointDef();
	weld.base.bodyIdA = ground;
	weld.base.bodyIdB = body;
	weld.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
	weld.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
	weld.angularHertz = 2.0f;
	weld.angularDampingRatio = 0.5f;
	ConfigureJointThreshold(&weld.base, 4);
	b3CreateWeldJoint(worldId, &weld);
	Print("joint-event", worldId);
	b3DestroyWorld(worldId);
}

static void PersistentContactSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3MeshData* mesh = b3CreateGridMesh(20, 20, 2.0f, 2, true);
	b3ShapeDef groundShape = b3DefaultShapeDef();
	b3CreateMeshShape(ground, &groundShape, mesh, b3Vec3_one);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){-18.0f, 1.0f, 0.5f};
	bodyDef.linearVelocity = (b3Vec3){4.0f, 0.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 20.0f;
	shapeDef.enableContactEvents = true;
	shapeDef.baseMaterial.rollingResistance = 0.01f;
	b3Sphere sphere = {b3Vec3_zero, 0.5f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	Print("persistent-contact", worldId);
	b3DestroyWorld(worldId);
	b3DestroyMesh(mesh);
}

static float FirstSensorHitSpeed(void)
{
	uint32_t x = 12345;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	float r = (float)(x % 32768);
	r /= 32767.0f;
	return 100.0f * r + 200.0f;
}

static void SensorHitsSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.name = "ground";
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Transform wallTransform = {{10.0f, 5.0f, 0.0f}, b3Quat_identity};
	b3BoxHull wall = b3MakeTransformedBoxHull(0.1f, 5.0f, 5.0f, wallTransform);
	b3CreateHullShape(ground, &shapeDef, &wall.base);
	b3MeshData* grid = b3CreateGridMesh(2, 2, 5.0f, 0, true);
	b3ShapeDef sensorDef = b3DefaultShapeDef();
	sensorDef.isSensor = true;
	sensorDef.enableSensorEvents = true;
	b3BodyDef staticDef = b3DefaultBodyDef();
	staticDef.name = "static sensor";
	staticDef.position = (b3Vec3){-4.0f, 6.0f, 0.0f};
	staticDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
	b3BodyId staticBody = b3CreateBody(worldId, &staticDef);
	b3CreateMeshShape(staticBody, &sensorDef, grid, b3Vec3_one);
	b3BodyDef kinematicDef = b3DefaultBodyDef();
	kinematicDef.name = "kinematic sensor";
	kinematicDef.type = b3_kinematicBody;
	kinematicDef.position = (b3Vec3){0.0f, 6.0f, 0.0f};
	kinematicDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
	kinematicDef.linearVelocity = (b3Vec3){0.5f, 0.0f, 0.0f};
	b3BodyId kinematicBody = b3CreateBody(worldId, &kinematicDef);
	b3CreateMeshShape(kinematicBody, &sensorDef, grid, b3Vec3_one);
	b3BodyDef dynamicDef = b3DefaultBodyDef();
	dynamicDef.name = "dynamic sensor";
	dynamicDef.type = b3_dynamicBody;
	dynamicDef.position = (b3Vec3){4.0f, 1.0f, 0.0f};
	b3BodyId dynamicBody = b3CreateBody(worldId, &dynamicDef);
	b3Capsule capsule = {{0.0f, 1.0f, 0.0f}, {0.0f, 9.0f, 0.0f}, 0.1f};
	b3CreateCapsuleShape(dynamicBody, &sensorDef, &capsule);
	b3Pos pivot = {4.0f, 7.0f, 0.0f};
	b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = dynamicBody;
	jointDef.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
	jointDef.base.localFrameB.p = b3Body_GetLocalPoint(dynamicBody, pivot);
	jointDef.enableMotor = true;
	jointDef.maxMotorForce = 1000.0f;
	jointDef.motorSpeed = 0.5f;
	b3CreatePrismaticJoint(worldId, &jointDef);
	b3BodyDef visitorDef = b3DefaultBodyDef();
	visitorDef.type = b3_dynamicBody;
	visitorDef.position = (b3Vec3){-26.7f, 6.0f, 0.0f};
	visitorDef.linearVelocity = (b3Vec3){FirstSensorHitSpeed(), 0.0f, 0.0f};
	visitorDef.isBullet = true;
	b3BodyId visitor = b3CreateBody(worldId, &visitorDef);
	b3ShapeDef visitorShape = b3DefaultShapeDef();
	visitorShape.enableSensorEvents = true;
	visitorShape.baseMaterial.friction = 0.8f;
	visitorShape.baseMaterial.rollingResistance = 0.01f;
	b3Sphere sphere = {b3Vec3_zero, 0.25f};
	b3CreateSphereShape(visitor, &visitorShape, &sphere);
	Print("sensor-hits", worldId);
	b3DestroyWorld(worldId);
	b3DestroyMesh(grid);
}

static void DistanceJointSample(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId jointGround = b3CreateBody(worldId, &groundDef);
	float length = 1.0f;
	float yOffset = 20.0f;
	b3Sphere sphere = {b3Vec3_zero, 0.25f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 20.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.angularDamping = 1.0f;
	bodyDef.position = (b3Vec3){length, yOffset, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3CreateSphereShape(body, &shapeDef, &sphere);
	b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
	jointDef.hertz = 5.0f;
	jointDef.dampingRatio = 0.5f;
	jointDef.length = length;
	jointDef.lowerSpringForce = -2000.0f;
	jointDef.upperSpringForce = 100.0f;
	jointDef.minLength = length;
	jointDef.maxLength = length;
	jointDef.enableSpring = false;
	jointDef.enableLimit = false;
	jointDef.base.bodyIdA = jointGround;
	jointDef.base.bodyIdB = body;
	jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointGround, (b3Vec3){0.0f, yOffset, 0.0f});
	jointDef.base.localFrameB.p = b3Body_GetLocalPoint(body, (b3Vec3){length, yOffset, 0.0f});
	b3CreateDistanceJoint(worldId, &jointDef);
	Print("distance-joint", worldId);
	StepTwiceAndPrint("distance-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void FilterJointSample(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){2.0f, 4.0f, 0.0f};
	b3BodyId bodyA = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	b3CreateHullShape(bodyA, &shapeDef, &box.base);
	bodyDef.position = (b3Vec3){-2.0f, 4.0f, 0.0f};
	b3BodyId bodyB = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(bodyB, &shapeDef, &box.base);
	b3FilterJointDef jointDef = b3DefaultFilterJointDef();
	jointDef.base.bodyIdA = bodyA;
	jointDef.base.bodyIdB = bodyB;
	b3CreateFilterJoint(worldId, &jointDef);
	Print("filter-joint", worldId);
	StepTwiceAndPrint("filter-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void BodyTypeSample(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyId groundId = AddGround(worldId, 20.0f);
	b3BodyType type = b3_dynamicBody;
	bool enabled = true;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){-2.0f, 3.0f, 0.0f};
	bodyDef.name = "attach1";
	b3BodyId attachment = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	b3BoxHull box = b3MakeBoxHull(0.5f, 2.0f, 0.5f);
	b3CreateHullShape(attachment, &shapeDef, &box.base);

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.isEnabled = enabled;
	bodyDef.position = (b3Vec3){3.0f, 3.0f, 0.0f};
	bodyDef.name = "attach2";
	b3BodyId attachment2 = b3CreateBody(worldId, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	box = b3MakeBoxHull(0.5f, 2.0f, 0.5f);
	b3CreateHullShape(attachment2, &shapeDef, &box.base);

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.isEnabled = enabled;
	bodyDef.position = (b3Vec3){-4.0f, 5.0f, 0.0f};
	bodyDef.name = "platform";
	b3BodyId platform = b3CreateBody(worldId, &bodyDef);
	b3Transform hullTransform = {
		.p = (b3Vec3){4.0f, 0.0f, 0.0f},
		.q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI),
	};
	box = b3MakeTransformedBoxHull(0.5f, 4.0f, 0.5f, hullTransform);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	b3CreateHullShape(platform, &shapeDef, &box.base);

	b3RevoluteJointDef revoluteDef = b3DefaultRevoluteJointDef();
	b3Pos pivot = {-2.0f, 5.0f, 0.0f};
	revoluteDef.base.bodyIdA = attachment;
	revoluteDef.base.bodyIdB = platform;
	revoluteDef.base.localFrameA.p = b3Body_GetLocalPoint(attachment, pivot);
	revoluteDef.base.localFrameB.p = b3Body_GetLocalPoint(platform, pivot);
	revoluteDef.maxMotorTorque = 50.0f;
	revoluteDef.enableMotor = true;
	b3CreateRevoluteJoint(worldId, &revoluteDef);
	pivot = (b3Pos){3.0f, 5.0f, 0.0f};
	revoluteDef.base.bodyIdA = attachment2;
	revoluteDef.base.bodyIdB = platform;
	revoluteDef.base.localFrameA.p = b3Body_GetLocalPoint(attachment2, pivot);
	revoluteDef.base.localFrameB.p = b3Body_GetLocalPoint(platform, pivot);
	b3CreateRevoluteJoint(worldId, &revoluteDef);

	b3PrismaticJointDef prismaticDef = b3DefaultPrismaticJointDef();
	b3Pos anchor = {0.0f, 5.0f, 0.0f};
	prismaticDef.base.bodyIdA = groundId;
	prismaticDef.base.bodyIdB = platform;
	prismaticDef.base.localFrameA.p = b3Body_GetLocalPoint(groundId, anchor);
	prismaticDef.base.localFrameB.p = b3Body_GetLocalPoint(platform, anchor);
	prismaticDef.maxMotorForce = 1000.0f;
	prismaticDef.motorSpeed = 0.0f;
	prismaticDef.enableMotor = true;
	prismaticDef.lowerTranslation = -10.0f;
	prismaticDef.upperTranslation = 10.0f;
	prismaticDef.enableLimit = true;
	b3CreatePrismaticJoint(worldId, &prismaticDef);

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){-3.0f, 8.0f, 0.0f};
	bodyDef.name = "crate1";
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	box = b3MakeBoxHull(0.75f, 0.75f, 0.75f);
	b3CreateHullShape(body, &shapeDef, &box.base);

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.isEnabled = enabled;
	bodyDef.position = (b3Vec3){2.0f, 8.0f, 0.0f};
	bodyDef.name = "crate2";
	body = b3CreateBody(worldId, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	box = b3MakeBoxHull(0.75f, 0.75f, 0.75f);
	b3CreateHullShape(body, &shapeDef, &box.base);

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.isEnabled = enabled;
	bodyDef.position = (b3Vec3){8.0f, 0.2f, 0.0f};
	bodyDef.name = "debris";
	body = b3CreateBody(worldId, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	b3Capsule capsule = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 0.25f};
	b3CreateCapsuleShape(body, &shapeDef, &capsule);

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.isEnabled = enabled;
	bodyDef.position = (b3Vec3){-8.0f, 12.0f, 0.0f};
	bodyDef.gravityScale = 0.0f;
	bodyDef.name = "floater";
	body = b3CreateBody(worldId, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	b3Sphere sphere = {{0.0f, 0.5f, 0.0f}, 0.25f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	Print("body-type", worldId);
	StepTwiceAndPrint("body-type-step2", worldId);
	b3DestroyWorld(worldId);
}

static void WeebleSample(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 30.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 3.0f, 0.0f};
	b3BodyId weeble = b3CreateBody(worldId, &bodyDef);
	b3Capsule capsule = {{0.0f, -1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, 1.0f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.1f;
	b3CreateCapsuleShape(weeble, &shapeDef, &capsule);
	float mass = b3Body_GetMass(weeble);
	b3Matrix3 inertia = b3Body_GetLocalRotationalInertia(weeble);
	b3Vec3 offset = {0.0f, -1.5f, 0.0f};
	b3MassData massData = {
		.mass = mass,
		.center = offset,
		.inertia = b3AddMM(inertia, b3Steiner(mass, offset)),
	};
	b3Body_SetMassData(weeble, massData);
	Print("weeble", worldId);
	StepTwiceAndPrint("weeble-step2", worldId);
	b3DestroyWorld(worldId);
}

static void DisableBodySample(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	float linkRadius = 0.1f;
	float linkLength = 5.0f * linkRadius;
	b3Capsule capsule = {{0.0f, 0.0f, 0.0f}, {0.0f, -linkLength, 0.0f}, linkRadius};
	b3BodyId bodyIds[4] = {0};
	b3BodyId parentId = {0};
	for (int link = 0; link < 4; ++link)
	{
		bodyDef.position = (b3Vec3){0.0f, (4.0f - link) * linkLength + 1.0f, 0.0f};
		bodyDef.type = B3_IS_NULL(parentId) ? b3_kinematicBody : b3_dynamicBody;
		b3BodyId childId = b3CreateBody(worldId, &bodyDef);
		b3CreateCapsuleShape(childId, &shapeDef, &capsule);
		bodyIds[link] = childId;
		if (B3_IS_NON_NULL(parentId))
		{
			b3WeldJointDef jointDef = b3DefaultWeldJointDef();
			jointDef.base.bodyIdA = parentId;
			jointDef.base.bodyIdB = childId;
			jointDef.base.localFrameA.p = (b3Vec3){0.0f, -linkLength, 0.0f};
			jointDef.angularHertz = 10.0f;
			jointDef.angularDampingRatio = 1.0f;
			b3CreateWeldJoint(worldId, &jointDef);
		}
		parentId = childId;
	}
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){3.0f, 3.0f, 0.0f};
	b3BodyId ball = b3CreateBody(worldId, &bodyDef);
	b3Sphere sphere = {b3Vec3_zero, 0.5f};
	b3CreateSphereShape(ball, &shapeDef, &sphere);
	Print("disable-body", worldId);
	for (int i = 0; i < 2; ++i)
	{
		b3Body_ApplyLinearImpulseToCenter(bodyIds[2], (b3Vec3){0.0f, 0.1f, 0.0f}, true);
		b3World_Step(worldId, 1.0f / 60.0f, 4);
	}
	Print("disable-body-step2", worldId);
	b3DestroyWorld(worldId);
}

static void KinematicSample(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	float amplitude = 2.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_kinematicBody;
	bodyDef.position = (b3Vec3){2.0f * amplitude, amplitude + 1.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3BoxHull box = b3MakeBoxHull(0.1f, 1.0f, 0.2f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape(body, &shapeDef, &box.base);
	Print("kinematic", worldId);
	float time = 0.0f;
	for (int i = 0; i < 124; ++i)
	{
		float timeStep = 1.0f / 60.0f;
		if (time > 2.0f)
		{
			float t = time - 2.0f;
			b3Pos point = {
				2.0f * amplitude * cosf(t),
				amplitude * (sinf(2.0f * t) + 1.0f) + 1.0f,
				0.0f,
			};
			b3Quat rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 2.0f * t);
			b3Body_SetTargetTransform(body, (b3WorldTransform){point, rotation}, timeStep, true);
		}
		b3World_Step(worldId, timeStep, 4);
		time += timeStep;
	}
	Print("kinematic-step124", worldId);
	PrintBody("kinematic-body-step124", body);
	b3DestroyWorld(worldId);
}

static void MotorJointSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position.y = -1.0f;
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3WorldTransform transform = {{0.0f, 10.0f, 0.0f}, b3Quat_identity};
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_kinematicBody;
	bodyDef.position = transform.p;
	b3BodyId target = b3CreateBody(worldId, &bodyDef);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = transform.p;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3BoxHull box = b3MakeBoxHull(1.0f, 0.25f, 0.25f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3MotorJointDef motorDef = b3DefaultMotorJointDef();
	motorDef.base.bodyIdA = target;
	motorDef.base.bodyIdB = body;
	motorDef.linearHertz = 4.0f;
	motorDef.linearDampingRatio = 0.7f;
	motorDef.angularHertz = 4.0f;
	motorDef.angularDampingRatio = 0.7f;
	motorDef.maxSpringForce = 400000.0f;
	motorDef.maxSpringTorque = 500000.0f;
	b3CreateMotorJoint(worldId, &motorDef);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){-2.0f, 2.0f, 0.0f};
	b3BodyId springBody = b3CreateBody(worldId, &bodyDef);
	box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	shapeDef = b3DefaultShapeDef();
	b3CreateHullShape(springBody, &shapeDef, &box.base);
	motorDef = b3DefaultMotorJointDef();
	motorDef.base.bodyIdA = ground;
	motorDef.base.bodyIdB = springBody;
	motorDef.base.localFrameA.p = (b3Vec3){-1.75f, 3.25f, 0.0f};
	motorDef.base.localFrameB.p = (b3Vec3){0.25f, 0.25f, 0.0f};
	motorDef.base.collideConnected = true;
	motorDef.linearHertz = 7.5f;
	motorDef.linearDampingRatio = 0.7f;
	motorDef.angularHertz = 7.5f;
	motorDef.angularDampingRatio = 0.7f;
	motorDef.maxSpringForce = 200000.0f;
	motorDef.maxSpringTorque = 10000.0f;
	b3CreateMotorJoint(worldId, &motorDef);
	Print("motor-joint", worldId);
	for (int i = 0; i < 2; ++i)
	{
		b3Body_SetTargetTransform(target, transform, 1.0f / 60.0f, true);
		b3World_Step(worldId, 1.0f / 60.0f, 4);
	}
	Print("motor-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void PrismaticJointSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 4.0f, 0.0f};
	bodyDef.gravityScale = 0.0f;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull(0.5f, 1.5f, 0.25f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = body;
	jointDef.base.localFrameA.p = (b3Vec3){0.0f, 6.5f, 0.0f};
	jointDef.base.localFrameB.p = (b3Vec3){0.0f, 1.5f, 0.0f};
	jointDef.base.constraintHertz = 120.0f;
	jointDef.enableLimit = false;
	jointDef.lowerTranslation = -1.0f;
	jointDef.upperTranslation = 1.0f;
	jointDef.enableSpring = true;
	jointDef.hertz = 2.0f;
	jointDef.dampingRatio = 0.7f;
	jointDef.targetTranslation = 0.0f;
	jointDef.enableMotor = false;
	jointDef.maxMotorForce = 20.0f;
	jointDef.motorSpeed = 0.0f;
	b3CreatePrismaticJoint(worldId, &jointDef);
	Print("prismatic-joint", worldId);
	StepTwiceAndPrint("prismatic-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void SphericalJointSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 4.0f, 0.0f};
	bodyDef.gravityScale = 0.0f;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 100.0f;
	b3BoxHull box = b3MakeBoxHull(0.5f, 1.5f, 0.25f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = body;
	jointDef.base.drawScale = 2.0f;
	jointDef.base.localFrameA.p = (b3Vec3){0.0f, 6.5f, 0.0f};
	jointDef.base.localFrameB.p = (b3Vec3){0.0f, 1.5f, 0.0f};
	jointDef.enableConeLimit = false;
	jointDef.coneAngle = B3_DEG_TO_RAD * 30.0f;
	jointDef.enableTwistLimit = false;
	jointDef.lowerTwistAngle = B3_DEG_TO_RAD * -35.0f;
	jointDef.upperTwistAngle = B3_DEG_TO_RAD * 35.0f;
	jointDef.enableSpring = true;
	jointDef.hertz = 2.0f;
	jointDef.dampingRatio = 0.7f;
	jointDef.enableMotor = false;
	jointDef.maxMotorTorque = 20.0f;
	jointDef.motorVelocity = b3Vec3_zero;
	b3CreateSphericalJoint(worldId, &jointDef);
	Print("spherical-joint", worldId);
	StepTwiceAndPrint("spherical-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void ParallelJointSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Transform transform = {{0.0f, 5.0f, -20.0f}, b3Quat_identity};
	b3BoxHull box = b3MakeTransformedBoxHull(20.0f, 5.0f, 0.1f, transform);
	b3CreateHullShape(ground, &shapeDef, &box.base);
	transform.p = (b3Vec3){0.0f, 5.0f, 20.0f};
	box = b3MakeTransformedBoxHull(20.0f, 5.0f, 0.1f, transform);
	b3CreateHullShape(ground, &shapeDef, &box.base);
	transform.p = (b3Vec3){-20.0f, 5.0f, 0.0f};
	box = b3MakeTransformedBoxHull(0.1f, 5.0f, 20.0f, transform);
	b3CreateHullShape(ground, &shapeDef, &box.base);
	transform.p = (b3Vec3){20.0f, 5.0f, 0.0f};
	box = b3MakeTransformedBoxHull(0.1f, 5.0f, 20.0f, transform);
	b3CreateHullShape(ground, &shapeDef, &box.base);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 4.0f, 0.0f};
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.25f * B3_PI);
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	box = b3MakeBoxHull(0.5f, 1.5f, 0.25f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3ParallelJointDef jointDef = b3DefaultParallelJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = body;
	jointDef.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
	jointDef.base.localFrameB.q = b3InvMulQuat(bodyDef.rotation, jointDef.base.localFrameA.q);
	jointDef.base.drawScale = 2.0f;
	jointDef.base.collideConnected = true;
	jointDef.hertz = 10.0f;
	jointDef.dampingRatio = 0.7f;
	b3CreateParallelJoint(worldId, &jointDef);
	Print("parallel-joint", worldId);
	StepTwiceAndPrint("parallel-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void RevoluteJointSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 4.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull(0.5f, 1.5f, 0.25f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = body;
	jointDef.base.localFrameA.p = (b3Vec3){0.0f, 6.5f, 0.0f};
	jointDef.base.localFrameB.p = (b3Vec3){0.0f, 1.5f, 0.0f};
	jointDef.base.drawScale = 2.0f;
	jointDef.enableLimit = false;
	jointDef.lowerAngle = B3_DEG_TO_RAD * -35.0f;
	jointDef.upperAngle = B3_DEG_TO_RAD * 35.0f;
	jointDef.enableSpring = false;
	jointDef.hertz = 2.0f;
	jointDef.dampingRatio = 0.7f;
	jointDef.enableMotor = false;
	jointDef.maxMotorTorque = 5000.0f;
	jointDef.motorSpeed = 0.0f;
	b3CreateRevoluteJoint(worldId, &jointDef);
	Print("revolute-joint", worldId);
	StepTwiceAndPrint("revolute-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void WeldJointSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 4.0f, 0.0f};
	bodyDef.gravityScale = 0.0f;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull(0.5f, 1.5f, 0.25f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3WeldJointDef jointDef = b3DefaultWeldJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = body;
	jointDef.base.localFrameA.p = (b3Vec3){0.0f, 6.5f, 0.0f};
	jointDef.base.localFrameB.p = (b3Vec3){0.0f, 1.5f, 0.0f};
	jointDef.base.constraintHertz = 240.0f;
	jointDef.linearHertz = 0.0f;
	jointDef.linearDampingRatio = 0.0f;
	jointDef.angularHertz = 2.0f;
	jointDef.angularDampingRatio = 0.7f;
	jointDef.base.drawScale = 2.0f;
	b3CreateWeldJoint(worldId, &jointDef);
	Print("weld-joint", worldId);
	StepTwiceAndPrint("weld-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void WheelJointSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 2.0f, 0.0f};
	bodyDef.rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, b3Vec3_axisZ);
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3HullData* hull = b3CreateCylinder(0.25f, 0.4f, 0.0f, 12);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape(body, &shapeDef, hull);
	b3DestroyHull(hull);
	b3WheelJointDef jointDef = b3DefaultWheelJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = body;
	jointDef.base.localFrameA.p = (b3Vec3){0.0f, 3.0f, 0.0f};
	jointDef.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, b3Vec3_axisY);
	jointDef.base.localFrameB.p = b3Vec3_zero;
	jointDef.base.localFrameB.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
	jointDef.base.collideConnected = true;
	jointDef.enableSuspensionLimit = false;
	jointDef.lowerSuspensionLimit = -1.0f;
	jointDef.upperSuspensionLimit = 1.0f;
	jointDef.enableSuspensionSpring = false;
	jointDef.suspensionHertz = 2.0f;
	jointDef.suspensionDampingRatio = 0.7f;
	jointDef.enableSpinMotor = false;
	jointDef.maxSpinTorque = 20.0f;
	jointDef.spinSpeed = 0.0f;
	jointDef.enableSteering = false;
	jointDef.steeringHertz = 1.0f;
	jointDef.steeringDampingRatio = 0.7f;
	jointDef.targetSteeringAngle = 0.0f;
	jointDef.maxSteeringTorque = 20.0f;
	jointDef.enableSteeringLimit = false;
	jointDef.lowerSteeringLimit = B3_DEG_TO_RAD * -45.0f;
	jointDef.upperSteeringLimit = B3_DEG_TO_RAD * 45.0f;
	b3CreateWheelJoint(worldId, &jointDef);
	Print("wheel-joint", worldId);
	StepTwiceAndPrint("wheel-joint-step2", worldId);
	b3DestroyWorld(worldId);
}

static void BallAndChainSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	float linkRadius = 0.125f;
	float linkExtent = 0.5f;
	b3Capsule capsule = {{-linkExtent, 0.0f, 0.0f}, {linkExtent, 0.0f, 0.0f}, linkRadius};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	int linkCount = 32;
	bodyDef.type = b3_dynamicBody;
	b3BodyId parent = ground;
	b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
	jointDef.base.localFrameA = b3Transform_identity;
	jointDef.base.localFrameB = (b3Transform){{-linkExtent, 0.0f, 0.0f}, b3Quat_identity};
	jointDef.enableMotor = true;
	jointDef.maxMotorTorque = 10.0f;
	for (int i = 0; i < linkCount; ++i)
	{
		bodyDef.position = (b3Vec3){(1.0f + 2.0f * i) * linkExtent, 0.0f, 0.0f};
		b3BodyId child = b3CreateBody(worldId, &bodyDef);
		b3CreateCapsuleShape(child, &shapeDef, &capsule);
		jointDef.base.bodyIdA = parent;
		jointDef.base.bodyIdB = child;
		b3CreateSphericalJoint(worldId, &jointDef);
		jointDef.base.localFrameA = (b3Transform){{linkExtent, 0.0f, 0.0f}, b3Quat_identity};
		parent = child;
	}
	float sphereRadius = 2.0f;
	bodyDef.position = (b3Vec3){
		(1.0f + 2.0f * linkCount) * linkExtent + sphereRadius - linkExtent, 0.0f, 0.0f};
	b3BodyId ball = b3CreateBody(worldId, &bodyDef);
	b3Sphere sphere = {b3Vec3_zero, sphereRadius};
	b3CreateSphereShape(ball, &shapeDef, &sphere);
	jointDef.base.bodyIdA = parent;
	jointDef.base.bodyIdB = ball;
	jointDef.base.localFrameB = (b3Transform){{-sphereRadius, 0.0f, 0.0f}, b3Quat_identity};
	b3CreateSphericalJoint(worldId, &jointDef);
	Print("ball-and-chain", worldId);
	StepTwiceAndPrint("ball-and-chain-step2", worldId);
	b3DestroyWorld(worldId);
}

static void TopDownFrictionSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3ShapeDef wallDef = b3DefaultShapeDef();
	b3BoxHull wall = b3MakeTransformedBoxHull(10.0f, 0.5f, 4.0f,
		(b3Transform){b3Vec3_zero, b3Quat_identity});
	b3CreateHullShape(ground, &wallDef, &wall.base);
	wall = b3MakeTransformedBoxHull(0.5f, 10.0f, 4.0f,
		(b3Transform){{-10.0f, 10.0f, 0.0f}, b3Quat_identity});
	b3CreateHullShape(ground, &wallDef, &wall.base);
	wall = b3MakeTransformedBoxHull(0.5f, 10.0f, 4.0f,
		(b3Transform){{10.0f, 10.0f, 0.0f}, b3Quat_identity});
	b3CreateHullShape(ground, &wallDef, &wall.base);
	wall = b3MakeTransformedBoxHull(10.0f, 0.5f, 4.0f,
		(b3Transform){{0.0f, 20.0f, 0.0f}, b3Quat_identity});
	b3CreateHullShape(ground, &wallDef, &wall.base);

	b3MotorJointDef jointDef = b3DefaultMotorJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.collideConnected = true;
	jointDef.maxVelocityForce = 1000.0f;
	jointDef.maxVelocityTorque = 1000.0f;
	b3Capsule capsule = {{-0.25f, 0.0f, 0.0f}, {0.25f, 0.0f, 0.0f}, 0.25f};
	b3Sphere sphere = {b3Vec3_zero, 0.35f};
	b3BoxHull cube = b3MakeBoxHull(0.35f, 0.35f, 0.35f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.gravityScale = 0.0f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.restitution = 0.8f;
	float x = -5.0f, y = 15.0f;
	for (int i = 0; i < 10; ++i)
	{
		for (int j = 0; j < 10; ++j)
		{
			bodyDef.position = (b3Vec3){x, y, 0.0f};
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			int remainder = (10 * i + j) % 4;
			if (remainder == 0)
				b3CreateCapsuleShape(body, &shapeDef, &capsule);
			else if (remainder == 1)
				b3CreateSphereShape(body, &shapeDef, &sphere);
			else
				b3CreateHullShape(body, &shapeDef, &cube.base);
			jointDef.base.bodyIdB = body;
			b3CreateMotorJoint(worldId, &jointDef);
			x += 1.0f;
		}
		x = -5.0f;
		y -= 1.0f;
	}
	Print("top-down-friction", worldId);
	StepTwiceAndPrint("top-down-friction-step2", worldId);
	b3DestroyWorld(worldId);
}

static b3JointId CreateDoorJoint(b3WorldId worldId, b3BodyId ground, b3BodyId door,
	b3Quat axisQuat, b3Vec3 frameA, b3Vec3 frameB)
{
	b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = door;
	jointDef.base.localFrameA.p = frameA;
	jointDef.base.localFrameA.q = axisQuat;
	jointDef.base.localFrameB.p = frameB;
	jointDef.base.localFrameB.q = axisQuat;
	jointDef.base.constraintHertz = 120.0f;
	jointDef.base.constraintDampingRatio = 0.0f;
	jointDef.enableLimit = true;
	jointDef.lowerAngle = B3_DEG_TO_RAD * -90.0f;
	jointDef.upperAngle = B3_DEG_TO_RAD * 90.0f;
	jointDef.enableSpring = true;
	jointDef.hertz = 1.0f;
	jointDef.dampingRatio = 0.5f;
	jointDef.enableMotor = false;
	jointDef.maxMotorTorque = 100.0f;
	jointDef.motorSpeed = 0.0f;
	jointDef.base.drawScale = 2.0f;
	return b3CreateRevoluteJoint(worldId, &jointDef);
}

static void DoorSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyId ground = AddGround(worldId, 20.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f, 1.5f, 0.0f};
	bodyDef.gravityScale = 2.0f;
	b3BodyId door = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1000.0f;
	b3BoxHull box = b3MakeBoxHull(0.75f, 1.5f, 0.1f);
	b3CreateHullShape(door, &shapeDef, &box.base);
	b3Quat axisQuat = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
	CreateDoorJoint(worldId, ground, door, axisQuat,
		(b3Vec3){-0.75f, 1.0f, 0.0f}, (b3Vec3){-0.75f, -1.5f, 0.0f});
	CreateDoorJoint(worldId, ground, door, axisQuat,
		(b3Vec3){-0.75f, 4.0f, 0.0f}, (b3Vec3){-0.75f, 1.5f, 0.0f});
	Print("door", worldId);
	StepTwiceAndPrint("door-step2", worldId);
	b3DestroyWorld(worldId);
}

static void ConnectBridge(b3WorldId worldId, b3SphericalJointDef* jointDef,
	b3BodyId bodyA, b3BodyId bodyB, b3Pos pivot)
{
	jointDef->base.bodyIdA = bodyA;
	jointDef->base.bodyIdB = bodyB;
	jointDef->base.localFrameA.p = b3Body_GetLocalPoint(bodyA, pivot);
	jointDef->base.localFrameB.p = b3Body_GetLocalPoint(bodyB, pivot);
	b3CreateSphericalJoint(worldId, jointDef);
}

static void BridgeSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 60.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	float a = 0.125f;
	b3BoxHull box = b3MakeBoxHull(a, 0.125f, 0.5f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 20.0f;
	b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
	jointDef.base.constraintHertz = 1000.0f;
	jointDef.enableSpring = true;
	jointDef.hertz = 2.0f;
	jointDef.dampingRatio = 1.0f;
	float xbase = -160.0f * a;
	b3BodyId previous = ground;
	for (int i = 0; i < 150; ++i)
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Vec3){xbase + a * (1.0f + 2.0f * i), 20.0f, 0.0f};
		bodyDef.linearDamping = 0.1f;
		bodyDef.angularDamping = 0.1f;
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box.base);
		ConnectBridge(worldId, &jointDef, previous, body,
			(b3Vec3){xbase + 2.0f * a * i, 20.0f, -0.5f});
		ConnectBridge(worldId, &jointDef, previous, body,
			(b3Vec3){xbase + 2.0f * a * i, 20.0f, 0.5f});
		previous = body;
	}
	ConnectBridge(worldId, &jointDef, previous, ground,
		(b3Vec3){xbase + 2.0f * a * 150, 20.0f, -0.5f});
	ConnectBridge(worldId, &jointDef, previous, ground,
		(b3Vec3){xbase + 2.0f * a * 150, 20.0f, 0.5f});
	Print("bridge", worldId);
	StepTwiceAndPrint("bridge-step2", worldId);
	b3DestroyWorld(worldId);
}

static void ConfigureMotionJoint(b3JointDef* def, int index)
{
	def->forceThreshold = 20000.0f;
	def->torqueThreshold = 10000.0f;
	def->collideConnected = true;
	def->userData = (void*)(intptr_t)index;
}

static void MotionLocksSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3Pos position = {-12.5f, 10.0f, 0.0f};
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.enableSleep = false;
	b3BoxHull box = b3MakeBoxHull(1.0f, 1.0f, 0.5f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;

	bodyDef.position = position;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3DistanceJointDef distance = b3DefaultDistanceJointDef();
	distance.base.bodyIdA = ground;
	distance.base.bodyIdB = body;
	distance.base.localFrameA.p = b3Body_GetLocalPoint(ground,
		(b3Vec3){position.x, position.y + 3.0f, 0.0f});
	distance.base.localFrameB.p = b3Body_GetLocalPoint(body,
		(b3Vec3){position.x, position.y + 1.0f, 0.0f});
	distance.length = 2.0f;
	ConfigureMotionJoint(&distance.base, 0);
	b3CreateDistanceJoint(worldId, &distance);

	position.x += 5.0f;
	bodyDef.position = position;
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	b3Pos pivot = {position.x - 1.0f, position.y, 0.0f};
	b3PrismaticJointDef prismatic = b3DefaultPrismaticJointDef();
	prismatic.base.bodyIdA = ground;
	prismatic.base.bodyIdB = body;
	prismatic.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
	prismatic.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
	ConfigureMotionJoint(&prismatic.base, 1);
	b3CreatePrismaticJoint(worldId, &prismatic);

	position.x += 5.0f;
	bodyDef.position = position;
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	pivot = (b3Vec3){position.x - 1.0f, position.y, 0.0f};
	b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
	revolute.base.bodyIdA = ground;
	revolute.base.bodyIdB = body;
	revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
	revolute.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
	ConfigureMotionJoint(&revolute.base, 2);
	b3CreateRevoluteJoint(worldId, &revolute);

	position.x += 5.0f;
	bodyDef.position = position;
	body = b3CreateBody(worldId, &bodyDef);
	b3CreateHullShape(body, &shapeDef, &box.base);
	pivot = (b3Vec3){position.x - 1.0f, position.y, 0.0f};
	b3WeldJointDef weld = b3DefaultWeldJointDef();
	weld.base.bodyIdA = ground;
	weld.base.bodyIdB = body;
	weld.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
	weld.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
	weld.angularHertz = 2.0f;
	weld.angularDampingRatio = 0.5f;
	ConfigureMotionJoint(&weld.base, 3);
	b3CreateWeldJoint(worldId, &weld);
	Print("motion-locks", worldId);
	StepTwiceAndPrint("motion-locks-step2", worldId);
	b3DestroyWorld(worldId);
}

static void DrivingSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){-20.0f, 0.0f, -20.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3HeightFieldData* heightField = b3CreateWave(50, 50,
		(b3Vec3){4.0f, 2.0f, 4.0f}, 0.02f, 0.04f, false);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHeightFieldShape(ground, &shapeDef, heightField);

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Vec3){0.0f, 2.5f, 0.0f};
	bodyDef.type = b3_dynamicBody;
	b3BodyId chassis = b3CreateBody(worldId, &bodyDef);
	shapeDef.density = 0.5f;
	b3BoxHull box = b3MakeBoxHull(2.0f, 0.5f, 1.0f);
	b3CreateHullShape(chassis, &shapeDef, &box.base);

	b3ParallelJointDef parallel = b3DefaultParallelJointDef();
	parallel.base.bodyIdA = ground;
	parallel.base.bodyIdB = chassis;
	parallel.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
	parallel.base.localFrameB.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
	parallel.base.drawScale = 2.0f;
	parallel.base.collideConnected = true;
	parallel.hertz = 0.5f;
	parallel.dampingRatio = 1.0f;
	b3CreateParallelJoint(worldId, &parallel);

	shapeDef.density = 2.0f;
	shapeDef.baseMaterial.friction = 3.0f;
	bodyDef.type = b3_dynamicBody;
	bodyDef.allowFastRotation = true;
	bodyDef.rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, b3Vec3_axisZ);
	b3WheelJointDef wheelDef = b3DefaultWheelJointDef();
	wheelDef.base.bodyIdA = chassis;
	wheelDef.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, b3Vec3_axisY);
	wheelDef.base.localFrameB.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
	wheelDef.enableSuspensionLimit = true;
	wheelDef.lowerSuspensionLimit = -0.2f;
	wheelDef.upperSuspensionLimit = 0.2f;
	wheelDef.enableSuspensionSpring = true;
	wheelDef.suspensionHertz = 4.0f;
	wheelDef.suspensionDampingRatio = 0.7f;
	wheelDef.enableSpinMotor = true;
	wheelDef.maxSpinTorque = 5.0f;
	wheelDef.enableSteering = true;
	wheelDef.steeringHertz = 10.0f;
	wheelDef.steeringDampingRatio = 0.7f;
	wheelDef.targetSteeringAngle = 0.0f;
	wheelDef.maxSteeringTorque = 5.0f;
	wheelDef.enableSteeringLimit = true;
	wheelDef.lowerSteeringLimit = B3_DEG_TO_RAD * -45.0f;
	wheelDef.upperSteeringLimit = B3_DEG_TO_RAD * 45.0f;
	b3Sphere sphere = {b3Vec3_zero, 0.4f};
	b3JointId wheels[4];

	bodyDef.position = (b3Vec3){1.5f, 2.0f, 0.8f};
	b3BodyId wheel = b3CreateBody(worldId, &bodyDef);
	b3CreateSphereShape(wheel, &shapeDef, &sphere);
	wheelDef.base.bodyIdB = wheel;
	wheelDef.base.localFrameA.p = (b3Vec3){1.5f, -0.5f, 0.8f};
	wheelDef.enableSteering = true;
	wheelDef.enableSpinMotor = false;
	wheels[0] = b3CreateWheelJoint(worldId, &wheelDef);

	bodyDef.position = (b3Vec3){1.5f, 2.0f, -0.8f};
	wheel = b3CreateBody(worldId, &bodyDef);
	b3CreateSphereShape(wheel, &shapeDef, &sphere);
	wheelDef.base.bodyIdB = wheel;
	wheelDef.base.localFrameA.p = (b3Vec3){1.5f, -0.5f, -0.8f};
	wheels[1] = b3CreateWheelJoint(worldId, &wheelDef);

	bodyDef.position = (b3Vec3){-1.5f, 2.0f, 0.8f};
	wheel = b3CreateBody(worldId, &bodyDef);
	b3CreateSphereShape(wheel, &shapeDef, &sphere);
	wheelDef.base.bodyIdB = wheel;
	wheelDef.base.localFrameA.p = (b3Vec3){-1.5f, -0.5f, 0.8f};
	wheelDef.enableSteering = false;
	wheelDef.enableSpinMotor = true;
	wheels[2] = b3CreateWheelJoint(worldId, &wheelDef);

	bodyDef.position = (b3Vec3){-1.5f, 2.0f, -0.8f};
	wheel = b3CreateBody(worldId, &bodyDef);
	b3CreateSphereShape(wheel, &shapeDef, &sphere);
	wheelDef.base.bodyIdB = wheel;
	wheelDef.base.localFrameA.p = (b3Vec3){-1.5f, -0.5f, -0.8f};
	wheels[3] = b3CreateWheelJoint(worldId, &wheelDef);
	Print("driving", worldId);
	for (int step = 0; step < 2; ++step)
	{
		b3WheelJoint_SetTargetSteeringAngle(wheels[0], 0.0f);
		b3WheelJoint_SetTargetSteeringAngle(wheels[1], 0.0f);
		b3WheelJoint_SetSpinMotorSpeed(wheels[2], 0.0f);
		b3WheelJoint_SetSpinMotorSpeed(wheels[3], 0.0f);
		b3World_Step(worldId, 1.0f / 60.0f, 4);
	}
	Print("driving-step2", worldId);
	b3DestroyWorld(worldId);
	b3DestroyHeightField(heightField);
}

static const b3Vec2 gearSilhouette[32] = {
	{-11.3000f,-0.2167f},{9.3375f,-0.2167f},{9.3375f,7.1917f},{8.8083f,7.1917f},{8.8083f,0.3125f},
	{0.3417f,0.3125f},{0.3417f,0.8417f},{-0.1875f,0.8417f},{-0.1875f,1.3708f},{-0.7167f,1.3708f},
	{-0.7167f,1.9000f},{-1.2458f,1.9000f},{-1.2458f,2.4292f},{-1.7750f,2.4292f},{-1.7750f,2.9583f},
	{-2.3042f,2.9583f},{-2.3042f,3.4875f},{-2.8333f,3.4875f},{-2.8333f,4.0167f},{-3.3625f,4.0167f},
	{-3.3625f,4.5458f},{-3.8917f,4.5458f},{-3.8917f,5.0750f},{-4.4208f,5.0750f},{-4.4208f,5.6042f},
	{-4.9500f,5.6042f},{-4.9500f,6.1333f},{-5.4792f,6.1333f},{-5.4792f,6.6625f},{-6.0083f,6.6625f},
	{-6.0083f,7.1917f},{-11.3000f,7.1917f},
};

static const int gearCap[90] = {
	30,31,0, 1,2,3, 5,6,7, 7,8,9, 9,10,11, 11,12,13, 13,14,15,
	15,16,17, 17,18,19, 19,20,21, 21,22,23, 23,24,25, 25,26,27,
	27,28,29, 29,30,0, 1,3,4, 5,7,9, 9,11,13, 15,17,19,
	21,23,25, 27,29,0, 0,1,4, 9,13,15, 15,19,21, 21,25,27,
	0,4,5, 9,15,21, 21,27,0, 0,5,9, 9,21,0,
};

static int PushGearCap(int* indices, int cursor, int r0, int r1, int r2, int offset, bool wantPositive)
{
	float cross = (gearSilhouette[r1].x - gearSilhouette[r0].x) *
		(gearSilhouette[r2].y - gearSilhouette[r0].y) -
		(gearSilhouette[r1].y - gearSilhouette[r0].y) *
		(gearSilhouette[r2].x - gearSilhouette[r0].x);
	int v0 = 2 * r0 + offset, v1 = 2 * r1 + offset, v2 = 2 * r2 + offset;
	indices[cursor++] = v0;
	if ((cross > 0.0f) == wantPositive)
	{
		indices[cursor++] = v1; indices[cursor++] = v2;
	}
	else
	{
		indices[cursor++] = v2; indices[cursor++] = v1;
	}
	return cursor;
}

static b3MeshData* CreateGearMesh(b3BodyId ground)
{
	b3Vec3 vertices[64];
	for (int i = 0; i < 32; ++i)
	{
		vertices[2 * i] = (b3Vec3){gearSilhouette[i].x, gearSilhouette[i].y, -2.0f};
		vertices[2 * i + 1] = (b3Vec3){gearSilhouette[i].x, gearSilhouette[i].y, 2.0f};
	}
	int indices[372];
	int cursor = 0;
	for (int i = 0; i < 32; ++i)
	{
		int j = (i + 1) % 32;
		int aLo = 2 * i, aHi = aLo + 1, bLo = 2 * j, bHi = bLo + 1;
		indices[cursor++] = aLo; indices[cursor++] = bLo; indices[cursor++] = bHi;
		indices[cursor++] = aLo; indices[cursor++] = bHi; indices[cursor++] = aHi;
	}
	for (int k = 0; k < 90; k += 3)
	{
		cursor = PushGearCap(indices, cursor, gearCap[k], gearCap[k + 1], gearCap[k + 2], 1, true);
		cursor = PushGearCap(indices, cursor, gearCap[k], gearCap[k + 1], gearCap[k + 2], 0, false);
	}
	b3MeshDef def = {0};
	def.vertices = vertices;
	def.vertexCount = 64;
	def.indices = indices;
	def.triangleCount = cursor / 3;
	def.identifyEdges = true;
	b3MeshData* mesh = b3CreateMesh(&def, NULL, 0);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.customColor = b3_colorDarkSeaGreen;
	b3SurfaceMaterial material = shapeDef.baseMaterial;
	shapeDef.materials = &material;
	shapeDef.materialCount = 1;
	b3CreateMeshShape(ground, &shapeDef, mesh, b3Vec3_one);
	b3Vec2 lower = gearSilhouette[0], upper = gearSilhouette[0];
	for (int i = 1; i < 32; ++i)
	{
		lower.x = b3MinFloat(lower.x, gearSilhouette[i].x);
		lower.y = b3MinFloat(lower.y, gearSilhouette[i].y);
		upper.x = b3MaxFloat(upper.x, gearSilhouette[i].x);
		upper.y = b3MaxFloat(upper.y, gearSilhouette[i].y);
	}
	b3Vec3 center = {0.5f * (lower.x + upper.x), 0.5f * (lower.y + upper.y), -2.05f};
	b3BoxHull wall = b3MakeOffsetBoxHull(0.5f * (upper.x - lower.x),
		0.5f * (upper.y - lower.y), 0.05f, center);
	b3CreateHullShape(ground, &shapeDef, &wall.base);
	return mesh;
}

static b3HullData* MakeGearCylinder(float radius, float zMin, float zMax, int sides)
{
	b3Vec3 points[64];
	for (int i = 0; i < sides; ++i)
	{
		float angle = 2.0f * B3_PI * i / sides;
		// Match GearLift's StrictMath evaluation followed by float rounding, independent of sinf/cosf ULPs.
		float c = (float)cos((double)angle), s = (float)sin((double)angle);
		points[2 * i] = (b3Vec3){radius * c, radius * s, zMin};
		points[2 * i + 1] = (b3Vec3){radius * c, radius * s, zMax};
	}
	return b3CreateHull(points, 2 * sides, 2 * sides);
}

static void AddGearTeeth(b3BodyId body, float centerRadius, float zCenter)
{
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.1f;
	shapeDef.baseMaterial.customColor = b3_colorGray;
	float tipHalf = 0.09f - 0.03f;
	b3Vec3 local[8] = {
		{-0.11f,-0.09f,-0.125f},{-0.11f,0.09f,-0.125f},{-0.11f,0.09f,0.125f},{-0.11f,-0.09f,0.125f},
		{0.11f,-tipHalf,-0.125f},{0.11f,tipHalf,-0.125f},{0.11f,tipHalf,0.125f},{0.11f,-tipHalf,0.125f},
	};
	for (int i = 0; i < 16; ++i)
	{
		b3Quat q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, i * (2.0f * B3_PI / 16.0f));
		b3Vec3 center = b3RotateVector(q, (b3Vec3){centerRadius, 0.0f, 0.0f});
		center.z = zCenter;
		b3Vec3 points[8];
		for (int k = 0; k < 8; ++k) points[k] = b3Add(center, b3RotateVector(q, local[k]));
		b3HullData* tooth = b3CreateHull(points, 8, 8);
		b3CreateHullShape(body, &shapeDef, tooth);
		b3DestroyHull(tooth);
	}
}

static b3BodyId BuildGear(b3WorldId worldId, b3Pos position, float toothRadius,
	b3HullData* diskNear, b3HullData* diskFar, b3HullData* axle)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = position;
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.friction = 0.1f;
	shapeDef.baseMaterial.customColor = b3_colorSaddleBrown;
	b3CreateHullShape(body, &shapeDef, diskNear);
	b3CreateHullShape(body, &shapeDef, diskFar);
	shapeDef.baseMaterial.customColor = b3_colorSlateGray;
	b3CreateHullShape(body, &shapeDef, axle);
	AddGearTeeth(body, toothRadius, -1.5f);
	AddGearTeeth(body, toothRadius, 1.5f);
	return body;
}

static b3BodyId CreateGearChain(b3WorldId worldId, b3BodyId top, b3Pos attach)
{
	b3Capsule capsule = {{0.0f,-0.07f,0.0f},{0.0f,0.07f,0.0f},0.05f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.customColor = b3_colorLightSteelBlue;
	b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
	jointDef.maxMotorTorque = 0.05f;
	jointDef.enableMotor = true;
	jointDef.base.drawScale = 0.2f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3Pos position = {attach.x, attach.y - 0.07f, attach.z};
	b3BodyId previous = top;
	for (int i = 0; i < 40; ++i)
	{
		bodyDef.position = position;
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateCapsuleShape(body, &shapeDef, &capsule);
		b3Pos pivot = {position.x, position.y + 0.07f, attach.z};
		jointDef.base.bodyIdA = previous;
		jointDef.base.bodyIdB = body;
		jointDef.base.localFrameA.p = b3Body_GetLocalPoint(previous, pivot);
		jointDef.base.localFrameB.p = b3Body_GetLocalPoint(body, pivot);
		b3CreateRevoluteJoint(worldId, &jointDef);
		position.y -= 0.14f;
		previous = body;
	}
	return previous;
}

static void CreateGearDoor(b3WorldId worldId, b3BodyId ground, b3Pos position,
	b3BodyId nearLink, b3BodyId farLink)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = position;
	b3BodyId door = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density *= 0.5f;
	shapeDef.baseMaterial.friction = 0.1f;
	shapeDef.baseMaterial.customColor = b3MakeDebugColor(b3_colorDarkCyan, b3_debugMaterialMetallic);
	b3BoxHull box = b3MakeBoxHull(0.05f, 1.5f, 1.95f);
	b3CreateHullShape(door, &shapeDef, &box.base);
	b3BodyId links[2] = {nearLink, farLink};
	float depths[2] = {-1.5f, 1.5f};
	for (int i = 0; i < 2; ++i)
	{
		b3Pos pivot = {position.x, position.y + 1.5f, depths[i]};
		b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
		jointDef.base.bodyIdA = links[i];
		jointDef.base.bodyIdB = door;
		jointDef.base.localFrameA.p = b3Body_GetLocalPoint(links[i], pivot);
		jointDef.base.localFrameB.p = (b3Vec3){0.0f, 1.5f, depths[i]};
		jointDef.enableMotor = true;
		jointDef.maxMotorTorque = 50.0f;
		b3CreateRevoluteJoint(worldId, &jointDef);
	}
	b3Quat axis = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, b3Vec3_axisY);
	b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
	jointDef.base.bodyIdA = ground;
	jointDef.base.bodyIdB = door;
	jointDef.base.localFrameA.p = b3Body_GetLocalPoint(ground, position);
	jointDef.base.localFrameA.q = axis;
	jointDef.base.localFrameB.p = b3Vec3_zero;
	jointDef.base.localFrameB.q = axis;
	jointDef.maxMotorForce = 200.0f;
	jointDef.enableMotor = true;
	jointDef.base.collideConnected = true;
	b3CreatePrismaticJoint(worldId, &jointDef);
}

static uint32_t gearRandomSeed;

static int GearRandomInt(void)
{
	uint32_t x = gearRandomSeed;
	x ^= x << 13; x ^= x >> 17; x ^= x << 5;
	gearRandomSeed = x;
	return (int)(x % 32768u);
}

static float GearRandomRange(float lo, float hi)
{
	float r = (float)(GearRandomInt() & 32767) / 32767.0f;
	return (hi - lo) * r + lo;
}

static b3Quat GearRandomQuat(void)
{
	float u1 = GearRandomRange(0.0f, 1.0f);
	float u2 = GearRandomRange(0.0f, 2.0f * B3_PI);
	float u3 = GearRandomRange(0.0f, 2.0f * B3_PI);
	float a = sqrtf(1.0f - u1), b = sqrtf(u1);
	// Keep the seeded fixture identical to Java rather than depending on the host's single-precision libm.
	return (b3Quat){{a * (float)sin((double)u2), a * (float)cos((double)u2),
		b * (float)sin((double)u3)}, b * (float)cos((double)u3)};
}

static void CreateGearDebris(b3WorldId worldId)
{
	gearRandomSeed = 12345u;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.3f;
	b3HexColor colors[5] = {b3_colorGray,b3_colorGainsboro,b3_colorLightGray,b3_colorLightSlateGray,b3_colorDarkGray};
	b3HullData* rock = b3CreateRock(0.3f);
	float x = -5.0f;
	for (int i = 0; i < 12; ++i)
	{
		float y = 6.5f - 0.25f * i;
		for (int j = 0; j < 10; ++j)
		{
			bodyDef.position = (b3Vec3){x, y, GearRandomRange(-1.65f, 0.35f)};
			bodyDef.rotation = GearRandomQuat();
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			shapeDef.baseMaterial.customColor = colors[GearRandomInt() % 5];
			b3CreateHullShape(body, &shapeDef, rock);
			y += 0.2f;
		}
		x += 0.3f;
	}
	b3DestroyHull(rock);
}

static void GearLiftSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3MeshData* mesh = CreateGearMesh(ground);
	b3HullData* diskNear = MakeGearCylinder(1.0f, -1.625f, -1.375f, 24);
	b3HullData* diskFar = MakeGearCylinder(1.0f, 1.375f, 1.625f, 24);
	b3HullData* axle = MakeGearCylinder(0.2f, -1.5f, 1.5f, 12);
	b3Pos gear1 = {-4.25f, 9.75f, 0.0f}, gear2 = {-2.25f, 10.75f, 0.0f};
	b3BodyId driver = BuildGear(worldId, gear1, 1.09f, diskNear, diskFar, axle);
	b3BodyId follower = BuildGear(worldId, gear2, 1.11f, diskNear, diskFar, axle);
	b3DestroyHull(diskNear); b3DestroyHull(diskFar); b3DestroyHull(axle);
	b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
	revolute.base.bodyIdA = ground; revolute.base.bodyIdB = driver;
	revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, gear1);
	revolute.base.localFrameB.p = b3Vec3_zero;
	revolute.enableMotor = true; revolute.maxMotorTorque = 30000.0f; revolute.motorSpeed = -0.3f;
	b3CreateRevoluteJoint(worldId, &revolute);
	revolute = b3DefaultRevoluteJointDef();
	revolute.base.bodyIdA = ground; revolute.base.bodyIdB = follower;
	revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, gear2);
	revolute.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f * B3_PI);
	revolute.base.localFrameB.p = b3Vec3_zero;
	revolute.enableMotor = true; revolute.maxMotorTorque = 0.5f;
	revolute.lowerAngle = -0.3f * B3_PI; revolute.upperAngle = 0.8f * B3_PI; revolute.enableLimit = true;
	b3CreateRevoluteJoint(worldId, &revolute);
	b3Pos attach = {gear2.x + 1.0f + 0.22f + 0.03f, gear2.y, 0.0f};
	b3Pos doorPosition = {attach.x, attach.y - (2.0f * 40.0f * 0.07f + 1.5f), 0.0f};
	b3BodyId nearLink = CreateGearChain(worldId, follower, (b3Vec3){attach.x, attach.y, -1.5f});
	b3BodyId farLink = CreateGearChain(worldId, follower, (b3Vec3){attach.x, attach.y, 1.5f});
	CreateGearDoor(worldId, ground, doorPosition, nearLink, farLink);
	CreateGearDebris(worldId);
	Print("gear-lift", worldId);
	StepTwiceAndPrint("gear-lift-step2", worldId);
	b3DestroyWorld(worldId);
	b3DestroyMesh(mesh);
}

static b3BodyId CreateStaticInvokeBody(b3WorldId worldId, bool invoke)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Vec3){0.0f, 0.5f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.invokeContactCreation = invoke;
	b3Sphere sphere = {b3Vec3_zero, 0.5f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	return body;
}

static void StaticInvokeSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.25f, 1.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.2f;
	b3Sphere sphere = {b3Vec3_zero, 0.5f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	Print("static-invoke", worldId);
	for (int i = 0; i < 20; ++i) b3World_Step(worldId, 1.0f / 60.0f, 4);
	CreateStaticInvokeBody(worldId, false);
	Print("static-invoke-step20", worldId);
	b3DestroyWorld(worldId);
}

static void ConveyorBeltSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef platformDef = b3DefaultBodyDef();
	platformDef.position = (b3Vec3){-5.0f, 5.0f, 0.0f};
	platformDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.2f);
	b3BodyId platform = b3CreateBody(worldId, &platformDef);
	b3ShapeDef platformShape = b3DefaultShapeDef();
	platformShape.baseMaterial.friction = 0.8f;
	platformShape.baseMaterial.tangentVelocity = (b3Vec3){2.0f, 0.0f, 0.0f};
	b3BoxHull belt = b3MakeBoxHull(10.0f, 0.25f, 2.0f);
	b3CreateHullShape(platform, &platformShape, &belt.base);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull cube = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	for (int i = 0; i < 5; ++i)
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Vec3){-10.0f + 2.0f * i, 7.0f, 0.0f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &cube.base);
	}
	Print("conveyor-belt", worldId);
	StepTwiceAndPrint("conveyor-belt-step2", worldId);
	b3DestroyWorld(worldId);
}

static const b3Vec3 conveyorVertices[24] = {
	{2.168610f,1.0f,-8.647873f},{2.168610f,-1.0f,-8.647873f},{2.076996f,1.0f,7.657975f},{2.076996f,-1.0f,7.657975f},
	{-4.037379f,1.0f,-13.208730f},{-4.037379f,-1.0f,-13.208730f},{-4.037379f,1.0f,13.208730f},{-4.037379f,-1.0f,13.208730f},
	{7.006480f,-1.0f,16.726564f},{7.006480f,1.0f,16.726564f},{6.719464f,1.0f,9.863844f},{6.719464f,-1.0f,9.863844f},
	{16.463598f,-1.0f,12.302612f},{16.463598f,1.0f,12.302612f},{10.010764f,1.0f,7.959058f},{10.010764f,-1.0f,7.959058f},
	{16.463598f,-1.0f,-11.446518f},{16.463598f,1.0f,-11.446518f},{9.855768f,1.0f,-7.927011f},{9.855768f,-1.0f,-7.927011f},
	{7.919923f,-1.0f,-16.801933f},{7.919923f,1.0f,-16.801933f},{6.476316f,1.0f,-9.520320f},{6.476316f,-1.0f,-9.520320f},
};

static const int conveyorIndices[144] = {
	4,2,0,3,8,7,6,5,7,5,3,7,0,3,1,1,20,23,2,9,10,2,11,3,
	7,9,6,8,15,12,14,17,18,10,15,11,9,14,10,8,13,9,19,20,16,12,17,13,
	15,16,12,14,19,15,18,23,19,18,21,22,16,21,17,0,21,4,1,22,0,4,20,5,
	4,6,2,3,11,8,6,4,5,5,1,3,0,2,3,1,5,20,2,6,9,2,10,11,
	7,8,9,8,11,15,14,13,17,10,14,15,9,13,14,8,12,13,19,23,20,12,16,17,
	15,19,16,14,18,19,18,22,23,18,17,21,16,20,21,0,22,21,1,23,22,4,21,20,
};

static void ConveyorMeshSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	uint8_t materialIndices[48] = {0};
	materialIndices[0]=1; materialIndices[4]=1; materialIndices[9]=2; materialIndices[12]=2;
	materialIndices[21]=3; materialIndices[38]=3; materialIndices[43]=4; materialIndices[46]=4;
	materialIndices[30]=5; materialIndices[33]=5; materialIndices[18]=6; materialIndices[24]=6;
	b3MeshDef meshDef = {0};
	meshDef.vertices = conveyorVertices; meshDef.vertexCount = 24;
	meshDef.indices = conveyorIndices; meshDef.triangleCount = 48;
	meshDef.materialIndices = materialIndices;
	meshDef.useMedianSplit = true; meshDef.identifyEdges = true;
	meshDef.weldVertices = true; meshDef.weldTolerance = 0.002f;
	b3MeshData* mesh = b3CreateMesh(&meshDef, NULL, 0);
	b3Vec3 velocities[7] = {
		b3Vec3_zero,{0.7f,0.0f,-0.2f},{0.6f,0.0f,0.4f},{0.0f,0.0f,1.3f},
		{-0.6f,0.0f,0.4f},{-0.75f,0.0f,-0.4f},{0.0f,0.0f,-1.3f},
	};
	b3HexColor colors[7] = {b3_colorGreen,b3_colorGreenYellow,b3_colorHoneyDew,b3_colorHotPink,
		b3_colorIndianRed,b3_colorIndigo,b3_colorIvory};
	b3SurfaceMaterial materials[7];
	for (int i = 0; i < 7; ++i)
	{
		materials[i] = b3DefaultSurfaceMaterial();
		materials[i].friction = 0.8f;
		materials[i].tangentVelocity = b3MulSV(2.0f, velocities[i]);
		materials[i].customColor = colors[i];
	}
	b3BodyDef meshBodyDef = b3DefaultBodyDef();
	meshBodyDef.position = (b3Vec3){0.0f, 0.5f, 6.0f};
	meshBodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI);
	b3BodyId meshBody = b3CreateBody(worldId, &meshBodyDef);
	b3ShapeDef meshShapeDef = b3DefaultShapeDef();
	meshShapeDef.materials = materials; meshShapeDef.materialCount = 7;
	b3CreateMeshShape(meshBody, &meshShapeDef, mesh, b3Vec3_one);
	b3HullData* cylinder = b3CreateCylinder(0.3f, 0.15f, 0.0f, 32);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	for (int i = 0; i < 20; ++i)
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Vec3){-8.5f + 0.9f * i, 1.5f, -5.5f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, cylinder);
	}
	Print("conveyor-mesh", worldId);
	StepTwiceAndPrint("conveyor-mesh-step2", worldId);
	b3DestroyWorld(worldId);
	b3DestroyMesh(mesh);
	b3DestroyHull(cylinder);
}

static uint32_t windRandomSeed;

static float WindRandomRange(float lo, float hi)
{
	uint32_t x = windRandomSeed;
	x ^= x << 13; x ^= x >> 17; x ^= x << 5;
	windRandomSeed = x;
	float r = (float)(x % 32768u) / 32767.0f;
	return (hi - lo) * r + lo;
}

static void WindSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 20.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId jointGround = b3CreateBody(worldId, &groundDef);
	float radius = 0.1f, verticalOffset = 2.0f;
	b3BoxHull box = b3MakeBoxHull(1.25f * radius, 0.75f * radius, 0.125f * radius);
	b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
	jointDef.base.bodyIdA = jointGround;
	jointDef.base.localFrameA.p = (b3Vec3){0.0f, verticalOffset, 0.0f};
	jointDef.base.drawScale = 0.1f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 20.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.gravityScale = 0.5f;
	bodyDef.enableSleep = false;
	b3BodyId bodies[10];
	for (int i = 0; i < 10; ++i)
	{
		bodyDef.position = (b3Vec3){(2.0f * i + 1.0f) * radius, verticalOffset, 0.0f};
		bodies[i] = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(bodies[i], &shapeDef, &box.base);
		jointDef.base.bodyIdB = bodies[i];
		jointDef.base.localFrameB.p = (b3Vec3){-radius, 0.0f, 0.0f};
		b3CreateSphericalJoint(worldId, &jointDef);
		jointDef.base.bodyIdA = bodies[i];
		jointDef.base.localFrameA.p = (b3Vec3){radius, 0.0f, 0.0f};
	}
	Print("wind", worldId);
	b3Vec3 wind = {6.0f, 0.0f, 0.0f};
	b3Vec3 noise = b3Vec3_zero;
	windRandomSeed = 12345u;
	for (int step = 0; step < 2; ++step)
	{
		b3World_Step(worldId, 1.0f / 60.0f, 4);
		float speed;
		b3Vec3 direction = b3GetLengthAndNormalize(&speed, wind);
		b3Vec3 actualWind = b3MulSV(speed, b3Add(direction, noise));
		for (int i = 0; i < 10; ++i)
		{
			b3ShapeId shapes[1];
			int count = b3Body_GetShapes(bodies[i], shapes, 1);
			for (int j = 0; j < count; ++j) b3Shape_ApplyWind(shapes[j], actualWind, 1.0f, 0.75f, 10.0f, true);
		}
		b3Vec3 target = {WindRandomRange(-0.3f,0.3f),WindRandomRange(-0.3f,0.3f),WindRandomRange(-0.3f,0.3f)};
		noise = b3Lerp(noise, target, 0.05f);
	}
	Print("wind-step2", worldId);
	b3DestroyWorld(worldId);
}

static void WindDropSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 15.0f);
	b3BoxHull box = b3MakeBoxHull(0.4f, 0.01f, 0.4f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.linearVelocity = b3Vec3_zero;
	bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.25f);
	bodyDef.gravityScale = 0.5f;
	bodyDef.position = (b3Vec3){0.0f, 10.0f, 0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3ShapeId shape = b3CreateHullShape(body, &shapeDef, &box.base);
	Print("wind-drop", worldId);
	for (int step = 0; step < 2; ++step)
	{
		b3World_Step(worldId, 1.0f / 60.0f, 4);
		b3Shape_ApplyWind(shape, b3Vec3_zero, 1.0f, 4.0f, 10.0f, true);
	}
	Print("wind-drop-step2", worldId);
	b3DestroyWorld(worldId);
}

static void WindFlapSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 50.0f);
	float a = 0.4f, y = 20.0f;
	b3Capsule capsule = {{0.0f,0.0f,-a},{0.0f,0.0f,a},0.25f * a};
	b3Transform transform = {b3Vec3_zero, b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.1f)};
	b3BoxHull box1 = b3MakeTransformedBoxHull(2.0f * a, 0.01f, a, transform);
	b3BoxHull box2 = b3MakeTransformedBoxHull(2.0f * a, 0.01f, a, transform);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	shapeDef.density = 5.0f;
	bodyDef.position = (b3Vec3){-2.0f * a, y, 0.0f};
	b3BodyId wing1 = b3CreateBody(worldId, &bodyDef);
	b3ShapeId shape1 = b3CreateHullShape(wing1, &shapeDef, &box1.base);
	bodyDef.position = (b3Vec3){2.0f * a, y, 0.0f};
	b3BodyId wing2 = b3CreateBody(worldId, &bodyDef);
	b3ShapeId shape2 = b3CreateHullShape(wing2, &shapeDef, &box2.base);
	bodyDef.position = (b3Vec3){0.0f, y, 0.0f};
	b3BodyId torso = b3CreateBody(worldId, &bodyDef);
	shapeDef.density = 10.0f;
	b3CreateCapsuleShape(torso, &shapeDef, &capsule);
	b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
	jointDef.base.drawScale = 0.1f;
	jointDef.base.bodyIdA = torso;
	jointDef.base.localFrameA.p = b3Vec3_zero;
	jointDef.base.bodyIdB = wing1;
	jointDef.base.localFrameB.p = (b3Vec3){2.0f * a,0.0f,0.0f};
	jointDef.enableSpring = true; jointDef.hertz = 6.0f; jointDef.dampingRatio = 0.5f;
	jointDef.enableLimit = true;
	jointDef.lowerAngle = -30.0f * B3_PI / 180.0f;
	jointDef.upperAngle = 30.0f * B3_PI / 180.0f;
	b3JointId joint1 = b3CreateRevoluteJoint(worldId, &jointDef);
	jointDef.base.bodyIdB = wing2;
	jointDef.base.localFrameB.p = (b3Vec3){-2.0f * a,0.0f,0.0f};
	b3JointId joint2 = b3CreateRevoluteJoint(worldId, &jointDef);
	b3FilterJointDef filter = b3DefaultFilterJointDef();
	filter.base.bodyIdA = wing1; filter.base.bodyIdB = wing2;
	b3CreateFilterJoint(worldId, &filter);
	Print("wind-flap", worldId);
	float time = 0.0f;
	for (int step = 0; step < 2; ++step)
	{
		b3World_Step(worldId, 1.0f / 60.0f, 4);
		b3Shape_ApplyWind(shape1, b3Vec3_zero, 1.0f, 2.0f, 10.0f, false);
		b3Shape_ApplyWind(shape2, b3Vec3_zero, 1.0f, 2.0f, 10.0f, false);
		float angle = b3Sin(10.0f * time);
		b3RevoluteJoint_SetTargetAngle(joint1, angle);
		b3RevoluteJoint_SetTargetAngle(joint2, -angle);
		time += 1.0f / 60.0f;
	}
	Print("wind-flap-step2", worldId);
	b3DestroyWorld(worldId);
}

static void PrintBodyCastQueries(const char* name, b3BodyId body, b3WorldTransform transform)
{
	b3QueryFilter filter = b3DefaultQueryFilter();
	b3BodyCastResult ray = b3Body_CastRay(body, (b3Vec3){-9.75f,3.0f,-4.0f},
		(b3Vec3){0.0f,0.0f,8.0f}, filter, 1.0f, transform);
	b3Sphere sphere = {b3Vec3_zero, 0.2f};
	b3ShapeProxy sphereProxy = {&sphere.center, 1, sphere.radius};
	b3BodyCastResult shape = b3Body_CastShape(body, (b3Vec3){-14.5f,2.5f,0.5f},
		&sphereProxy, (b3Vec3){8.0f,0.0f,0.0f}, filter, 1.0f, true, transform);
	b3Capsule overlap = {{-0.5f,1.0f,0.0f},{0.5f,0.0f,0.0f},0.5f};
	b3ShapeProxy overlapProxy = {&overlap.center1, 2, overlap.radius};
	bool overlaps = b3Body_OverlapShape(body, (b3Vec3){-10.0f,1.0f,0.5f}, &overlapProxy, filter, transform);
	b3Capsule mover = {{-0.25f,0.0f,0.0f},{0.25f,1.0f,0.0f},0.3f};
	b3BodyPlaneResult planes[4];
	int planeCount = b3Body_CollideMover(body, planes, 4,
		(b3Vec3){-10.0f,2.0f,-0.75f}, &mover, filter, transform);
	printf("%s %d %08x %08x %08x %08x %08x %08x %08x %d %08x %08x %08x %08x %08x %08x %08x %d %d\n",
		name, ray.hit, FloatBits(ray.fraction), FloatBits(ray.point.x), FloatBits(ray.point.y), FloatBits(ray.point.z),
		FloatBits(ray.normal.x), FloatBits(ray.normal.y), FloatBits(ray.normal.z), shape.hit, FloatBits(shape.fraction),
		FloatBits(shape.point.x), FloatBits(shape.point.y), FloatBits(shape.point.z), FloatBits(shape.normal.x),
		FloatBits(shape.normal.y), FloatBits(shape.normal.z), overlaps, planeCount);
}

static void BodyCastSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_kinematicBody;
	bodyDef.position = (b3Vec3){5.0f,5.0f,0.0f};
	bodyDef.angularVelocity = (b3Vec3){0.1f,-0.1f,0.1f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3HullData* cylinder = b3CreateCylinder(2.0f,0.5f,0.0f,16);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHullShape(body, &shapeDef, cylinder);
	b3WorldTransform transform = {
		{-10.0f,2.0f,0.0f},
		b3MakeQuatFromAxisAngle(b3Normalize((b3Vec3){1.0f,-2.0f,3.0f}),0.75f * B3_PI)
	};
	Print("body-cast", worldId);
	PrintBodyCastQueries("body-cast-query", body, transform);
	Print("body-cast-query2", worldId);
	b3DestroyWorld(worldId);
	b3DestroyHull(cylinder);
}

static uint32_t continuousRandomSeed;

static int ContinuousRandomInt(void)
{
	uint32_t x = continuousRandomSeed;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	continuousRandomSeed = x;
	return (int)(x % 32768u);
}

static float ContinuousRandomRange(float lo, float hi)
{
	float r = (float)(ContinuousRandomInt() & 32767) / 32767.0f;
	return (hi - lo) * r + lo;
}

static b3Vec3 ContinuousRandomVec(float lo, float hi)
{
	return (b3Vec3){ContinuousRandomRange(lo, hi), ContinuousRandomRange(lo, hi),
		ContinuousRandomRange(lo, hi)};
}

static void AddContinuousWall(b3BodyId body, b3ShapeDef* shapeDef, b3Vec3 center,
	float x, float y, float z)
{
	b3Transform transform = {center, b3Quat_identity};
	b3BoxHull wall = b3MakeTransformedBoxHull(x, y, z, transform);
	b3CreateHullShape(body, shapeDef, &wall.base);
}

static void BounceHouseSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Vec3){0.0f, -1.0f, 0.0f};
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	AddContinuousWall(ground, &shapeDef, (b3Vec3){10.0f,5.0f,0.0f}, 0.1f,5.0f,10.0f);
	AddContinuousWall(ground, &shapeDef, (b3Vec3){-10.0f,5.0f,0.0f}, 0.1f,5.0f,10.0f);
	AddContinuousWall(ground, &shapeDef, (b3Vec3){0.0f,5.0f,-10.0f}, 10.0f,5.0f,0.1f);
	AddContinuousWall(ground, &shapeDef, (b3Vec3){0.0f,5.0f,10.0f}, 10.0f,5.0f,0.1f);
	bodyDef.type = b3_dynamicBody;
	bodyDef.gravityScale = 0.0f;
	bodyDef.position = (b3Vec3){-8.0f,4.0f,0.0f};
	bodyDef.linearVelocity = (b3Vec3){120.0f,0.0f,120.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	shapeDef.baseMaterial.friction = 0.0f;
	shapeDef.baseMaterial.restitution = 1.0f;
	b3Sphere sphere = {b3Vec3_zero, 0.5f};
	b3CreateSphereShape(body, &shapeDef, &sphere);
	Print("bounce-house", worldId);
	StepTwiceAndPrint("bounce-house-step2", worldId);
	b3DestroyWorld(worldId);
}

static void SpinningStickSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 10.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Vec3){0.0f,0.5f,0.0f};
	b3BodyId wall = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull wallBox = b3MakeBoxHull(0.125f,0.5f,10.0f);
	b3CreateHullShape(wall, &shapeDef, &wallBox.base);
	continuousRandomSeed = 12345u;
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f,20.0f,0.5f};
	bodyDef.linearVelocity = (b3Vec3){0.0f,-100.0f,0.0f};
	bodyDef.angularVelocity = ContinuousRandomVec(-50.0f,50.0f);
	b3BodyId stick = b3CreateBody(worldId, &bodyDef);
	shapeDef.baseMaterial.rollingResistance = 0.1f;
	b3BoxHull stickBox = b3MakeBoxHull(2.0f,0.1f,0.1f);
	b3CreateHullShape(stick, &shapeDef, &stickBox.base);
	Print("spinning-stick", worldId);
	StepTwiceAndPrint("spinning-stick-step2", worldId);
	b3DestroyWorld(worldId);
}

static void BulletVersusStackSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId, 50.0f);
	b3BodyDef groundDef = b3DefaultBodyDef();
	groundDef.position = (b3Vec3){0.0f,-1.0f,0.0f};
	b3BodyId ground = b3CreateBody(worldId, &groundDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	AddContinuousWall(ground, &shapeDef, (b3Vec3){-1.0f,5.0f,0.0f}, 0.1f,5.0f,10.0f);
	b3BoxHull box = b3MakeBoxHull(0.5f,0.5f,0.5f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	for (int row = 0; row < 10; ++row)
	{
		bodyDef.position = (b3Vec3){0.0f,0.5f + 1.1f * row,0.0f};
		b3BodyId body = b3CreateBody(worldId, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box.base);
	}
	Print("bullet-vs-stack", worldId);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.isBullet = true;
	bodyDef.position = (b3Vec3){20.5f,5.5f,0.0f};
	bodyDef.linearVelocity = (b3Vec3){-500.0f,0.0f,0.0f};
	b3BodyId bullet = b3CreateBody(worldId, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density *= 10.0f;
	b3Sphere sphere = {b3Vec3_zero,0.25f};
	b3CreateSphereShape(bullet, &shapeDef, &sphere);
	Print("bullet-vs-stack-launch", worldId);
	StepTwiceAndPrint("bullet-vs-stack-step2", worldId);
	b3DestroyWorld(worldId);
}

static b3MeshData* CreateNeedleProbe(float height, float radius, b3Vec3 center)
{
	const int slices = 8;
	b3Vec3 vertices[9];
	vertices[0] = b3Add((b3Vec3){0.0f,height,0.0f}, center);
	float alpha = 0.0f;
	float deltaAlpha = 2.0f * B3_PI / slices;
	for (int index = 1; index < 9; ++index)
	{
		b3CosSin cs = b3ComputeCosSin(alpha);
		vertices[index] = b3Add((b3Vec3){radius * cs.cosine,0.0f,radius * cs.sine}, center);
		alpha += deltaAlpha;
	}
	int indices[24];
	int index1 = 8;
	for (int index = 0; index < slices; ++index)
	{
		int index2 = index + 1;
		indices[3 * index] = 0;
		indices[3 * index + 1] = index2;
		indices[3 * index + 2] = index1;
		index1 = index2;
	}
	b3MeshDef def = {0};
	def.vertices = vertices; def.vertexCount = 9;
	def.indices = indices; def.triangleCount = 8;
	def.useMedianSplit = true;
	return b3CreateMesh(&def, NULL, 0);
}

static void NeedleMeshSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3MeshData* needles[4] = {
		CreateNeedleProbe(0.99f,0.1f,(b3Vec3){0.2f,0.0f,0.2f}),
		CreateNeedleProbe(1.01f,0.1f,(b3Vec3){0.2f,0.0f,-0.2f}),
		CreateNeedleProbe(0.98f,0.1f,(b3Vec3){-0.2f,0.0f,-0.2f}),
		CreateNeedleProbe(1.02f,0.1f,(b3Vec3){-0.2f,0.0f,0.2f})};
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	for (int i = 0; i < 4; ++i) b3CreateMeshShape(ground, &shapeDef, needles[i], b3Vec3_one);
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f,5.0f,0.0f};
	bodyDef.linearVelocity = (b3Vec3){0.0f,-10.0f,0.0f};
	b3BodyId body = b3CreateBody(worldId, &bodyDef);
	b3BoxHull box = b3MakeBoxHull(0.3f,0.01f,0.3f);
	b3CreateHullShape(body, &shapeDef, &box.base);
	Print("needle-mesh", worldId);
	StepTwiceAndPrint("needle-mesh-step2", worldId);
	b3DestroyWorld(worldId);
	for (int i = 0; i < 4; ++i) b3DestroyMesh(needles[i]);
}

static void CreateMeshDropGroundProbe(b3WorldId worldId, bool walls)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId, &bodyDef);
	b3MeshData* mesh = b3CreateWaveMesh(40,40,1.0f,0.5f,0.1f,0.2f);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.filter.categoryBits = 1;
	b3CreateMeshShape(ground, &shapeDef, mesh, b3Vec3_one);
	if (walls)
	{
		AddContinuousWall(ground,&shapeDef,(b3Vec3){0.0f,1.0f,-20.0f},20.0f,1.0f,0.1f);
		AddContinuousWall(ground,&shapeDef,(b3Vec3){0.0f,1.0f,20.0f},20.0f,1.0f,0.1f);
		AddContinuousWall(ground,&shapeDef,(b3Vec3){-20.0f,1.0f,0.0f},0.1f,1.0f,20.0f);
		AddContinuousWall(ground,&shapeDef,(b3Vec3){20.0f,1.0f,0.0f},0.1f,1.0f,20.0f);
	}
	b3DestroyMesh(mesh);
}

static void CreateMeshDropBodiesProbe(b3WorldId worldId, uint32_t seed)
{
	b3BoxHull box = b3MakeBoxHull(0.02f,0.2f,0.04f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.baseMaterial.rollingResistance = 0.1f;
	shapeDef.filter.categoryBits = 2;
	shapeDef.filter.maskBits = 1;
	continuousRandomSeed = seed;
	for (int i = 0; i < 32; ++i)
	{
		for (int j = 0; j < 32; ++j)
		{
			bodyDef.position = (b3Vec3){0.5f * (i - 16.0f),5.0f,0.5f * (j - 16.0f)};
			bodyDef.linearVelocity = ContinuousRandomVec(-1.0f,1.0f);
			bodyDef.angularVelocity = ContinuousRandomVec(-5.0f,5.0f);
			bodyDef.userData = (void*)(((intptr_t)j << 32) | (intptr_t)i);
			b3BodyId body = b3CreateBody(worldId, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &box.base);
		}
	}
}

static void MeshDropSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	CreateMeshDropGroundProbe(worldId, true);
	CreateMeshDropBodiesProbe(worldId, 3963634789u);
	Print("mesh-drop", worldId);
	b3DestroyWorld(worldId);
}

static void MeshDropUnitTestSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	CreateMeshDropGroundProbe(worldId, false);
	CreateMeshDropBodiesProbe(worldId, 3963634789u);
	Print("mesh-drop-unit-test", worldId);
	b3DestroyWorld(worldId);
}

static b3MeshData* CreateHumpProbe(float cellWidth)
{
	b3Vec3 vertices[6];
	int index = 0;
	float x = -0.5f * cellWidth;
	for (int ix = 0; ix <= 1; ++ix)
	{
		float z = -cellWidth;
		for (int iz = 0; iz <= 2; ++iz)
		{
			vertices[index] = (b3Vec3){x, iz == 1 ? 0.05f * cellWidth : 0.0f, z};
			z += cellWidth; index += 1;
		}
		x += cellWidth;
	}
	int indices[12]; index = 0;
	for (int iz = 0; iz < 2; ++iz)
	{
		int i1 = iz, i2 = i1 + 1, i3 = i2 + 3, i4 = i3 - 1;
		indices[index++] = i1; indices[index++] = i2; indices[index++] = i3;
		indices[index++] = i3; indices[index++] = i4; indices[index++] = i1;
	}
	b3MeshDef def = {0};
	def.vertices = vertices; def.vertexCount = 6;
	def.indices = indices; def.triangleCount = 4;
	def.useMedianSplit = true; def.identifyEdges = true;
	return b3CreateMesh(&def, NULL, 0);
}

static void HumpMeshSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId,20.0f);
	b3MeshData* hump = CreateHumpProbe(8.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody(worldId,&bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateMeshShape(ground,&shapeDef,hump,b3Vec3_one);
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){0.0f,5.0f,0.0f};
	bodyDef.linearVelocity = (b3Vec3){0.0f,-50.0f,0.0f};
	b3BodyId body = b3CreateBody(worldId,&bodyDef);
	b3BoxHull box = b3MakeBoxHull(0.5f,0.05f,1.0f);
	b3CreateHullShape(body,&shapeDef,&box.base);
	Print("hump-mesh",worldId);
	StepTwiceAndPrint("hump-mesh-step2",worldId);
	b3DestroyWorld(worldId); b3DestroyMesh(hump);
}

static void IsFastSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId,40.0f);
	b3BoxHull box = b3MakeBoxHull(0.5f,10.0f,0.5f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody; bodyDef.gravityScale = 0.0f;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Pos positions[3] = {{-12.0f,20.0f,0.0f},{0.0f,20.0f,0.0f},{12.0f,20.0f,0.0f}};
	b3Vec3 omega[3] = {{0.0f,0.0f,4.0f},{0.0f,4.0f,0.0f},{4.0f,0.0f,0.0f}};
	for (int i = 0; i < 3; ++i)
	{
		bodyDef.position = positions[i]; bodyDef.angularVelocity = omega[i];
		b3BodyId body = b3CreateBody(worldId,&bodyDef);
		b3CreateHullShape(body,&shapeDef,&box.base);
	}
	Print("is-fast",worldId);
	StepTwiceAndPrint("is-fast-step2",worldId);
	b3DestroyWorld(worldId);
}

static void StallSetup(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId worldId = b3CreateWorld(&worldDef);
	AddGround(worldId,500.0f);
	b3MeshData* mesh = b3CreateTorusMesh(200,200,2.0f,1.0f);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.name = "torus"; bodyDef.position.y = 2.0f;
	b3BodyId torus = b3CreateBody(worldId,&bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateMeshShape(torus,&shapeDef,mesh,b3Vec3_one);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody; bodyDef.isBullet = true; bodyDef.name = "rock";
	bodyDef.position = (b3Vec3){0.0f,1.0f,-10.0f};
	bodyDef.linearVelocity = (b3Vec3){0.0f,0.0f,600.0f};
	bodyDef.angularVelocity = (b3Vec3){0.0f,0.0f,20.0f};
	b3BodyId bullet = b3CreateBody(worldId,&bodyDef);
	b3HullData* rock = b3CreateRock(0.25f);
	b3CreateHullShape(bullet,&shapeDef,rock);
	Print("stall",worldId);
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	Print("stall-step1", worldId);
	PrintBody("stall-body-step1", bullet);
	b3World_Step(worldId, 1.0f / 60.0f, 4);
	Print("stall-step2",worldId);
	PrintBody("stall-body-step2", bullet);
	b3DestroyWorld(worldId); b3DestroyMesh(mesh); b3DestroyHull(rock);
}

int main(void)
{
	HighResistance();
	IsotropicFriction();
	SlideTwist();
	RayCurtain();
	SimpleCompound();
	CompoundSpheresSetup();
	CompoundHullsSetup();
	TileFloorSetup();
	MeshTileSetup();
	HeightField();
	GridMesh();
	SingleBox();
	SphereStack();
	CapsuleStack();
	Cylinder();
	CylinderStack();
	BoxStack();
	Wedge();
	Pyramid2D();
	CardHouseThick();
	CardHouse();
	JengaStack();
	Dominoes();
	Arch();
	DoubleDomino();
	SpinningBooks();
	LockMixing();
	FixedRotation();
	ThinWall();
	HighMassRatio1();
	TinyPyramid();
	OverlapRecovery();
	OverflowColorPile();
	SensorVisitSetup();
	HitEventSetup();
	MoveEventSetup();
	JointEventSetup();
	PersistentContactSetup();
	SensorHitsSetup();
	DistanceJointSample();
	FilterJointSample();
	BodyTypeSample();
	WeebleSample();
	DisableBodySample();
	KinematicSample();
	MotorJointSetup();
	PrismaticJointSetup();
	SphericalJointSetup();
	ParallelJointSetup();
	RevoluteJointSetup();
	WeldJointSetup();
	WheelJointSetup();
	BallAndChainSetup();
	TopDownFrictionSetup();
	DoorSetup();
	BridgeSetup();
	MotionLocksSetup();
	DrivingSetup();
	GearLiftSetup();
	StaticInvokeSetup();
	ConveyorBeltSetup();
	ConveyorMeshSetup();
	WindSetup();
	WindDropSetup();
	WindFlapSetup();
	BodyCastSetup();
	BounceHouseSetup();
	SpinningStickSetup();
	BulletVersusStackSetup();
	NeedleMeshSetup();
	MeshDropSetup();
	MeshDropUnitTestSetup();
	HumpMeshSetup();
	IsFastSetup();
	StallSetup();
	return 0;
}
