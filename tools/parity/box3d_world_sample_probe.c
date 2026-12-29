// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>
#include "human.h"
#include "physics_world.h"
#include "recording.h"
#include "stability.h"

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
	b3Counters c = b3World_GetCounters(world);
	b3AABB a = b3World_GetBounds(world);
	printf("world %s %016llx %d %d %d %d %08x %08x %08x %08x %08x %08x\n", name,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)), c.bodyCount,
		c.shapeCount, c.contactCount, c.jointCount, Bits(a.lowerBound.x), Bits(a.lowerBound.y),
		Bits(a.lowerBound.z), Bits(a.upperBound.x), Bits(a.upperBound.y), Bits(a.upperBound.z));
}

static void PrintStep(const char* name, b3WorldId world)
{
	b3Counters c = b3World_GetCounters(world);
	printf("step %s %d %d %d %d\n", name, c.bodyCount, c.shapeCount, c.contactCount, c.jointCount);
}

static void Step(b3WorldId world, int count)
{
	for (int i = 0; i < count; ++i)
	{
		b3World_Step(world, 1.0f / 60.0f, 4);
	}
}

static b3WorldId CreateFarStack(float offsetKilometers)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	b3Pos base = {1000.0f * offsetKilometers, 0.0f, 0.0f};

	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.name = "ground";
	bodyDef.position = b3OffsetPos(base, (b3Vec3){0.0f, -1.0f, 0.0f});
	b3BodyId ground = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull groundHull = b3MakeBoxHull(12.0f, 1.0f, 12.0f);
	b3CreateHullShape(ground, &shapeDef, &groundHull.base);

	b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	shapeDef = b3DefaultShapeDef();
	for (int i = 0; i < 6; ++i)
	{
		float skew = 0.02f * (i & 1 ? 1.0f : -1.0f);
		bodyDef.position = b3OffsetPos(base, (b3Vec3){skew, 0.5f + i, 0.0f});
		b3BodyId body = b3CreateBody(world, &bodyDef);
		b3CreateHullShape(body, &shapeDef, &box.base);
	}
	return world;
}

static void FarStack(void)
{
	const float offsets[] = {0.0f, 10.0f, 100.0f, 1000.0f, 10000.0f};
	const char* names[] = {"far-stack-origin", "far-stack-10km", "far-stack-100km",
		"far-stack-1000km", "far-stack-10000km"};
	for (int i = 0; i < 5; ++i)
	{
		b3WorldId world = CreateFarStack(offsets[i]);
		PrintWorld(names[i], world);
		if (i == 0 || i == 4)
		{
			Step(world, 2);
			char stepName[64];
			snprintf(stepName, sizeof(stepName), "%s-step2", names[i]);
			PrintStep(stepName, world);
		}
		b3DestroyWorld(world);
	}
}

static void FarPyramid(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	b3Pos base = {1000.0f * 10000.0f, 0.0f, 0.0f};
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = b3OffsetPos(base, (b3Vec3){0.0f, -1.0f, 0.0f});
	b3BodyId ground = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull groundHull = b3MakeBoxHull(400.0f, 1.0f, 400.0f);
	b3CreateHullShape(ground, &shapeDef, &groundHull.base);

	int baseCount = 40;
	float h = 0.5f;
	float shift = h;
	b3BoxHull box = b3MakeBoxHull(h, h, h);
	shapeDef.density = 100.0f;
	bodyDef.type = b3_dynamicBody;
	for (int i = 0; i < baseCount; ++i)
	{
		float y = (2.0f * i + 1.0f) * shift;
		for (int j = i; j < baseCount; ++j)
		{
			float x = (i + 1.0f) * shift + 2.0f * (j - i) * shift - h * baseCount;
			bodyDef.position = b3OffsetPos(base, (b3Vec3){x, y, 0.0f});
			b3BodyId body = b3CreateBody(world, &bodyDef);
			b3CreateHullShape(body, &shapeDef, &box.base);
		}
	}
	PrintWorld("far-pyramid", world);
	Step(world, 2);
	PrintStep("far-pyramid-step2", world);
	b3DestroyWorld(world);
}

static void FarRagdolls(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	b3Pos base = {1000.0f * 1000.0f, 0.0f, 0.0f};
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = b3OffsetPos(base, (b3Vec3){0.0f, -1.0f, 0.0f});
	b3BodyId ground = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3MeshData* mesh = b3CreateGridMesh(20, 20, 1.0f, 1, true);
	b3CreateMeshShape(ground, &shapeDef, mesh, b3Vec3_one);
	Human humans[20] = {0};
	for (int i = 0; i < 20; ++i)
	{
		b3Vec3 offset = {0.15f * (i - 10.0f), 2.0f + 0.25f * i, 0.15f * (10.0f - i)};
		CreateHuman(humans + i, world, b3OffsetPos(base, offset), 10.0f, 0.5f, 0.7f, i, NULL, false);
	}
	PrintWorld("far-ragdolls", world);
	Step(world, 2);
	PrintStep("far-ragdolls-step2", world);
	b3DestroyWorld(world);
	b3DestroyMesh(mesh);
}

static void FarMeshDrop(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	b3Pos base = {1000.0f * 1000.0f, 0.0f, 1000.0f * 1000.0f};
	MeshDropData data = CreateMeshDrop(world, base);
	PrintWorld("far-mesh-drop", world);
	Step(world, 2);
	PrintStep("far-mesh-drop-step2", world);
	b3DestroyWorld(world);
	DestroyMeshDrop(&data);
}

int main(void)
{
	FarStack();
	FarPyramid();
	FarRagdolls();
	FarMeshDrop();
	return 0;
}
