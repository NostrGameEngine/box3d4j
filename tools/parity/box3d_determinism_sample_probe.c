// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>
#include "determinism.h"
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
	printf("step %s %d %d %d %d\n", name, c.bodyCount, c.shapeCount,
		c.contactCount, c.jointCount);
}

static void PrintTrace(int step, b3WorldId world)
{
	b3Counters c = b3World_GetCounters(world);
	b3BodyEvents e = b3World_GetBodyEvents(world);
	printf("trace %d %016llx %d %d %d", step,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)), c.contactCount,
		b3World_GetAwakeBodyCount(world), e.moveCount);
	for (int i = 0; i < B3_GRAPH_COLOR_COUNT; ++i)
	{
		printf(" %d", c.colorCounts[i]);
	}
	printf("\n");
}

static void PrintLongTrace(int step, b3WorldId world)
{
	b3Counters c = b3World_GetCounters(world);
	b3BodyEvents e = b3World_GetBodyEvents(world);
	printf("long-trace %d %016llx %d %d %d\n", step,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(world)), c.contactCount,
		b3World_GetAwakeBodyCount(world), e.moveCount);
}

int main(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId world = b3CreateWorld(&worldDef);
	FallingRagdollData data = CreateFallingRagdolls(world);
	PrintWorld("falling-ragdolls", world);
	bool done = false;
	while (data.stepCount < 2)
	{
		b3World_Step(world, 1.0f / 60.0f, 4);
		done = UpdateFallingRagdolls(world, &data);
		PrintTrace(data.stepCount, world);
	}
	PrintStep("falling-ragdolls-step2", world);
	while (!done && data.stepCount < 2400)
	{
		b3World_Step(world, 1.0f / 60.0f, 4);
		done = UpdateFallingRagdolls(world, &data);
		PrintLongTrace(data.stepCount, world);
	}
	printf("result %d %d %d %08x %d\n", done ? 1 : 0, data.stepCount,
		data.sleepStep, data.hash, b3World_GetAwakeBodyCount(world));
	b3DestroyWorld(world);
	DestroyFallingRagdolls(&data);
	return 0;
}
