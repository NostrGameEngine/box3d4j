// SPDX-License-Identifier: MIT

#include <box3d/box3d.h>

#include "physics_world.h"
#include "recording.h"

#include <stdio.h>

static b3WorldId Populate(int workerCount)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.enableSleep = false;
	worldDef.workerCount = workerCount;
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3Sphere sphere = {b3Vec3_zero, 0.25f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	for (int i = 0; i < 193; ++i)
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Vec3){4.0f * (i % 20), 10.0f + 4.0f * (i / 20), 0.0f};
		b3BodyId bodyId = b3CreateBody(worldId, &bodyDef);
		b3CreateSphereShape(bodyId, &shapeDef, &sphere);
	}
	return worldId;
}

static void RunPairTasks(int workerCount)
{
	b3WorldId worldId = Populate(workerCount);
	b3World_Step(worldId, 0.0f, 1);
	printf("pair tasks workers %d %d\n", workerCount, b3World_GetCounters(worldId).taskCount);
	b3DestroyWorld(worldId);
}

static void RunSensorTasks(int workerCount)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.workerCount = workerCount;
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.isSensor = true;
	shapeDef.enableSensorEvents = true;
	b3Sphere sphere = {b3Vec3_zero, 0.25f};
	for (int i = 0; i < 33; ++i)
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.position = (b3Vec3){10.0f * i, 0.0f, 0.0f};
		b3BodyId bodyId = b3CreateBody(worldId, &bodyDef);
		b3CreateSphereShape(bodyId, &shapeDef, &sphere);
	}
	b3World_Step(worldId, 0.0f, 1);
	b3World_Step(worldId, 0.0f, 1);
	printf("sensor tasks workers %d %d\n", workerCount, b3World_GetCounters(worldId).taskCount);
	b3DestroyWorld(worldId);
}

static void RunCollideTasks(int workerCount)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.workerCount = workerCount;
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3Sphere sphere = {b3Vec3_zero, 1.0f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	for (int i = 0; i < 41; ++i)
	{
		b3BodyDef staticDef = b3DefaultBodyDef();
		staticDef.position = (b3Vec3){10.0f * i, 0.0f, 0.0f};
		b3BodyId staticBody = b3CreateBody(worldId, &staticDef);
		b3CreateSphereShape(staticBody, &shapeDef, &sphere);

		b3BodyDef dynamicDef = b3DefaultBodyDef();
		dynamicDef.type = b3_dynamicBody;
		dynamicDef.position = staticDef.position;
		b3BodyId dynamicBody = b3CreateBody(worldId, &dynamicDef);
		b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
	}
	b3World_Step(worldId, 0.0f, 1);
	b3World_Step(worldId, 0.0f, 1);
	printf("collide tasks workers %d %d\n", workerCount, b3World_GetCounters(worldId).taskCount);
	b3DestroyWorld(worldId);
}

static void Run(int workerCount)
{
	b3WorldId worldId = Populate(workerCount);
	for (int i = 0; i < 10; ++i)
	{
		b3World_Step(worldId, 1.0f / 60.0f, 2);
	}
	printf("workers %d %016llx\n", workerCount,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(worldId)));
	b3DestroyWorld(worldId);
}

static void RunColoredContacts(int workerCount)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = b3Vec3_zero;
	worldDef.enableSleep = false;
	worldDef.workerCount = workerCount;
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Sphere sphere = {b3Vec3_zero, 1.0f};
	for (int i = 0; i < 65; ++i)
	{
		b3BodyDef staticDef = b3DefaultBodyDef();
		staticDef.position = (b3Vec3){4.0f * i, 0.0f, 0.0f};
		b3BodyId staticBody = b3CreateBody(worldId, &staticDef);
		b3CreateSphereShape(staticBody, &shapeDef, &sphere);

		b3BodyDef dynamicDef = b3DefaultBodyDef();
		dynamicDef.type = b3_dynamicBody;
		dynamicDef.position = (b3Vec3){4.0f * i + 1.5f, 0.0f, 0.0f};
		b3BodyId dynamicBody = b3CreateBody(worldId, &dynamicDef);
		b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
	}
	for (int i = 0; i < 5; ++i)
	{
		b3World_Step(worldId, 1.0f / 60.0f, 2);
	}
	printf("colored contacts workers %d %016llx\n", workerCount,
		(unsigned long long)b3HashWorldState(b3GetWorldFromId(worldId)));
	b3DestroyWorld(worldId);
}

int main(void)
{
	RunPairTasks(1);
	RunPairTasks(2);
	RunPairTasks(3);
	RunPairTasks(4);
	RunPairTasks(8);
	RunSensorTasks(1);
	RunSensorTasks(2);
	RunSensorTasks(3);
	RunSensorTasks(4);
	RunSensorTasks(8);
	RunCollideTasks(1);
	RunCollideTasks(2);
	RunCollideTasks(3);
	RunCollideTasks(4);
	RunCollideTasks(8);
	Run(1);
	Run(2);
	Run(3);
	Run(4);
	Run(8);
	RunColoredContacts(1);
	RunColoredContacts(2);
	RunColoredContacts(3);
	RunColoredContacts(4);
	RunColoredContacts(8);
	return 0;
}
