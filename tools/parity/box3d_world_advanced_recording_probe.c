#include <box3d/box3d.h>
#include "physics_world.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char** argv)
{
	if (argc == 3 && strcmp(argv[1], "validate") == 0)
	{
		b3Recording* recording = b3LoadRecordingFromFile(argv[2]);
		if (recording == NULL)
		{
			return 3;
		}
		bool ok = b3ValidateReplay(b3Recording_GetData(recording), b3Recording_GetSize(recording), 1);
		b3DestroyRecording(recording);
		printf("%d\n", ok ? 1 : 0);
		return ok ? 0 : 4;
	}

	if (argc != 4)
	{
		return 1;
	}

	int targetIndex = atoi(argv[2]);
	int targetGeneration = atoi(argv[3]);
	if (targetIndex < 1 || targetIndex > B3_MAX_WORLDS || targetGeneration < 0)
	{
		return 1;
	}

	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = (b3Vec3){ 0.0f, 0.0f, 0.0f };
	b3WorldId holders[B3_MAX_WORLDS] = { 0 };
	for (int i = 1; i < targetIndex; ++i)
	{
		holders[i - 1] = b3CreateWorld(&worldDef);
	}
	for (int i = 0; i < targetGeneration; ++i)
	{
		b3WorldId burn = b3CreateWorld(&worldDef);
		b3DestroyWorld(burn);
	}

	b3WorldId world = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = (b3Pos){ -4.0f, 1.0f, 0.5f };
	b3BodyId ground = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.filter.categoryBits = 0x2;
	b3CreateSphereShape(ground, &shapeDef, &(b3Sphere){ { 0.0f, 0.0f, 0.0f }, 0.75f });

	bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Pos){ 2.0f, 0.5f, -0.25f };
	b3BodyId body = b3CreateBody(world, &bodyDef);
	shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	shapeDef.filter.categoryBits = 0x4;
	shapeDef.explosionScale = 1.25f;
	b3CreateSphereShape(body, &shapeDef, &(b3Sphere){ { 0.25f, -0.5f, 0.75f }, 0.8f });

	b3Recording* recording = b3CreateRecording(64);
	b3World_StartRecording(world, recording);
	b3ExplosionDef explosion = b3DefaultExplosionDef();
	explosion.maskBits = 0x4;
	explosion.position = (b3Pos){ 0.0f, 0.0f, 0.0f };
	explosion.radius = 0.25f;
	explosion.falloff = 4.0f;
	explosion.impulsePerArea = 7.5f;
	b3World_Explode(world, &explosion);
	b3World_RebuildStaticTree(world);
	b3World_EnableSpeculative(world, false);
	b3World_Step(world, 0.0f, 1);
	b3World_StopRecording(world);

	int ok = b3SaveRecordingToFile(recording, argv[1]);
	printf("%d\n", b3Recording_GetSize(recording));
	b3DestroyRecording(recording);
	b3DestroyWorld(world);
	for (int i = 0; i < targetIndex - 1; ++i)
	{
		b3DestroyWorld(holders[i]);
	}
	return ok ? 0 : 2;
}
