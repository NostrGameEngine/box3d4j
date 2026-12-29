#include <box3d/box3d.h>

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
	b3WorldId holders[B3_MAX_WORLDS] = {0};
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
	b3Recording* recording = b3CreateRecording(64);
	b3World_StartRecording(world, recording);
	b3World_EnableSleeping(world, false);
	b3World_EnableContinuous(world, false);
	b3World_SetRestitutionThreshold(world, 0.75f);
	b3World_SetHitEventThreshold(world, 0.5f);
	b3World_SetGravity(world, (b3Vec3){1.0f, -2.0f, 3.0f});
	b3World_SetContactTuning(world, 22.0f, 0.6f, 3.0f);
	b3World_SetContactRecycleDistance(world, 0.125f);
	b3World_SetMaximumLinearSpeed(world, 321.0f);
	b3World_EnableWarmStarting(world, false);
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
