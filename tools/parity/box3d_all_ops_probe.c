#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char* outputPath;
static int preserveResult = -1;

static int preserveRecording(const char* path)
{
	preserveResult = rename(path, outputPath);
	return preserveResult;
}

#define remove(path) preserveRecording(path)
#include "../../vendor/box3d/test/test_recording.c"
#undef remove

int main(int argc, char** argv)
{
	if (argc == 3 && strcmp(argv[1], "validate") == 0)
	{
		b3Recording* recording = b3LoadRecordingFromFile(argv[2]);
		if (recording == NULL)
		{
			return 3;
		}
		bool valid = b3ValidateReplay(b3Recording_GetData(recording), b3Recording_GetSize(recording), 1);
		b3DestroyRecording(recording);
		printf("%d\n", valid ? 1 : 0);
		return valid ? 0 : 4;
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

	outputPath = argv[1];
	int result = AllOps();
	for (int i = 1; i < targetIndex; ++i)
	{
		b3DestroyWorld(holders[i - 1]);
	}
	if (result != 0)
	{
		return result;
	}

	return preserveResult == 0 ? 0 : 2;
}
