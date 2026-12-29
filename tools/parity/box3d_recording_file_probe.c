#include <box3d/box3d.h>

#include "recording.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint64_t Hash(const uint8_t* data, int size)
{
	uint64_t hash = B3_SNAP_FNV_INIT;
	for (int i = 0; i < size; ++i) hash = (hash ^ data[i]) * B3_SNAP_FNV_PRIME;
	return hash;
}

static int Write(const char* path)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = (b3Vec3){0.0f, -5.0f, 0.0f};
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.position = (b3Vec3){1.0f, 2.0f, 3.0f};
	b3BodyId bodyId = b3CreateBody(worldId, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Sphere sphere = {.center = {0.0f, 0.0f, 0.0f}, .radius = 0.5f};
	b3CreateSphereShape(bodyId, &shapeDef, &sphere);
	b3Recording* recording = b3CreateRecording(128);
	b3World_StartRecording(worldId, recording);
	b3Body_SetLinearVelocity(bodyId, (b3Vec3){2.0f, 0.0f, 0.0f});
	b3World_Step(worldId, 1.0f / 60.0f, 2);
	b3World_StopRecording(worldId);
	int ok = b3SaveRecordingToFile(recording, path);
	b3DestroyRecording(recording);
	b3DestroyWorld(worldId);
	return ok ? 0 : 2;
}

static int Read(const char* path)
{
	b3Recording* recording = b3LoadRecordingFromFile(path);
	if (recording == NULL) return 3;
	int size = b3Recording_GetSize(recording);
	const uint8_t* data = b3Recording_GetData(recording);
	printf("%d %016llx\n", size, (unsigned long long)Hash(data, size));
	b3DestroyRecording(recording);
	return 0;
}

int main(int argc, char** argv)
{
	if (argc != 3) return 1;
	if (strcmp(argv[1], "write") == 0) return Write(argv[2]);
	if (strcmp(argv[1], "read") == 0) return Read(argv[2]);
	return 1;
}
