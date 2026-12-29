#include <box3d/box3d.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool overlap_callback(b3ShapeId shapeId, void* context)
{
	(void)shapeId;
	(void)context;
	return true;
}

static float cast_callback(b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
	uint64_t material, int triangle, int child, void* context)
{
	(void)shapeId; (void)point; (void)normal; (void)fraction;
	(void)material; (void)triangle; (void)child; (void)context;
	return 1.0f;
}

static bool mover_callback(b3ShapeId shapeId, void* context)
{
	(void)shapeId;
	(void)context;
	return true;
}

static bool plane_callback(b3ShapeId shapeId, const b3PlaneResult* planes, int count, void* context)
{
	(void)shapeId;
	(void)planes;
	(void)count;
	(void)context;
	return true;
}

static void create_sphere(b3WorldId world, b3BodyType type, float x, float radius,
	uint64_t category, uint64_t material)
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = type;
	bodyDef.position = (b3Pos){ x, 0.0f, 0.0f };
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.filter.categoryBits = category;
	shapeDef.baseMaterial.userMaterialId = material;
	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, radius };
	b3CreateSphereShape(body, &shapeDef, &sphere);
}

int main(int argc, char** argv)
{
	if (argc == 3 && strcmp(argv[1], "validate") == 0)
	{
		b3Recording* recording = b3LoadRecordingFromFile(argv[2]);
		if (recording == NULL) return 3;
		bool ok = b3ValidateReplay(b3Recording_GetData(recording), b3Recording_GetSize(recording), 1);
		b3DestroyRecording(recording);
		printf("%d\n", ok ? 1 : 0);
		return ok ? 0 : 4;
	}
	if (argc != 4) return 1;
	int targetIndex = atoi(argv[2]);
	int targetGeneration = atoi(argv[3]);
	if (targetIndex < 1 || targetIndex > B3_MAX_WORLDS || targetGeneration < 0) return 1;
	b3WorldDef worldDef = b3DefaultWorldDef();
	b3WorldId holders[B3_MAX_WORLDS] = {0};
	for (int i = 1; i < targetIndex; ++i) holders[i - 1] = b3CreateWorld(&worldDef);
	for (int i = 0; i < targetGeneration; ++i) { b3WorldId burn = b3CreateWorld(&worldDef); b3DestroyWorld(burn); }
	b3WorldId world = b3CreateWorld(&worldDef);
	create_sphere(world, b3_staticBody, 0.0f, 1.0f, 1, 11);
	create_sphere(world, b3_kinematicBody, 4.0f, 1.0f, 2, 22);
	create_sphere(world, b3_dynamicBody, 8.0f, 1.0f, 4, 33);

	b3Recording* recording = b3CreateRecording(64);
	b3World_StartRecording(world, recording);
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.id = UINT64_C(0x1122334455667788);
	filter.name = "query-aabb-tagged";
	b3AABB aabb = { { -2.0f, -2.0f, -2.0f }, { 10.0f, 2.0f, 2.0f } };
	b3World_OverlapAABB(world, aabb, filter, overlap_callback, NULL);
	filter = b3DefaultQueryFilter();
	b3Vec3 point = { 0.0f, 0.0f, 0.0f };
	b3ShapeProxy overlapProxy = { &point, 1, 1.25f };
	b3World_OverlapShape(world, (b3Pos){ 4.0f, 0.0f, 0.0f }, &overlapProxy, filter, overlap_callback, NULL);
	b3World_CastRay(world, (b3Pos){ -3.0f, 0.0f, 0.0f }, (b3Vec3){ 15.0f, 0.0f, 0.0f }, filter, cast_callback, NULL);
	b3ShapeProxy castProxy = { &point, 1, 0.25f };
	b3World_CastShape(world, (b3Pos){ -3.0f, 0.0f, 0.0f }, &castProxy,
		(b3Vec3){ 15.0f, 0.0f, 0.0f }, filter, cast_callback, NULL);
	b3World_CastRayClosest(world, (b3Pos){ -3.0f, 0.0f, 0.0f }, (b3Vec3){ 15.0f, 0.0f, 0.0f }, filter);
	b3Capsule castMover = { { 0.0f, -0.2f, 0.0f }, { 0.0f, 0.2f, 0.0f }, 0.25f };
	b3World_CastMover(world, (b3Pos){ -3.0f, 0.0f, 0.0f }, &castMover,
		(b3Vec3){ 15.0f, 0.0f, 0.0f }, filter, mover_callback, NULL);
	b3Capsule collideMover = { { -0.5f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.5f };
	b3World_CollideMover(world, (b3Pos){ 0.0f, 0.0f, 0.0f }, &collideMover, filter, plane_callback, NULL);
	b3World_Step(world, 0.0f, 1);
	b3World_StopRecording(world);
	int ok = b3SaveRecordingToFile(recording, argv[1]);
	printf("%d\n", b3Recording_GetSize(recording));
	b3DestroyRecording(recording);
	b3DestroyWorld(world);
	for (int i = 0; i < targetIndex - 1; ++i) b3DestroyWorld(holders[i]);
	return ok ? 0 : 2;
}
