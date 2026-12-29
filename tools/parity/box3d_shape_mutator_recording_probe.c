#include <box3d/box3d.h>

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static uint32_t bits(float value)
{
	uint32_t result;
	memcpy(&result, &value, sizeof(result));
	return result;
}

static void mutate_shape(b3ShapeId shape, b3ShapeId capsuleShape, b3ShapeId sacrificial)
{
	b3Shape_SetDensity(shape, 2.0f, true);
	b3Shape_SetDensity(shape, 3.0f, true);
	b3Shape_SetFriction(shape, 0.35f);
	b3Shape_SetRestitution(shape, 0.45f);

	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	material.friction = 0.6f;
	material.restitution = 0.2f;
	material.rollingResistance = 0.1f;
	material.tangentVelocity = (b3Vec3){1.0f, -2.0f, 3.0f};
	material.userMaterialId = UINT64_C(0x1122334455667788);
	material.customColor = UINT32_C(0xAABBCCDD);
	b3Shape_SetSurfaceMaterial(shape, material);

	b3Filter filter = b3DefaultFilter();
	b3Shape_SetFilter(shape, filter, false);
	filter.categoryBits = UINT64_C(0x0123456789ABCDEF);
	filter.maskBits = UINT64_C(0xFEDCBA9876543210);
	filter.groupIndex = -7;
	b3Shape_SetFilter(shape, filter, true);

	b3Shape_EnableSensorEvents(shape, true);
	b3Shape_EnableContactEvents(shape, true);
	b3Shape_EnablePreSolveEvents(shape, true);
	b3Shape_EnableHitEvents(shape, true);
	b3Sphere replacementSphere = {{-0.4f, 0.1f, 0.2f}, 0.6f};
	b3Shape_SetSphere(capsuleShape, &replacementSphere);
	b3Capsule replacementCapsule = {{0.1f, -0.5f, 0.0f}, {0.9f, 0.25f, 0.4f}, 0.2f};
	b3Shape_SetCapsule(shape, &replacementCapsule);
	b3DestroyShape(sacrificial, true);
	b3Shape_ApplyWind(capsuleShape, (b3Vec3){3.0f, -1.0f, 2.0f}, 0.8f, 0.25f, 12.0f, true);
	b3Shape_ApplyWind(shape, (b3Vec3){-2.0f, 4.0f, 0.5f}, 0.65f, 0.4f, 9.0f, true);
}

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
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.type = b3_dynamicBody;
	bodyDef.linearVelocity = (b3Vec3){1.0f, -2.0f, 0.5f};
	bodyDef.angularVelocity = (b3Vec3){0.0f, 0.0f, 1.0f};
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 2.0f;
	b3Sphere sphere = {{0.5f, 0.0f, 0.0f}, 0.75f};
	b3ShapeId shape = b3CreateSphereShape(body, &shapeDef, &sphere);
	b3Capsule capsule = {{-0.5f, -0.25f, 0.1f}, {0.25f, 0.75f, -0.2f}, 0.3f};
	b3ShapeId capsuleShape = b3CreateCapsuleShape(body, &shapeDef, &capsule);
	b3Sphere otherSphere = {{-0.25f, 0.5f, 0.0f}, 0.25f};
	b3ShapeId sacrificial = b3CreateSphereShape(body, &shapeDef, &otherSphere);

	b3Recording* recording = b3CreateRecording(64);
	b3World_StartRecording(world, recording);
	mutate_shape(shape, capsuleShape, sacrificial);
	b3World_Step(world, 1.0f / 60.0f, 2);
	b3World_StopRecording(world);

	int ok = b3SaveRecordingToFile(recording, argv[1]);
	b3Pos position = b3Body_GetPosition(body);
	b3Vec3 linearVelocity = b3Body_GetLinearVelocity(body);
	b3Vec3 angularVelocity = b3Body_GetAngularVelocity(body);
	printf("%d pose %08x %08x %08x linear %08x %08x %08x angular %08x %08x %08x\n",
		b3Recording_GetSize(recording), bits(position.x), bits(position.y), bits(position.z),
		bits(linearVelocity.x), bits(linearVelocity.y), bits(linearVelocity.z),
		bits(angularVelocity.x), bits(angularVelocity.y), bits(angularVelocity.z));
	b3DestroyRecording(recording);
	b3DestroyWorld(world);
	for (int i = 0; i < targetIndex - 1; ++i)
	{
		b3DestroyWorld(holders[i]);
	}
	return ok ? 0 : 2;
}
