#include <box3d/box3d.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void mutate_body(b3BodyId body, b3BodyId sacrificial)
{
	b3Body_SetAwake(body, false);
	b3Body_SetAwake(body, true);
	b3Body_SetTransform(body, (b3Vec3){1.0f, 2.0f, 3.0f}, b3Quat_identity);
	b3Body_SetType(body, b3_kinematicBody);
	b3Body_SetType(body, b3_dynamicBody);
	b3Body_SetName(body, "journal-body");
	b3Body_EnableSleep(body, false);
	b3Body_EnableSleep(body, true);
	b3Body_SetSleepThreshold(body, 0.125f);
	b3Body_Disable(body);
	b3Body_Enable(body);

	b3MotionLocks locks = {0};
	locks.linearZ = true;
	locks.angularY = true;
	b3Body_SetMotionLocks(body, locks);
	b3Body_SetLinearVelocity(body, (b3Vec3){2.0f, -1.0f, 0.5f});
	b3Body_SetAngularVelocity(body, (b3Vec3){0.25f, -0.5f, 0.75f});
	b3Body_SetBullet(body, true);
	b3Body_EnableContactRecycling(body, false);
	b3Body_EnableHitEvents(body, true);

	b3Matrix3 inertia = {{3.0f, 0.0f, 0.0f}, {0.0f, 4.0f, 0.0f}, {0.0f, 0.0f, 5.0f}};
	b3MassData massData = {2.0f, {0.1f, -0.2f, 0.3f}, inertia};
	b3Body_SetMassData(body, massData);
	b3Body_ApplyMassFromShapes(body);
	b3Body_SetLinearDamping(body, 0.2f);
	b3Body_SetAngularDamping(body, 0.3f);
	b3Body_SetGravityScale(body, -0.75f);

	b3Body_ApplyForce(body, (b3Vec3){1.0f, 2.0f, -3.0f}, (b3Vec3){1.5f, 2.25f, 2.75f}, true);
	b3Body_ApplyForceToCenter(body, (b3Vec3){-0.5f, 0.75f, 1.25f}, true);
	b3Body_ApplyTorque(body, (b3Vec3){0.4f, -0.6f, 0.8f}, true);
	b3Body_ApplyLinearImpulse(body, (b3Vec3){0.2f, 0.3f, -0.4f}, (b3Vec3){1.25f, 2.5f, 3.0f}, true);
	b3Body_ApplyLinearImpulseToCenter(body, (b3Vec3){-0.1f, 0.15f, 0.25f}, true);
	b3Body_ApplyAngularImpulse(body, (b3Vec3){0.05f, -0.075f, 0.1f}, true);
	b3WorldTransform target = {{2.0f, 4.0f, 6.0f}, {{0.0f, 0.0f, 0.6f}, 0.8f}};
	b3Body_SetTargetTransform(body, target, 1.0f / 60.0f, true);
	b3DestroyBody(sacrificial);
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
	b3BodyId body = b3CreateBody(world, &bodyDef);
	b3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateSphereShape(body, &shapeDef, &sphere);
	b3BodyId sacrificial = b3CreateBody(world, &bodyDef);

	b3Recording* recording = b3CreateRecording(64);
	b3World_StartRecording(world, recording);
	mutate_body(body, sacrificial);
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
