// SPDX-License-Identifier: MIT
#include <box3d/box3d.h>

#include "physics_world.h"
#include "recording.h"
#include "world_snapshot.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void ConfigureBase(b3JointDef* base, b3BodyId bodyA, b3BodyId bodyB)
{
	base->bodyIdA = bodyA;
	base->bodyIdB = bodyB;
	base->localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
	base->localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
	base->forceThreshold = 7.5f;
	base->torqueThreshold = 8.5f;
	base->constraintHertz = 12.5f;
	base->constraintDampingRatio = 0.65f;
	base->drawScale = 1.75f;
	base->collideConnected = true;
}

static bool CreateConfiguredJoint(b3WorldId worldId, b3JointType type, b3BodyId bodyA, b3BodyId bodyB)
{
	if (type == b3_parallelJoint)
	{
		b3ParallelJointDef def = b3DefaultParallelJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.hertz = 2.0f;
		def.dampingRatio = 0.4f;
		def.maxTorque = 3.0f;
		b3CreateParallelJoint(worldId, &def);
	}
	else if (type == b3_distanceJoint)
	{
		b3DistanceJointDef def = b3DefaultDistanceJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.length = 2.0f;
		def.enableSpring = true;
		def.lowerSpringForce = -4.0f;
		def.upperSpringForce = 5.0f;
		def.hertz = 3.0f;
		def.dampingRatio = 0.6f;
		def.enableLimit = true;
		def.minLength = 1.0f;
		def.maxLength = 3.0f;
		def.enableMotor = true;
		def.maxMotorForce = 4.0f;
		def.motorSpeed = 0.2f;
		b3CreateDistanceJoint(worldId, &def);
	}
	else if (type == b3_filterJoint)
	{
		b3FilterJointDef def = b3DefaultFilterJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		b3CreateFilterJoint(worldId, &def);
	}
	else if (type == b3_motorJoint)
	{
		b3MotorJointDef def = b3DefaultMotorJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.linearVelocity = (b3Vec3){1.0f, -2.0f, 3.0f};
		def.maxVelocityForce = 6.0f;
		def.angularVelocity = (b3Vec3){-0.25f, 0.5f, -0.75f};
		def.maxVelocityTorque = 7.0f;
		def.linearHertz = 3.5f;
		def.linearDampingRatio = 0.3f;
		def.maxSpringForce = 8.0f;
		def.angularHertz = 4.5f;
		def.angularDampingRatio = 0.4f;
		def.maxSpringTorque = 9.0f;
		b3CreateMotorJoint(worldId, &def);
	}
	else if (type == b3_prismaticJoint)
	{
		b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.enableSpring = true;
		def.hertz = 2.5f;
		def.dampingRatio = 0.35f;
		def.targetTranslation = 0.4f;
		def.enableLimit = true;
		def.lowerTranslation = -1.0f;
		def.upperTranslation = 2.0f;
		def.enableMotor = true;
		def.maxMotorForce = 10.0f;
		def.motorSpeed = -0.6f;
		b3CreatePrismaticJoint(worldId, &def);
	}
	else if (type == b3_revoluteJoint)
	{
		b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.targetAngle = 0.1f;
		def.enableSpring = true;
		def.hertz = 3.25f;
		def.dampingRatio = 0.55f;
		def.enableLimit = true;
		def.lowerAngle = -0.5f;
		def.upperAngle = 0.75f;
		def.enableMotor = true;
		def.maxMotorTorque = 11.0f;
		def.motorSpeed = 0.8f;
		b3CreateRevoluteJoint(worldId, &def);
	}
	else if (type == b3_sphericalJoint)
	{
		b3SphericalJointDef def = b3DefaultSphericalJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.enableSpring = true;
		def.hertz = 2.75f;
		def.dampingRatio = 0.65f;
		def.targetRotation = b3Quat_identity;
		def.enableConeLimit = true;
		def.coneAngle = 0.5f;
		def.enableTwistLimit = true;
		def.lowerTwistAngle = -0.4f;
		def.upperTwistAngle = 0.6f;
		def.enableMotor = true;
		def.maxMotorTorque = 14.0f;
		def.motorVelocity = (b3Vec3){0.2f, -0.3f, 0.4f};
		b3CreateSphericalJoint(worldId, &def);
	}
	else if (type == b3_weldJoint)
	{
		b3WeldJointDef def = b3DefaultWeldJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.linearHertz = 1.5f;
		def.angularHertz = 2.5f;
		def.linearDampingRatio = 0.2f;
		def.angularDampingRatio = 0.3f;
		b3CreateWeldJoint(worldId, &def);
	}
	else if (type == b3_wheelJoint)
	{
		b3WheelJointDef def = b3DefaultWheelJointDef();
		ConfigureBase(&def.base, bodyA, bodyB);
		def.enableSuspensionSpring = true;
		def.suspensionHertz = 4.25f;
		def.suspensionDampingRatio = 0.7f;
		def.enableSuspensionLimit = true;
		def.lowerSuspensionLimit = -1.0f;
		def.upperSuspensionLimit = 2.0f;
		def.enableSpinMotor = true;
		def.maxSpinTorque = 15.0f;
		def.spinSpeed = 1.2f;
		def.enableSteering = true;
		def.steeringHertz = 3.75f;
		def.steeringDampingRatio = 0.5f;
		def.targetSteeringAngle = 0.25f;
		def.maxSteeringTorque = 16.0f;
		def.enableSteeringLimit = true;
		def.lowerSteeringLimit = -0.5f;
		def.upperSteeringLimit = 0.5f;
		b3CreateWheelJoint(worldId, &def);
	}
	else
	{
		return false;
	}

	return true;
}

static bool BuildAllJointScene(b3WorldId worldId, bool disabled)
{
	b3BodyDef staticDef = b3DefaultBodyDef();
	b3BodyId bodyA = b3CreateBody(worldId, &staticDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.25f};
	b3CreateSphereShape(bodyA, &shapeDef, &sphere);

	b3BodyId bodies[b3_wheelJoint + 1] = {0};
	for (int type = b3_parallelJoint; type <= b3_wheelJoint; ++type)
	{
		b3BodyDef dynamicDef = b3DefaultBodyDef();
		dynamicDef.type = b3_dynamicBody;
		dynamicDef.position = (b3Pos){2.4f + 3.0f * type, 0.25f * type, -0.1f * type};
		b3BodyId bodyB = b3CreateBody(worldId, &dynamicDef);
		b3CreateSphereShape(bodyB, &shapeDef, &sphere);
		if (!CreateConfiguredJoint(worldId, (b3JointType)type, bodyA, bodyB))
		{
			return false;
		}
		bodies[type] = bodyB;
	}

	if (!disabled)
	{
		b3World_Step(worldId, 0.0f, 1);
	}
	for (int type = b3_parallelJoint; type <= b3_wheelJoint; ++type)
	{
		if (disabled)
		{
			b3Body_Disable(bodies[type]);
		}
		else
		{
			b3Body_SetAwake(bodies[type], false);
		}
	}

	return true;
}

static bool BuildScene(b3WorldId worldId, const char* mode)
{
	if (strcmp(mode, "sleeping-all") == 0)
	{
		return BuildAllJointScene(worldId, false);
	}

	if (strcmp(mode, "disabled-all") == 0)
	{
		return BuildAllJointScene(worldId, true);
	}

	b3BodyDef staticDef = b3DefaultBodyDef();
	b3BodyId bodyA = b3CreateBody(worldId, &staticDef);
	b3BodyDef dynamicDef = b3DefaultBodyDef();
	dynamicDef.type = b3_dynamicBody;
	dynamicDef.position = (b3Pos){2.4f, 0.0f, 0.0f};
	b3BodyId bodyB = b3CreateBody(worldId, &dynamicDef);
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.25f};
	b3CreateSphereShape(bodyA, &shapeDef, &sphere);
	b3CreateSphereShape(bodyB, &shapeDef, &sphere);

	if (strcmp(mode, "sleeping-revolute") == 0)
	{
		b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
		ConfigureBase(&jointDef.base, bodyA, bodyB);
		jointDef.targetAngle = 0.15f;
		jointDef.enableSpring = true;
		jointDef.hertz = 3.5f;
		jointDef.dampingRatio = 0.45f;
		jointDef.enableLimit = true;
		jointDef.lowerAngle = -0.25f;
		jointDef.upperAngle = 0.35f;
		jointDef.enableMotor = true;
		jointDef.maxMotorTorque = 9.5f;
		jointDef.motorSpeed = -0.6f;
		b3CreateRevoluteJoint(worldId, &jointDef);
		b3World_Step(worldId, 0.0f, 1);
		b3Body_SetAwake(bodyB, false);
		return true;
	}

	if (strcmp(mode, "disabled-wheel") == 0)
	{
		b3WheelJointDef jointDef = b3DefaultWheelJointDef();
		ConfigureBase(&jointDef.base, bodyA, bodyB);
		jointDef.enableSuspensionSpring = true;
		jointDef.suspensionHertz = 3.5f;
		jointDef.suspensionDampingRatio = 0.45f;
		jointDef.enableSuspensionLimit = true;
		jointDef.lowerSuspensionLimit = -0.25f;
		jointDef.upperSuspensionLimit = 0.35f;
		jointDef.enableSpinMotor = true;
		jointDef.maxSpinTorque = 9.5f;
		jointDef.spinSpeed = -0.6f;
		jointDef.enableSteering = true;
		jointDef.steeringHertz = 4.25f;
		jointDef.steeringDampingRatio = 0.55f;
		jointDef.targetSteeringAngle = 0.15f;
		jointDef.maxSteeringTorque = 7.75f;
		jointDef.enableSteeringLimit = true;
		jointDef.lowerSteeringLimit = -0.2f;
		jointDef.upperSteeringLimit = 0.3f;
		b3CreateWheelJoint(worldId, &jointDef);
		b3Body_Disable(bodyB);
		return true;
	}

	return false;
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
		bool valid = b3ValidateReplay(b3Recording_GetData(recording), b3Recording_GetSize(recording), 1);
		b3DestroyRecording(recording);
		printf("%d\n", valid ? 1 : 0);
		return valid ? 0 : 4;
	}

	if (argc != 6)
	{
		return 1;
	}

	int targetIndex = atoi(argv[4]);
	int targetGeneration = atoi(argv[5]);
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
	b3WorldId worldId = b3CreateWorld(&worldDef);
	if (!BuildScene(worldId, argv[1]))
	{
		return 1;
	}

	b3Recording* scratch = b3CreateRecording(64);
	b3RecBuffer buffer = {0};
	int snapshotSize = b3SerializeWorld(b3GetWorldFromId(worldId), &buffer, scratch);
	FILE* snapshotFile = fopen(argv[2], "wb");
	if (snapshotFile == NULL)
	{
		return 2;
	}
	fwrite(buffer.data, 1, (size_t)snapshotSize, snapshotFile);
	fclose(snapshotFile);
	b3RecBufFree(&buffer);
	b3DestroyRecording(scratch);

	b3Recording* recording = b3CreateRecording(64);
	b3World_StartRecording(worldId, recording);
	b3World_StopRecording(worldId);
	bool saved = b3SaveRecordingToFile(recording, argv[3]);
	int recordingSize = b3Recording_GetSize(recording);
	b3DestroyRecording(recording);
	b3DestroyWorld(worldId);
	for (int i = targetIndex - 2; i >= 0; --i)
	{
		b3DestroyWorld(holders[i]);
	}

	printf("snapshot %d recording %d\n", snapshotSize, recordingSize);
	return saved ? 0 : 2;
}
