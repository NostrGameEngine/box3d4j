#include <box3d/box3d.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void set_base(b3JointDef* base, b3BodyId bodyA, b3BodyId bodyB)
{
	base->bodyIdA = bodyA;
	base->bodyIdB = bodyB;
	base->localFrameA = (b3Transform){{0.1f, -0.2f, 0.3f}, b3Quat_identity};
	base->localFrameB = (b3Transform){{-0.4f, 0.5f, -0.6f}, b3Quat_identity};
	base->forceThreshold = 12.0f;
	base->torqueThreshold = 13.0f;
	base->constraintHertz = 4.0f;
	base->constraintDampingRatio = 0.45f;
	base->drawScale = 1.25f;
	base->collideConnected = false;
}

static void exercise_joints(b3WorldId world, b3BodyId bodyA, b3BodyId bodyB)
{
	b3ParallelJointDef parallelDef = b3DefaultParallelJointDef();
	set_base(&parallelDef.base, bodyA, bodyB);
	parallelDef.hertz = 2.0f;
	parallelDef.dampingRatio = 0.4f;
	parallelDef.maxTorque = 3.0f;
	b3JointId parallel = b3CreateParallelJoint(world, &parallelDef);

	b3DistanceJointDef distanceDef = b3DefaultDistanceJointDef();
	set_base(&distanceDef.base, bodyA, bodyB);
	distanceDef.length = 2.0f;
	distanceDef.enableSpring = true;
	distanceDef.lowerSpringForce = -4.0f;
	distanceDef.upperSpringForce = 5.0f;
	distanceDef.hertz = 3.0f;
	distanceDef.dampingRatio = 0.6f;
	distanceDef.enableLimit = true;
	distanceDef.minLength = 1.0f;
	distanceDef.maxLength = 3.0f;
	distanceDef.enableMotor = true;
	distanceDef.maxMotorForce = 4.0f;
	distanceDef.motorSpeed = 0.2f;
	b3JointId distance = b3CreateDistanceJoint(world, &distanceDef);

	b3FilterJointDef filterDef = b3DefaultFilterJointDef();
	set_base(&filterDef.base, bodyA, bodyB);
	b3JointId filter = b3CreateFilterJoint(world, &filterDef);

	b3MotorJointDef motorDef = b3DefaultMotorJointDef();
	set_base(&motorDef.base, bodyA, bodyB);
	motorDef.linearVelocity = (b3Vec3){1.0f, -2.0f, 3.0f};
	motorDef.maxVelocityForce = 6.0f;
	motorDef.angularVelocity = (b3Vec3){-0.25f, 0.5f, -0.75f};
	motorDef.maxVelocityTorque = 7.0f;
	motorDef.linearHertz = 3.5f;
	motorDef.linearDampingRatio = 0.3f;
	motorDef.maxSpringForce = 8.0f;
	motorDef.angularHertz = 4.5f;
	motorDef.angularDampingRatio = 0.4f;
	motorDef.maxSpringTorque = 9.0f;
	b3JointId motor = b3CreateMotorJoint(world, &motorDef);

	b3PrismaticJointDef prismaticDef = b3DefaultPrismaticJointDef();
	set_base(&prismaticDef.base, bodyA, bodyB);
	prismaticDef.enableSpring = true;
	prismaticDef.hertz = 2.5f;
	prismaticDef.dampingRatio = 0.35f;
	prismaticDef.targetTranslation = 0.4f;
	prismaticDef.enableLimit = true;
	prismaticDef.lowerTranslation = -1.0f;
	prismaticDef.upperTranslation = 2.0f;
	prismaticDef.enableMotor = true;
	prismaticDef.maxMotorForce = 10.0f;
	prismaticDef.motorSpeed = -0.6f;
	b3JointId prismatic = b3CreatePrismaticJoint(world, &prismaticDef);

	b3RevoluteJointDef revoluteDef = b3DefaultRevoluteJointDef();
	set_base(&revoluteDef.base, bodyA, bodyB);
	revoluteDef.targetAngle = 0.1f;
	revoluteDef.enableSpring = true;
	revoluteDef.hertz = 3.25f;
	revoluteDef.dampingRatio = 0.55f;
	revoluteDef.enableLimit = true;
	revoluteDef.lowerAngle = -0.5f;
	revoluteDef.upperAngle = 0.75f;
	revoluteDef.enableMotor = true;
	revoluteDef.maxMotorTorque = 11.0f;
	revoluteDef.motorSpeed = 0.8f;
	b3JointId revolute = b3CreateRevoluteJoint(world, &revoluteDef);

	b3SphericalJointDef sphericalDef = b3DefaultSphericalJointDef();
	set_base(&sphericalDef.base, bodyA, bodyB);
	sphericalDef.enableSpring = true;
	sphericalDef.hertz = 2.75f;
	sphericalDef.dampingRatio = 0.65f;
	sphericalDef.targetRotation = b3Quat_identity;
	sphericalDef.enableConeLimit = true;
	sphericalDef.coneAngle = 0.5f;
	sphericalDef.enableTwistLimit = true;
	sphericalDef.lowerTwistAngle = -0.4f;
	sphericalDef.upperTwistAngle = 0.6f;
	sphericalDef.enableMotor = true;
	sphericalDef.maxMotorTorque = 14.0f;
	sphericalDef.motorVelocity = (b3Vec3){0.2f, -0.3f, 0.4f};
	b3JointId spherical = b3CreateSphericalJoint(world, &sphericalDef);

	b3WeldJointDef weldDef = b3DefaultWeldJointDef();
	set_base(&weldDef.base, bodyA, bodyB);
	weldDef.linearHertz = 1.5f;
	weldDef.angularHertz = 2.5f;
	weldDef.linearDampingRatio = 0.2f;
	weldDef.angularDampingRatio = 0.3f;
	b3JointId weld = b3CreateWeldJoint(world, &weldDef);

	b3WheelJointDef wheelDef = b3DefaultWheelJointDef();
	set_base(&wheelDef.base, bodyA, bodyB);
	wheelDef.enableSuspensionSpring = true;
	wheelDef.suspensionHertz = 4.25f;
	wheelDef.suspensionDampingRatio = 0.7f;
	wheelDef.enableSuspensionLimit = true;
	wheelDef.lowerSuspensionLimit = -1.0f;
	wheelDef.upperSuspensionLimit = 2.0f;
	wheelDef.enableSpinMotor = true;
	wheelDef.maxSpinTorque = 15.0f;
	wheelDef.spinSpeed = 1.2f;
	wheelDef.enableSteering = true;
	wheelDef.steeringHertz = 3.75f;
	wheelDef.steeringDampingRatio = 0.5f;
	wheelDef.targetSteeringAngle = 0.25f;
	wheelDef.maxSteeringTorque = 16.0f;
	wheelDef.enableSteeringLimit = true;
	wheelDef.lowerSteeringLimit = -0.5f;
	wheelDef.upperSteeringLimit = 0.5f;
	b3JointId wheel = b3CreateWheelJoint(world, &wheelDef);

	b3Joint_SetLocalFrameA(distance, (b3Transform){{0.7f, -0.8f, 0.9f}, b3Quat_identity});
	b3Joint_SetLocalFrameB(distance, (b3Transform){{-1.0f, 1.1f, -1.2f}, b3Quat_identity});
	b3Joint_SetCollideConnected(distance, true);
	b3Joint_WakeBodies(distance);
	b3Joint_SetConstraintTuning(distance, 7.0f, 0.35f);
	b3Joint_SetForceThreshold(distance, 8.0f);
	b3Joint_SetTorqueThreshold(distance, 9.0f);
	b3ParallelJoint_SetSpringHertz(parallel, 5.0f);
	b3ParallelJoint_SetSpringDampingRatio(parallel, 0.25f);
	b3ParallelJoint_SetMaxTorque(parallel, 17.0f);
	b3DistanceJoint_SetLength(distance, 2.5f);
	b3DistanceJoint_EnableSpring(distance, false);
	b3DistanceJoint_SetSpringForceRange(distance, -6.0f, 7.0f);
	b3DistanceJoint_SetSpringHertz(distance, 6.5f);
	b3DistanceJoint_SetSpringDampingRatio(distance, 0.75f);
	b3DistanceJoint_EnableLimit(distance, false);
	b3DistanceJoint_SetLengthRange(distance, 1.25f, 4.25f);
	b3DistanceJoint_EnableMotor(distance, false);
	b3DistanceJoint_SetMotorSpeed(distance, -1.5f);
	b3DistanceJoint_SetMaxMotorForce(distance, 18.0f);
	b3MotorJoint_SetLinearVelocity(motor, (b3Vec3){2.0f, -3.0f, 4.0f});
	b3MotorJoint_SetAngularVelocity(motor, (b3Vec3){0.3f, -0.4f, 0.5f});
	b3MotorJoint_SetMaxVelocityForce(motor, 19.0f);
	b3MotorJoint_SetMaxVelocityTorque(motor, 20.0f);
	b3MotorJoint_SetLinearHertz(motor, 5.5f);
	b3MotorJoint_SetLinearDampingRatio(motor, 0.15f);
	b3MotorJoint_SetAngularHertz(motor, 6.5f);
	b3MotorJoint_SetAngularDampingRatio(motor, 0.25f);
	b3MotorJoint_SetMaxSpringForce(motor, 21.0f);
	b3MotorJoint_SetMaxSpringTorque(motor, 22.0f);
	b3PrismaticJoint_EnableSpring(prismatic, false);
	b3PrismaticJoint_SetSpringHertz(prismatic, 5.25f);
	b3PrismaticJoint_SetSpringDampingRatio(prismatic, 0.45f);
	b3PrismaticJoint_SetTargetTranslation(prismatic, 0.75f);
	b3PrismaticJoint_EnableLimit(prismatic, false);
	b3PrismaticJoint_SetLimits(prismatic, -2.0f, 3.0f);
	b3PrismaticJoint_EnableMotor(prismatic, false);
	b3PrismaticJoint_SetMotorSpeed(prismatic, 1.75f);
	b3PrismaticJoint_SetMaxMotorForce(prismatic, 23.0f);
	b3RevoluteJoint_EnableSpring(revolute, false);
	b3RevoluteJoint_SetSpringHertz(revolute, 4.75f);
	b3RevoluteJoint_SetSpringDampingRatio(revolute, 0.5f);
	b3RevoluteJoint_SetTargetAngle(revolute, -0.2f);
	b3RevoluteJoint_EnableLimit(revolute, false);
	b3RevoluteJoint_SetLimits(revolute, -0.75f, 0.9f);
	b3RevoluteJoint_EnableMotor(revolute, false);
	b3RevoluteJoint_SetMotorSpeed(revolute, -1.25f);
	b3RevoluteJoint_SetMaxMotorTorque(revolute, 24.0f);
	b3SphericalJoint_EnableConeLimit(spherical, false);
	b3SphericalJoint_SetConeLimit(spherical, 0.65f);
	b3SphericalJoint_EnableTwistLimit(spherical, false);
	b3SphericalJoint_SetTwistLimits(spherical, -0.6f, 0.7f);
	b3SphericalJoint_EnableSpring(spherical, false);
	b3SphericalJoint_SetSpringHertz(spherical, 5.75f);
	b3SphericalJoint_SetSpringDampingRatio(spherical, 0.55f);
	b3SphericalJoint_SetTargetRotation(spherical, b3Quat_identity);
	b3SphericalJoint_EnableMotor(spherical, false);
	b3SphericalJoint_SetMotorVelocity(spherical, (b3Vec3){-0.2f, 0.4f, -0.6f});
	b3SphericalJoint_SetMaxMotorTorque(spherical, 25.0f);
	b3WeldJoint_SetLinearHertz(weld, 6.0f);
	b3WeldJoint_SetLinearDampingRatio(weld, 0.6f);
	b3WeldJoint_SetAngularHertz(weld, 7.0f);
	b3WeldJoint_SetAngularDampingRatio(weld, 0.7f);
	b3WheelJoint_EnableSuspension(wheel, false);
	b3WheelJoint_SetSuspensionHertz(wheel, 5.5f);
	b3WheelJoint_SetSuspensionDampingRatio(wheel, 0.65f);
	b3WheelJoint_EnableSuspensionLimit(wheel, false);
	b3WheelJoint_SetSuspensionLimits(wheel, -2.5f, 3.5f);
	b3WheelJoint_EnableSpinMotor(wheel, false);
	b3WheelJoint_SetSpinMotorSpeed(wheel, -2.0f);
	b3WheelJoint_SetMaxSpinTorque(wheel, 26.0f);
	b3WheelJoint_EnableSteering(wheel, false);
	b3WheelJoint_SetSteeringHertz(wheel, 4.5f);
	b3WheelJoint_SetSteeringDampingRatio(wheel, 0.35f);
	b3WheelJoint_SetMaxSteeringTorque(wheel, 27.0f);
	b3WheelJoint_EnableSteeringLimit(wheel, false);
	b3WheelJoint_SetSteeringLimits(wheel, -0.7f, 0.8f);
	b3WheelJoint_SetTargetSteeringAngle(wheel, -0.3f);
	b3DestroyJoint(filter, true);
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
	b3BodyId bodyA = b3CreateBody(world, &bodyDef);
	bodyDef.position = (b3Vec3){2.0f, 0.5f, -1.0f};
	b3BodyId bodyB = b3CreateBody(world, &bodyDef);
	b3Recording* recording = b3CreateRecording(64);
	b3World_StartRecording(world, recording);
	exercise_joints(world, bodyA, bodyB);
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
