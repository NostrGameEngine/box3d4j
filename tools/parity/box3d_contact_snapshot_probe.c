#include <box3d/box3d.h>

#include "contact.h"
#include "constraint_graph.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "recording.h"
#include "sensor.h"
#include "solver_set.h"
#include "world_snapshot.h"

#include <stdio.h>
#include <stddef.h>
#include <string.h>

static void print_contact_state(b3World* world)
{
	printf("contacts %d\n", world->contacts.count);
	if (world->contacts.count == 0)
	{
		return;
	}

	b3Contact* contact = world->contacts.data;
	printf("contact %d %d %d %08x %d %d %d island %d %d\n", contact->setIndex, contact->colorIndex,
		   contact->localIndex, contact->flags, contact->manifoldCount, contact->shapeIdA, contact->shapeIdB,
		   contact->islandId, contact->islandIndex);
	if (contact->manifoldCount > 0)
	{
		b3Manifold* manifold = contact->manifolds;
		printf("manifold %d n %.9g %.9g %.9g twist %.9g friction %.9g %.9g %.9g rolling %.9g %.9g %.9g\n",
			   manifold->pointCount, manifold->normal.x, manifold->normal.y, manifold->normal.z,
			   manifold->twistImpulse, manifold->frictionImpulse.x, manifold->frictionImpulse.y,
			   manifold->frictionImpulse.z, manifold->rollingImpulse.x, manifold->rollingImpulse.y,
			   manifold->rollingImpulse.z);
		for (int i = 0; i < manifold->pointCount; ++i)
		{
			b3ManifoldPoint* point = manifold->points + i;
			printf("point %d a %.9g %.9g %.9g b %.9g %.9g %.9g sep %.9g base %.9g ni %.9g total %.9g nv %.9g feature %u tri %d persisted %d\n",
				   i, point->anchorA.x, point->anchorA.y, point->anchorA.z, point->anchorB.x, point->anchorB.y,
				   point->anchorB.z, point->separation, point->baseSeparation, point->normalImpulse,
				   point->totalNormalImpulse, point->normalVelocity, point->featureId, point->triangleIndex,
				   point->persisted ? 1 : 0);
		}
	}

	for (int i = 0; i < B3_GRAPH_COLOR_COUNT; ++i)
	{
		b3GraphColor* color = world->constraintGraph.colors + i;
		if (color->convexContacts.count || color->contacts.count)
		{
			printf("color %d bodies %d convex %d contacts %d\n", i, color->bodySet.blockCount,
				   color->convexContacts.count, color->contacts.count);
		}
	}
	for (int i = 0; i < world->islands.count; ++i)
	{
		b3Island* island = world->islands.data + i;
		printf("island %d set %d local %d bodies %d contacts %d joints %d\n", i, island->setIndex,
			   island->localIndex, island->bodies.count, island->contacts.count, island->joints.count);
	}
}

static void print_sensor_state(b3World* world)
{
	for (int i = 0; i < world->sensors.count; ++i)
	{
		b3Sensor* sensor = world->sensors.data + i;
		printf("sensor %d shape %d hits %d overlaps1 %d overlaps2 %d\n", i, sensor->shapeId, sensor->hits.count,
			   sensor->overlaps1.count, sensor->overlaps2.count);
		for (int j = 0; j < sensor->hits.count; ++j)
		{
			printf("hit %d %u\n", sensor->hits.data[j].shapeId, sensor->hits.data[j].generation);
		}
		for (int j = 0; j < sensor->overlaps1.count; ++j)
		{
			printf("overlap1 %d %u\n", sensor->overlaps1.data[j].shapeId, sensor->overlaps1.data[j].generation);
		}
		for (int j = 0; j < sensor->overlaps2.count; ++j)
		{
			printf("overlap2 %d %u\n", sensor->overlaps2.data[j].shapeId, sensor->overlaps2.data[j].generation);
		}
	}
}

static void print_joint_state(b3World* world)
{
	printf("layout joint %zu sim %zu distance %zu\n", sizeof(b3Joint), sizeof(b3JointSim), sizeof(b3DistanceJoint));
	printf("joint offsets user %zu set %zu color %zu local %zu edges %zu id %zu island %zu islandIndex %zu draw %zu type %zu generation %zu collide %zu\n",
		   offsetof(b3Joint, userData), offsetof(b3Joint, setIndex), offsetof(b3Joint, colorIndex),
		   offsetof(b3Joint, localIndex), offsetof(b3Joint, edges), offsetof(b3Joint, jointId),
		   offsetof(b3Joint, islandId), offsetof(b3Joint, islandIndex), offsetof(b3Joint, drawScale),
		   offsetof(b3Joint, type), offsetof(b3Joint, generation), offsetof(b3Joint, collideConnected));
	printf("sim offsets id %zu bodyA %zu bodyB %zu type %zu frameA %zu frameB %zu invMassA %zu invMassB %zu invIA %zu invIB %zu hertz %zu damping %zu softness %zu force %zu torque %zu fixed %zu union %zu\n",
		   offsetof(b3JointSim, jointId), offsetof(b3JointSim, bodyIdA), offsetof(b3JointSim, bodyIdB),
		   offsetof(b3JointSim, type), offsetof(b3JointSim, localFrameA), offsetof(b3JointSim, localFrameB),
		   offsetof(b3JointSim, invMassA), offsetof(b3JointSim, invMassB), offsetof(b3JointSim, invIA),
		   offsetof(b3JointSim, invIB), offsetof(b3JointSim, constraintHertz),
		   offsetof(b3JointSim, constraintDampingRatio), offsetof(b3JointSim, constraintSoftness),
		   offsetof(b3JointSim, forceThreshold), offsetof(b3JointSim, torqueThreshold),
		   offsetof(b3JointSim, fixedRotation), offsetof(b3JointSim, distanceJoint));
	printf("distance offsets length %zu hertz %zu damping %zu lowerForce %zu upperForce %zu min %zu max %zu maxMotor %zu speed %zu impulse %zu lowerImpulse %zu upperImpulse %zu motorImpulse %zu indexA %zu indexB %zu anchorA %zu anchorB %zu delta %zu softness %zu axial %zu spring %zu limit %zu motor %zu\n",
		   offsetof(b3DistanceJoint, length), offsetof(b3DistanceJoint, hertz), offsetof(b3DistanceJoint, dampingRatio),
		   offsetof(b3DistanceJoint, lowerSpringForce), offsetof(b3DistanceJoint, upperSpringForce),
		   offsetof(b3DistanceJoint, minLength), offsetof(b3DistanceJoint, maxLength),
		   offsetof(b3DistanceJoint, maxMotorForce), offsetof(b3DistanceJoint, motorSpeed),
		   offsetof(b3DistanceJoint, impulse), offsetof(b3DistanceJoint, lowerImpulse),
		   offsetof(b3DistanceJoint, upperImpulse), offsetof(b3DistanceJoint, motorImpulse),
		   offsetof(b3DistanceJoint, indexA), offsetof(b3DistanceJoint, indexB),
		   offsetof(b3DistanceJoint, anchorA), offsetof(b3DistanceJoint, anchorB),
		   offsetof(b3DistanceJoint, deltaCenter), offsetof(b3DistanceJoint, distanceSoftness),
		   offsetof(b3DistanceJoint, axialMass), offsetof(b3DistanceJoint, enableSpring),
		   offsetof(b3DistanceJoint, enableLimit), offsetof(b3DistanceJoint, enableMotor));
	printf("joints %d\n", world->joints.count);
	if (world->joints.count > 0)
	{
		b3Joint* joint = world->joints.data;
		printf("joint %d %d %d island %d %d type %d generation %u collide %d\n", joint->setIndex,
			   joint->colorIndex, joint->localIndex, joint->islandId, joint->islandIndex, joint->type,
			   joint->generation, joint->collideConnected ? 1 : 0);
		b3JointSim* sim = world->constraintGraph.colors[joint->colorIndex].jointSims.data + joint->localIndex;
		printf("jointSim %d bodies %d %d type %d length %.9g hertz %.9g damping %.9g min %.9g max %.9g\n",
			   sim->jointId, sim->bodyIdA, sim->bodyIdB, sim->type, sim->distanceJoint.length,
			   sim->distanceJoint.hertz, sim->distanceJoint.dampingRatio, sim->distanceJoint.minLength,
			   sim->distanceJoint.maxLength);
	}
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

	bool touching = argc == 3 && strcmp(argv[1], "touching") == 0;
	bool sensorMode = argc == 3 && strcmp(argv[1], "sensor") == 0;
	bool sensorPersistMode = argc == 3 && strcmp(argv[1], "sensor-persist") == 0;
	bool sensorEndMode = argc == 3 && strcmp(argv[1], "sensor-end") == 0;
	bool jointMode = argc == 3 && strcmp(argv[1], "joint") == 0;
	bool jointCustomMode = argc == 3 && strcmp(argv[1], "joint-custom") == 0;
	bool jointSleepMode = argc == 3 && strcmp(argv[1], "joint-sleep") == 0;
	bool jointDisabledMode = argc == 3 && strcmp(argv[1], "joint-disabled") == 0;
	bool jointStepMode = argc == 3 && strcmp(argv[1], "joint-step") == 0;
	bool jointMotionMode = argc == 3 && strcmp(argv[1], "joint-motion") == 0;
	bool jointMultiMode = argc == 3 && strcmp(argv[1], "joint-multi") == 0;
	bool jointFilterMode = argc == 3 && strcmp(argv[1], "joint-filter") == 0;
	bool jointMotorMode = argc == 3 && strcmp(argv[1], "joint-motor") == 0;
	bool jointMotorStepMode = argc == 3 && strcmp(argv[1], "joint-motor-step") == 0;
	bool jointParallelMode = argc == 3 && strcmp(argv[1], "joint-parallel") == 0;
	bool jointParallelStepMode = argc == 3 && strcmp(argv[1], "joint-parallel-step") == 0;
	bool jointWeldMode = argc == 3 && strcmp(argv[1], "joint-weld") == 0;
	bool jointWeldStepMode = argc == 3 && strcmp(argv[1], "joint-weld-step") == 0;
	bool jointSphericalMode = argc == 3 && strcmp(argv[1], "joint-spherical") == 0;
	bool jointSphericalStepMode = argc == 3 && strcmp(argv[1], "joint-spherical-step") == 0;
	bool jointRevoluteMode = argc == 3 && strcmp(argv[1], "joint-revolute") == 0;
	bool jointRevoluteStepMode = argc == 3 && strcmp(argv[1], "joint-revolute-step") == 0;
	bool jointPrismaticMode = argc == 3 && strcmp(argv[1], "joint-prismatic") == 0;
	bool jointPrismaticStepMode = argc == 3 && strcmp(argv[1], "joint-prismatic-step") == 0;
	bool jointWheelMode = argc == 3 && strcmp(argv[1], "joint-wheel") == 0;
	bool jointWheelStepMode = argc == 3 && strcmp(argv[1], "joint-wheel-step") == 0;
	bool jointWheelDynamicStepMode = argc == 3 && strcmp(argv[1], "joint-wheel-dynamic-step") == 0;
	bool jointColorsMode = argc == 3 && strcmp(argv[1], "joint-colors") == 0;
	bool jointContactMode = argc == 3 && strcmp(argv[1], "joint-contact") == 0;
	bool jointContactInterleavedMode = argc == 3 && strcmp(argv[1], "joint-contact-interleaved") == 0;
	bool jointContactStepMode = argc == 3 && strcmp(argv[1], "joint-contact-step") == 0;
	if (argc != 2 && !touching && !sensorMode && !sensorPersistMode && !sensorEndMode && !jointMode && !jointCustomMode && !jointSleepMode && !jointDisabledMode && !jointStepMode && !jointMotionMode && !jointMultiMode && !jointFilterMode && !jointMotorMode && !jointMotorStepMode && !jointParallelMode && !jointParallelStepMode && !jointWeldMode && !jointWeldStepMode && !jointSphericalMode && !jointSphericalStepMode && !jointRevoluteMode && !jointRevoluteStepMode && !jointPrismaticMode && !jointPrismaticStepMode && !jointWheelMode && !jointWheelStepMode && !jointWheelDynamicStepMode && !jointColorsMode && !jointContactMode && !jointContactInterleavedMode && !jointContactStepMode)
	{
		return 1;
	}
	const char* path = touching || sensorMode || sensorPersistMode || sensorEndMode || jointMode || jointCustomMode || jointSleepMode || jointDisabledMode || jointStepMode || jointMotionMode || jointMultiMode || jointFilterMode || jointMotorMode || jointMotorStepMode || jointParallelMode || jointParallelStepMode || jointWeldMode || jointWeldStepMode || jointSphericalMode || jointSphericalStepMode || jointRevoluteMode || jointRevoluteStepMode || jointPrismaticMode || jointPrismaticStepMode || jointWheelMode || jointWheelStepMode || jointWheelDynamicStepMode || jointColorsMode || jointContactMode || jointContactInterleavedMode || jointContactStepMode ? argv[2] : argv[1];

	b3WorldDef worldDef = b3DefaultWorldDef();
	if (jointStepMode || jointMotionMode || jointMultiMode || jointMotorStepMode || jointParallelStepMode || jointWeldStepMode || jointSphericalStepMode || jointRevoluteStepMode || jointPrismaticStepMode || jointWheelStepMode || jointWheelDynamicStepMode || jointContactStepMode)
	{
		worldDef.gravity = (b3Vec3){0, 0, 0};
	}
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyDef staticDef = b3DefaultBodyDef();
	if (jointWheelDynamicStepMode || jointColorsMode || jointContactMode || jointContactInterleavedMode || jointContactStepMode)
	{
		staticDef.type = b3_dynamicBody;
		staticDef.position = (b3Vec3){jointColorsMode ? -1.5f : jointContactMode || jointContactInterleavedMode || jointContactStepMode ? -1.0f : -0.8f, 0, 0};
	}
	b3BodyId staticBody = b3CreateBody(worldId, &staticDef);
	b3BodyDef dynamicDef = b3DefaultBodyDef();
	dynamicDef.type = b3_dynamicBody;
	dynamicDef.position = (b3Vec3){jointColorsMode ? -0.5f : jointContactMode || jointContactInterleavedMode || jointContactStepMode ? 0.0f : jointMotionMode || jointMultiMode || jointMotorStepMode || jointParallelStepMode || jointWeldStepMode || jointSphericalStepMode || jointRevoluteStepMode || jointPrismaticStepMode || jointWheelStepMode || jointWheelDynamicStepMode ? 1.2f : jointMode || jointStepMode ? 1.0f : jointCustomMode || jointSleepMode || jointDisabledMode ? 2.4f : touching || sensorMode || sensorPersistMode || sensorEndMode ? 1.5f : 2.1f, 0, 0};
	b3BodyId dynamicBody = b3CreateBody(worldId, &dynamicDef);
	if (jointMode || jointCustomMode || jointSleepMode || jointDisabledMode || jointStepMode || jointMotionMode || jointMultiMode || jointFilterMode || jointMotorMode || jointMotorStepMode || jointParallelMode || jointParallelStepMode || jointWeldMode || jointWeldStepMode || jointSphericalMode || jointSphericalStepMode || jointRevoluteMode || jointRevoluteStepMode || jointPrismaticMode || jointPrismaticStepMode || jointWheelMode || jointWheelStepMode || jointWheelDynamicStepMode || jointColorsMode || jointContactMode || jointContactInterleavedMode || jointContactStepMode)
	{
		if (jointContactStepMode)
		{
			b3BodyDef contactDef = b3DefaultBodyDef();
			contactDef.type = b3_dynamicBody;
			contactDef.position = (b3Vec3){0.4f, 0, 0};
			b3BodyId contactBody = b3CreateBody(worldId, &contactDef);
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3Sphere sphere = {{0, 0, 0}, 0.25f};
			b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			b3CreateSphereShape(contactBody, &shapeDef, &sphere);
			b3World_Step(worldId, 0, 1);
			b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.length = 1.0f;
			b3CreateDistanceJoint(worldId, &jointDef);
			b3World_Step(worldId, 1.0f / 60.0f, 1);
		}
		else if (jointContactInterleavedMode)
		{
			b3BodyDef contactDef = b3DefaultBodyDef();
			contactDef.type = b3_dynamicBody;
			contactDef.position = (b3Vec3){0.4f, 0, 0};
			b3BodyId contactBody = b3CreateBody(worldId, &contactDef);
			b3BodyDef secondDef = b3DefaultBodyDef();
			secondDef.type = b3_dynamicBody;
			secondDef.position = (b3Vec3){2.0f, 0, 0};
			b3BodyId secondBody = b3CreateBody(worldId, &secondDef);
			b3BodyDef thirdDef = b3DefaultBodyDef();
			thirdDef.type = b3_dynamicBody;
			thirdDef.position = (b3Vec3){2.4f, 0, 0};
			b3BodyId thirdBody = b3CreateBody(worldId, &thirdDef);
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3Sphere sphere = {{0, 0, 0}, 0.25f};
			b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			b3CreateSphereShape(contactBody, &shapeDef, &sphere);
			b3World_Step(worldId, 0, 1);
			b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.length = 1.0f;
			b3CreateDistanceJoint(worldId, &jointDef);
			b3CreateSphereShape(secondBody, &shapeDef, &sphere);
			b3CreateSphereShape(thirdBody, &shapeDef, &sphere);
			b3World_Step(worldId, 0, 1);
		}
		else if (jointContactMode)
		{
			b3BodyDef contactDef = b3DefaultBodyDef();
			contactDef.type = b3_dynamicBody;
			contactDef.position = (b3Vec3){0.4f, 0, 0};
			b3BodyId contactBody = b3CreateBody(worldId, &contactDef);
			b3ShapeDef shapeDef = b3DefaultShapeDef();
			b3Sphere sphere = {{0, 0, 0}, 0.25f};
			b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			b3CreateSphereShape(contactBody, &shapeDef, &sphere);
			b3World_Step(worldId, 0, 1);
			b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.length = 1.0f;
			b3CreateDistanceJoint(worldId, &jointDef);
		}
		else if (jointColorsMode)
		{
			b3BodyDef thirdDef = b3DefaultBodyDef();
			thirdDef.type = b3_dynamicBody;
			thirdDef.position = (b3Vec3){0.5f, 0, 0};
			b3BodyId thirdBody = b3CreateBody(worldId, &thirdDef);
			b3BodyDef fourthDef = b3DefaultBodyDef();
			fourthDef.type = b3_dynamicBody;
			fourthDef.position = (b3Vec3){1.5f, 0, 0};
			b3BodyId fourthBody = b3CreateBody(worldId, &fourthDef);
			b3BodyDef fixedDef = b3DefaultBodyDef();
			fixedDef.position = (b3Vec3){3.0f, 0, 0};
			b3BodyId fixedBody = b3CreateBody(worldId, &fixedDef);
			b3DistanceJointDef first = b3DefaultDistanceJointDef();
			first.base.bodyIdA = staticBody;
			first.base.bodyIdB = dynamicBody;
			b3CreateDistanceJoint(worldId, &first);
			b3DistanceJointDef second = b3DefaultDistanceJointDef();
			second.base.bodyIdA = thirdBody;
			second.base.bodyIdB = fourthBody;
			b3CreateDistanceJoint(worldId, &second);
			b3DistanceJointDef third = b3DefaultDistanceJointDef();
			third.base.bodyIdA = dynamicBody;
			third.base.bodyIdB = thirdBody;
			b3CreateDistanceJoint(worldId, &third);
			b3DistanceJointDef fourth = b3DefaultDistanceJointDef();
			fourth.base.bodyIdA = dynamicBody;
			fourth.base.bodyIdB = fixedBody;
			b3CreateDistanceJoint(worldId, &fourth);
			b3DistanceJointDef fifth = b3DefaultDistanceJointDef();
			fifth.base.bodyIdA = dynamicBody;
			fifth.base.bodyIdB = fixedBody;
			b3CreateDistanceJoint(worldId, &fifth);
		}
		else if (jointFilterMode)
		{
			b3FilterJointDef jointDef = b3DefaultFilterJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			b3CreateFilterJoint(worldId, &jointDef);
		}
		else if (jointMotorMode || jointMotorStepMode)
		{
			if (jointMotorStepMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3MotorJointDef jointDef = b3DefaultMotorJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
			jointDef.linearVelocity = (b3Vec3){1.25f, -2.5f, 0.75f};
			jointDef.maxVelocityForce = 11.5f;
			jointDef.angularVelocity = (b3Vec3){-0.4f, 0.8f, -1.2f};
			jointDef.maxVelocityTorque = 9.25f;
			jointDef.linearHertz = 3.5f;
			jointDef.linearDampingRatio = 0.45f;
			jointDef.maxSpringForce = 17.75f;
			jointDef.angularHertz = 4.25f;
			jointDef.angularDampingRatio = 0.6f;
			jointDef.maxSpringTorque = 13.5f;
			b3CreateMotorJoint(worldId, &jointDef);
			if (jointMotorStepMode)
			{
				b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
		}
		else if (jointParallelMode || jointParallelStepMode)
		{
			if (jointParallelStepMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3ParallelJointDef jointDef = b3DefaultParallelJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
			jointDef.hertz = 5.25f;
			jointDef.dampingRatio = 0.55f;
			jointDef.maxTorque = 14.5f;
			b3CreateParallelJoint(worldId, &jointDef);
			if (jointParallelStepMode)
			{
				b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
		}
		else if (jointWeldMode || jointWeldStepMode)
		{
			if (jointWeldStepMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3WeldJointDef jointDef = b3DefaultWeldJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
			jointDef.linearHertz = 3.25f;
			jointDef.linearDampingRatio = 0.4f;
			jointDef.angularHertz = 4.75f;
			jointDef.angularDampingRatio = 0.7f;
			b3CreateWeldJoint(worldId, &jointDef);
			if (jointWeldStepMode)
			{
				b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
		}
		else if (jointSphericalMode || jointSphericalStepMode)
		{
			if (jointSphericalStepMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
			jointDef.enableSpring = true;
			jointDef.hertz = 3.25f;
			jointDef.dampingRatio = 0.45f;
			jointDef.targetRotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.1f);
			jointDef.enableMotor = true;
			jointDef.maxMotorTorque = 8.5f;
			jointDef.motorVelocity = (b3Vec3){0.2f, -0.3f, 0.4f};
			jointDef.enableConeLimit = true;
			jointDef.coneAngle = 0.4f;
			jointDef.enableTwistLimit = true;
			jointDef.lowerTwistAngle = -0.2f;
			jointDef.upperTwistAngle = 0.25f;
			b3CreateSphericalJoint(worldId, &jointDef);
			if (jointSphericalStepMode)
			{
				b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
			}
		else if (jointRevoluteMode || jointRevoluteStepMode)
		{
			if (jointRevoluteStepMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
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
			if (jointRevoluteStepMode)
			{
				b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
			}
		else if (jointPrismaticMode || jointPrismaticStepMode)
		{
			if (jointPrismaticStepMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
			jointDef.enableSpring = true;
			jointDef.hertz = 3.5f;
			jointDef.dampingRatio = 0.45f;
			jointDef.targetTranslation = 0.15f;
			jointDef.enableLimit = true;
			jointDef.lowerTranslation = -0.25f;
			jointDef.upperTranslation = 0.35f;
			jointDef.enableMotor = true;
			jointDef.maxMotorForce = 9.5f;
			jointDef.motorSpeed = -0.6f;
			b3CreatePrismaticJoint(worldId, &jointDef);
			if (jointPrismaticStepMode)
			{
				b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
			}
		else if (jointWheelMode || jointWheelStepMode || jointWheelDynamicStepMode)
		{
			if (jointWheelStepMode || jointWheelDynamicStepMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				if (jointWheelDynamicStepMode)
				{
					b3CreateSphereShape(staticBody, &shapeDef, &sphere);
				}
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3WheelJointDef jointDef = b3DefaultWheelJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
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
			if (jointWheelStepMode || jointWheelDynamicStepMode)
			{
				b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
		}
		else
		{
			if (jointSleepMode || jointDisabledMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(staticBody, &shapeDef, &sphere);
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			else if (jointStepMode || jointMotionMode || jointMultiMode)
			{
				b3ShapeDef shapeDef = b3DefaultShapeDef();
				b3Sphere sphere = {{0, 0, 0}, 0.25f};
				b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
			}
			b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
			jointDef.base.bodyIdA = staticBody;
			jointDef.base.bodyIdB = dynamicBody;
			if (jointCustomMode || jointSleepMode || jointDisabledMode)
			{
			jointDef.base.localFrameA = (b3Transform){{0.2f, -0.1f, 0.3f}, b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f)};
			jointDef.base.localFrameB = (b3Transform){{-0.4f, 0.5f, 0.25f}, b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f)};
			jointDef.base.forceThreshold = 7.5f;
			jointDef.base.torqueThreshold = 8.5f;
			jointDef.base.constraintHertz = 12.5f;
			jointDef.base.constraintDampingRatio = 0.65f;
			jointDef.base.drawScale = 1.75f;
			jointDef.base.collideConnected = true;
			jointDef.length = 2.25f;
			jointDef.enableSpring = true;
			jointDef.lowerSpringForce = -3.5f;
			jointDef.upperSpringForce = 4.5f;
			jointDef.hertz = 5.5f;
			jointDef.dampingRatio = 0.45f;
			jointDef.enableLimit = true;
			jointDef.minLength = 0.75f;
			jointDef.maxLength = 3.25f;
			jointDef.enableMotor = true;
			jointDef.maxMotorForce = 8.25f;
			jointDef.motorSpeed = -0.6f;
			}
			else
			{
			jointDef.length = 1.0f;
			if (jointMultiMode)
			{
				jointDef.enableSpring = true;
				jointDef.hertz = 4.0f;
				jointDef.dampingRatio = 0.35f;
				jointDef.lowerSpringForce = -100.0f;
				jointDef.upperSpringForce = 100.0f;
			}
			}
			b3CreateDistanceJoint(worldId, &jointDef);
			if (jointSleepMode)
			{
			b3World_Step(worldId, 0, 1);
			b3Body_SetAwake(dynamicBody, false);
			}
			else if (jointDisabledMode)
			{
			b3Body_Disable(dynamicBody);
			}
			else if (jointStepMode || jointMotionMode)
			{
			b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
			else if (jointMultiMode)
			{
			b3World_Step(worldId, 1.0f / 60.0f, 1);
			b3World_Step(worldId, 1.0f / 60.0f, 1);
			}
		}
	}
	else
	{
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		b3Sphere sphere = {{0, 0, 0}, 1};
		shapeDef.enableSensorEvents = sensorMode || sensorPersistMode || sensorEndMode;
		shapeDef.isSensor = sensorMode || sensorPersistMode || sensorEndMode;
		b3CreateSphereShape(staticBody, &shapeDef, &sphere);
		shapeDef.isSensor = false;
		b3CreateSphereShape(dynamicBody, &shapeDef, &sphere);
		b3World_Step(worldId, 0, 1);
		if (sensorPersistMode)
		{
			b3World_Step(worldId, 0, 1);
		}
		else if (sensorEndMode)
		{
			b3Body_SetTransform(dynamicBody, (b3Pos){4.0f, 0, 0}, b3Quat_identity);
			b3World_Step(worldId, 0, 1);
		}
	}

	b3World* world = b3GetWorldFromId(worldId);
	print_contact_state(world);
	print_sensor_state(world);
	if (jointMode || jointCustomMode || jointStepMode || jointMotionMode || jointMultiMode)
	{
		print_joint_state(world);
	}
	b3Recording* recording = b3CreateRecording(64);
	b3RecBuffer buffer = {0};
	int size = b3SerializeWorld(world, &buffer, recording);
	FILE* file = fopen(path, "wb");
	if (file == NULL)
	{
		return 2;
	}
	fwrite(buffer.data, 1, (size_t)size, file);
	fclose(file);
	printf("snapshot %d\n", size);
	b3RecBufFree(&buffer);
	b3DestroyRecording(recording);
	b3DestroyWorld(worldId);
	return 0;
}
