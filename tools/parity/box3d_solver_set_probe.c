#include <box3d/box3d.h>

#include "body.h"
#include "id_pool.h"
#include "joint.h"
#include "physics_world.h"

#include <stdio.h>

static b3BodyId SleepingBody(b3WorldId worldId, float x)
{
	b3BodyDef def = b3DefaultBodyDef();
	def.type = b3_dynamicBody;
	def.position = (b3Vec3){ x, 0.0f, 0.0f };
	def.isAwake = false;
	return b3CreateBody(worldId, &def);
}

static void Print(const char* label, b3WorldId worldId, b3BodyId a, b3BodyId b, b3JointId jointId)
{
	b3World* world = b3GetWorldFromId(worldId);
	b3Body* bodyA = world->bodies.data + a.index1 - 1;
	b3Body* bodyB = world->bodies.data + b.index1 - 1;
	int jointSet = jointId.index1 == 0 ? -1 : world->joints.data[jointId.index1 - 1].setIndex;
	printf("%s %d %d %d %d\n", label, bodyA->setIndex, bodyB->setIndex, jointSet,
		b3GetIdCount(&world->solverSetIdPool));
}

int main(void)
{
	b3WorldDef worldDef = b3DefaultWorldDef();
	worldDef.gravity = (b3Vec3){ 0.0f, 0.0f, 0.0f };
	b3WorldId worldId = b3CreateWorld(&worldDef);
	b3BodyId a = SleepingBody(worldId, 0.0f);
	b3BodyId b = SleepingBody(worldId, 1.0f);
	b3JointId nullJoint = { 0 };
	Print("initial", worldId, a, b, nullJoint);

	b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
	jointDef.base.bodyIdA = a;
	jointDef.base.bodyIdB = b;
	jointDef.length = 1.0f;
	b3JointId jointId = b3CreateDistanceJoint(worldId, &jointDef);
	Print("merged", worldId, a, b, jointId);

	b3Body_SetAwake(a, true);
	Print("awake", worldId, a, b, jointId);

	b3Body_SetAwake(b, false);
	Print("sleep", worldId, a, b, jointId);

	b3DestroyWorld(worldId);
	return 0;
}
