// Reference for the additive APIs from erincatto/box3d 804557e.
#include "box3d/box3d.h"
#include <stdio.h>
#include <string.h>

static void value(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    printf(" %08x", bits);
}

static void vector(b3Vec3 v)
{
    value(v.x);
    value(v.y);
    value(v.z);
}

static bool overlap(b3ShapeId id, void* context)
{
    printf(" %d", id.index1);
    return true;
}

static float cast(b3ShapeId id, b3Pos point, b3Vec3 normal, float fraction, uint64_t material,
                  int triangle, int child, void* context)
{
    printf(" %d", id.index1);
    value(fraction);
    vector(normal);
    return fraction;
}

static void queries(void)
{
    b3WorldDef def = b3DefaultWorldDef();
    b3WorldId world = b3CreateWorld(&def);
    b3ShapeDef shape = b3DefaultShapeDef();
    b3Sphere sphere = {{0}, 0.5f};
    for (int i = 0; i < 3; ++i)
    {
        b3BodyDef bd = b3DefaultBodyDef();
        bd.type = i == 0 ? b3_dynamicBody : (i == 1 ? b3_staticBody : b3_kinematicBody);
        bd.position.x = (float)i;
        b3CreateSphereShape(b3CreateBody(world, &bd), &shape, &sphere);
    }
    b3QueryFilter filter = b3DefaultQueryFilter();
    b3AABB box = {{-3,-3,-3},{3,3,3}};
    b3Vec3 point = {0};
    b3ShapeProxy proxy = {&point,1,0.25f};
    b3Pos origin = {-3,0,0};
    b3Vec3 motion = {6,0,0};
    printf("static");
    b3World_OverlapAABB_Static(world,box,filter,overlap,NULL);
    b3World_OverlapShape_Static(world,(b3Pos){1,0,0},&proxy,filter,overlap,NULL);
    b3World_CastRay_Static(world,origin,motion,filter,cast,NULL);
    b3World_CastShape_Static(world,origin,&proxy,motion,filter,cast,NULL);
    puts("");
    b3DestroyWorld(world);
}

static void hit(void)
{
    b3WorldDef def = b3DefaultWorldDef();
    def.hitEventThreshold = 0.1f;
    b3WorldId world = b3CreateWorld(&def);
    b3BodyDef bd = b3DefaultBodyDef();
    b3ShapeDef shape = b3DefaultShapeDef();
    shape.enableHitEvents = true;
    b3Sphere sphere = {{0}, 1};
    b3CreateSphereShape(b3CreateBody(world, &bd), &shape, &sphere);
    bd.type = b3_dynamicBody;
    bd.position.y = 1.99f;
    bd.linearVelocity = (b3Vec3){1,-3,2};
    bd.angularVelocity = (b3Vec3){4,5,6};
    b3CreateSphereShape(b3CreateBody(world, &bd), &shape, &sphere);
    b3World_Step(world,1.0f/60,4);
    b3ContactEvents events = b3World_GetContactEvents(world);
    printf("hit %d", events.hitCount);
    for (int i = 0; i < events.hitCount; ++i)
    {
        const b3ContactHitEvent* event = events.hitEvents+i;
        printf(" %d %d",event->shapeIdA.index1,event->shapeIdB.index1);
        vector(event->linearVelocityA);
        vector(event->angularVelocityA);
        vector(event->linearVelocityB);
        vector(event->angularVelocityB);
        value(event->approachSpeed);
    }
    puts("");
    b3DestroyWorld(world);
}

static void fluid(int kind, int sample)
{
    b3WorldDef def = b3DefaultWorldDef();
    def.gravity = (b3Vec3){0,-10,0};
    b3WorldId world = b3CreateWorld(&def);
    b3BodyDef bd = b3DefaultBodyDef();
    bd.type = b3_dynamicBody;
    bd.linearVelocity = (b3Vec3){0.25f,0.5f,-0.75f};
    bd.angularVelocity = (b3Vec3){0.25f,-0.5f,0.125f};
    b3BodyId body = b3CreateBody(world, &bd);
    b3ShapeDef shape = b3DefaultShapeDef();
    shape.density = 2.0f;
    b3ShapeId id;
    b3BoxHull hull = b3MakeBoxHull(0.5f,0.75f,1);
    if (kind == 0)
    {
        b3Sphere sphere = {{0}, 0.75f};
        id = b3CreateSphereShape(body, &shape, &sphere);
    }
    else if (kind == 1)
    {
        b3Capsule capsule = {{-1,-0.5f,0},{1,0.5f,0},0.5f};
        id = b3CreateCapsuleShape(body, &shape, &capsule);
    }
    else
    {
        id = b3CreateHullShape(body, &shape, &hull.base);
    }
    b3World_Step(world, 1.0f/60, 2);
    if (sample < 9)
    {
        float drag = sample == 6 ? 10000.0f : 0.75f;
        b3Shape_ApplyBuoyancy(id,(b3Vec3){0,1,0},(b3Pos){0,(sample-4)*0.375f,0},
                              1.25f,(b3Vec3){1,-2,3},drag,drag,true);
    }
    else
    {
        b3Shape_ApplyWind(id,(b3Vec3){1,-2,3},sample == 9 ? 0.5f : 100.0f,0.3f,true);
    }
    b3World_Step(world, 1.0f/60, 2);
    printf("fluid %d %d",kind,sample);
    vector(b3Body_GetLinearVelocity(body));
    vector(b3Body_GetAngularVelocity(body));
    puts("");
    b3DestroyWorld(world);
}

static void jointTrace(int kind, int type, int substeps, bool sweep)
{
    b3WorldDef wd = b3DefaultWorldDef();
    wd.gravity = (b3Vec3){0, sweep ? -1.5f : 0, 0};
    b3WorldId world = b3CreateWorld(&wd);
    b3BodyDef bd = b3DefaultBodyDef();
    bd.type = type;
    if (type != b3_staticBody)
    {
        bd.angularVelocity = (b3Vec3){0.25f, 0.5f, -0.75f};
        bd.linearVelocity = (b3Vec3){1, -1, 0.25f};
    }
    b3BodyId ground = b3CreateBody(world, &bd);
    if (sweep)
    {
        b3ShapeDef gd = b3DefaultShapeDef();
        b3Sphere gs = {{0}, 0.375f};
        b3CreateSphereShape(ground, &gd, &gs);
    }
    bd = b3DefaultBodyDef();
    bd.type = b3_dynamicBody;
    bd.position.y = kind == 1 ? 0.6f : 0.0f;
    if (kind >= 4)
    {
        bd.position.x = kind == 4 ? 0.53f : 0.49f;
        bd.linearVelocity = (b3Vec3){-1.0f, 0.5f, 2.0f};
    }
    if (kind == 3)
    {
        bd.angularVelocity = (b3Vec3){1, -3, 5};
        bd.linearVelocity = (b3Vec3){3, 1, 2};
    }
    b3BodyId body = b3CreateBody(world, &bd);
    b3ShapeDef shape = b3DefaultShapeDef();
    b3Sphere sphere = {{0}, 0.5f};
    b3CreateSphereShape(body, &shape, &sphere);
    b3JointDef base = b3DefaultMoverJointDef().base;
    base.bodyIdA = ground;
    base.bodyIdB = body;
    b3JointId joint;
    if (kind == 0)
    {
        b3MoverJointDef def = b3DefaultMoverJointDef();
        def.base = base;
        def.linearVelocity = (b3Vec3){2, 5, -4};
        def.maxForce = 17;
        joint = b3CreateMoverJoint(world, &def);
    }
    else if (kind == 1)
    {
        b3PogoJointDef def = b3DefaultPogoJointDef();
        def.base = base;
        def.base.localFrameB.p.x = 0.25f;
        def.normal = (b3Vec3){0.6f, 0.8f, 0};
        def.restLength = 1;
        def.hertz = 4;
        def.dampingRatio = 0.75f;
        def.maxTensionForce = 30;
        def.maxCompressionForce = 50;
        def.impulse = 0.125f;
        def.velocity = 0.5f;
        joint = b3CreatePogoJoint(world, &def);
    }
    else if (kind == 3)
    {
        b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
        def.base = base;
        def.base.localFrameB.p.x = 0.05f;
        def.lockLinearX = true;
        def.lockLinearY = true;
        def.lockAngularXY = true;
        joint = b3CreateMotionLockJoint(world, &def);
    }
    else if (kind >= 4)
    {
        b3TireJointDef def = b3DefaultTireJointDef();
        def.base = base;
        def.normal = (b3Vec3){1, 0, 0};
        def.halfWidth = 0.1f;
        def.bumpStopHertz = kind == 4 ? 0 : 6;
        def.tireForceHeight = 0.05f;
        def.brakeForce = 50;
        def.maxSuspensionForce = 60;
        joint = b3CreateTireJoint(world, &def);
    }
    else
    {
        b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
        def.base = base;
        def.enableSpring = true;
        def.hertz = 5;
        def.dampingRatio = 0.5f;
        def.targetAngle = 0.75f;
        def.maxSpringTorque = 0.75f;
        joint = b3CreateRevoluteJoint(world, &def);
    }
    for (int step = 0; step < (sweep ? 32 : 8); ++step)
    {
        if (step == 3)
        {
            if (kind == 0)
            {
                b3MoverJoint_SetLinearVelocity(joint, (b3Vec3){-1, 0, 1});
                b3MoverJoint_SetMaxVelocityForce(joint, 4);
            }
            else if (kind == 1)
            {
                b3PogoJoint_SetNormal(joint, (b3Vec3){0, 1, 0});
                b3PogoJoint_SetRestLength(joint, 0.25f);
            }
            else if (kind == 3)
            {
                b3MotionLockJoint_EnableLinearLock(joint, 2, true);
                b3MotionLockJoint_EnableAngularLock(joint, false);
            }
            else if (kind >= 4)
            {
                b3TireJoint_SetContact(joint, (b3Vec3){0.01f, 0, 0}, (b3Vec3){0.8f, 0.6f, 0});
                b3TireJoint_SetBrakeForce(joint, 2);
            }
            else
            {
                b3RevoluteJoint_SetMaxSpringTorque(joint, 0);
            }
        }
        if (step == 5)
        {
            b3World_EnableWarmStarting(world, false);
            if (kind == 3)
            {
                b3MotionLockJoint_EnableLinearLock(joint, 0, false);
                b3MotionLockJoint_EnableLinearLock(joint, 1, false);
            }
        }
        b3World_Step(world, 1.0f / 60, substeps);
        if (sweep)
        {
            printf("%d %d %d %d", type, substeps, kind, step);
        }
        else
        {
            printf("joint %d %d", kind, step);
        }
        vector(b3Body_GetLinearVelocity(body));
        vector(b3Body_GetAngularVelocity(body));
        vector(b3Joint_GetConstraintForce(joint));
        vector(b3Joint_GetConstraintTorque(joint));
        if (kind == 1)
        {
            value(b3PogoJoint_GetImpulse(joint));
            value(b3PogoJoint_GetCurrentSpeed(joint));
            value(b3PogoJoint_GetCurrentLength(joint));
        }
        if (kind >= 4)
        {
            value(b3TireJoint_GetSuspensionLength(joint));
            value(b3TireJoint_GetNormalForce(joint));
            value(b3TireJoint_GetLateralForce(joint));
            value(b3TireJoint_GetRollingForce(joint));
            value(b3TireJoint_GetSuspensionImpulse(joint));
            value(b3TireJoint_GetStopImpulse(joint));
            value(b3TireJoint_GetLateralImpulse(joint));
            value(b3TireJoint_GetRollingImpulse(joint));
            printf(" %d", b3TireJoint_IsSaturated(joint));
        }
        puts("");
    }
    b3DestroyWorld(world);
}

static void meshEdges(b3MeshData* mesh)
{
    const int8_t* angles = b3GetMeshEdgeAngles(mesh);
    const uint8_t* flags = b3GetMeshVertexFlags(mesh);
    printf("mesh");
    if (angles != NULL)
    {
        for (int i = 0; i < 3 * mesh->triangleCount; ++i)
        {
            printf(" %d", angles[i]);
        }
    }
    printf(" vertices");
    if (flags != NULL)
    {
        for (int i = 0; i < mesh->vertexCount; ++i)
        {
            printf(" %d", flags[i]);
        }
    }
    puts("");
    b3DestroyMesh(mesh);
}

int main(int argc, char** argv)
{
    if (argc == 2 && strcmp(argv[1], "--joint-sweep") == 0)
    {
        for (int type = b3_staticBody; type <= b3_dynamicBody; ++type)
        {
            for (int steps = 1; steps <= 8; steps *= 2)
            {
                for (int kind = 0; kind < 6; ++kind)
                {
                    jointTrace(kind, type, steps, true);
                }
            }
        }
        return 0;
    }
    printf("spring");
    for (int i = 0; i <= 16; ++i)
    {
        value(b3SpringDamper(i*0.75f,i/8.0f,-1.25f,2.0f,1.0f/60));
    }
    puts("");
    queries();
    hit();
    for (int kind = 0; kind < 3; ++kind)
    {
        for (int sample = 0; sample < 11; ++sample)
        {
            fluid(kind,sample);
        }
    }
    for (int kind = 0; kind < 6; ++kind)
    {
        jointTrace(kind, b3_staticBody, 4, false);
    }
    meshEdges(b3CreateGridMesh(3, 3, 1, 1, true));
    meshEdges(b3CreateBoxMesh((b3Vec3){0}, (b3Vec3){1, 2, 3}, true));
    meshEdges(b3CreateHollowBoxMesh((b3Vec3){0}, (b3Vec3){1, 2, 3}));
    meshEdges(b3CreateGridMesh(2, 2, 1, 1, false));
    return 0;
}
