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

int main(void)
{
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
    return 0;
}
