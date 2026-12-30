// Initial conditions and shape changes from Shapes / Single Buoyancy.
#include "box3d/box3d.h"
#include <stdio.h>
#include <string.h>

static void tiltedSurface(void)
{
    b3WorldDef settings = b3DefaultWorldDef();
    b3WorldId world = b3CreateWorld(&settings);
    b3BodyDef def = b3DefaultBodyDef();
    def.type = b3_dynamicBody;
    if (b3IsDoublePrecision())
    {
        def.position = (b3Pos){10000000.125, -10000000.25, 10000000.375};
    }
    b3BodyId body = b3CreateBody(world, &def);
    b3ShapeDef material = b3DefaultShapeDef();
    b3Sphere sphere = {{0, 0, 0}, 0.75f};
    b3ShapeId shape = b3CreateSphereShape(body, &material, &sphere);
    b3Vec3 normal = {0.6f, 0.8f, 0};
    b3Pos water = b3OffsetPos(def.position, (b3Vec3){4000.125f, -3000, 0});
    b3World_Step(world, 1.0f / 60.0f, 4);
    for (int step = 0; step < 120; ++step)
    {
        b3Shape_ApplyBuoyancy(shape, normal, water, 2, b3Vec3_zero, 1, 1, true);
        b3World_Step(world, 1.0f / 60.0f, 4);
        printf("%a %a\n", b3Body_GetPosition(body).y, b3Body_GetLinearVelocity(body).y);
    }
    b3DestroyWorld(world);
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--tilted") == 0)
    {
        tiltedSurface();
        return 0;
    }

    b3WorldDef settings = b3DefaultWorldDef();
    b3WorldId world = b3CreateWorld(&settings);
    b3BodyDef def = b3DefaultBodyDef();
    def.position = (b3Pos){0, -1, 0};
    def.type = b3_dynamicBody;
    b3ShapeDef material = b3DefaultShapeDef();
    material.density = 1.0f;

    for (int type = 0; type < 3; ++type)
    {
        b3BodyId body = b3CreateBody(world, &def);
        b3BoxHull box = b3MakeBoxHull(0.8f, 0.3f, 0.5f);
        b3Sphere sphere = {{0, 0, 0}, 0.5f};
        b3Capsule capsule = {{-0.5f, 0, 0}, {0.5f, 0, 0}, 0.3f};
        b3ShapeId shape;
        if (type == 0)
        {
            shape = b3CreateHullShape(body, &material, &box.base);
        }
        else if (type == 1)
        {
            shape = b3CreateSphereShape(body, &material, &sphere);
        }
        else
        {
            shape = b3CreateCapsuleShape(body, &material, &capsule);
        }

        for (int step = 0; step < 600; ++step)
        {
            b3Shape_ApplyBuoyancy(shape, b3Vec3_axisY, (b3Pos){0, 0, 0}, 2, b3Vec3_zero, 1, 1, false);
            b3World_Step(world, 1.0f / 60.0f, 4);
            printf("%a %a\n", b3Body_GetPosition(body).y, b3Body_GetLinearVelocity(body).y);
        }
        b3DestroyBody(body);
    }
    b3DestroyWorld(world);
    return 0;
}
