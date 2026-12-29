// Initial conditions and shape changes from Shapes / Single Buoyancy.
#include "box3d/box3d.h"
#include <stdio.h>

int main(void)
{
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
