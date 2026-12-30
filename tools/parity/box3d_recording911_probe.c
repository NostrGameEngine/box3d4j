// Build with Box3D 804557e, 64-bit pointers and validation disabled.
#include "box3d/box3d.h"
#include "body.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void joint(b3WorldId world, int kind, b3BodyId ground, b3BodyId body)
{
    b3JointDef base = b3DefaultMoverJointDef().base;
    base.bodyIdA = ground;
    base.bodyIdB = body;
    switch (kind)
    {
        case 0:
        {
            b3MoverJointDef d = b3DefaultMoverJointDef();
            d.base = base;
            b3JointId id = b3CreateMoverJoint(world, &d);
            b3MoverJoint_SetLinearVelocity(id, (b3Vec3){1, 0, 2});
            b3MoverJoint_SetMaxVelocityForce(id, 12);
            break;
        }
        case 1:
        {
            b3PogoJointDef d = b3DefaultPogoJointDef();
            d.base = base;
            b3JointId id = b3CreatePogoJoint(world, &d);
            b3PogoJoint_SetNormal(id, (b3Vec3){0, 1, 0});
            b3PogoJoint_SetNormal(id, (b3Vec3){0.6f, 0.8f, 0});
            b3PogoJoint_SetRestLength(id, 1.25f);
            b3PogoJoint_SetRestLength(id, 1.25f);
            b3PogoJoint_SetSpringHertz(id, 4);
            b3PogoJoint_SetSpringDampingRatio(id, 0.6f);
            b3PogoJoint_SetMaxTensionForce(id, 15);
            b3PogoJoint_SetMaxCompressionForce(id, 12);
            break;
        }
        case 2:
        {
            b3MotionLockJointDef d = b3DefaultMotionLockJointDef();
            d.base = base;
            b3JointId id = b3CreateMotionLockJoint(world, &d);
            b3MotionLockJoint_EnableLinearLock(id, 0, true);
            b3MotionLockJoint_EnableAngularLock(id, true);
            break;
        }
        case 3:
        {
            b3TireJointDef d = b3DefaultTireJointDef();
            d.base = base;
            b3JointId id = b3CreateTireJoint(world, &d);
            b3TireJoint_SetContact(id, (b3Vec3){0.25f, 0, 0}, (b3Vec3){0, 1, 0});
            b3TireJoint_SetContact(id, (b3Vec3){0.25f, 0, 0}, (b3Vec3){0, 1, 0});
            b3TireJoint_SetBrakeForce(id, 5);
            b3TireJoint_SetBrakeForce(id, 5);
            break;
        }
        case 4:
        {
            b3RevoluteJointDef d = b3DefaultRevoluteJointDef();
            d.base = base;
            d.enableSpring = true;
            d.maxSpringTorque = 3;
            b3JointId id = b3CreateRevoluteJoint(world, &d);
            b3RevoluteJoint_SetMaxSpringTorque(id, 1.5f);
            break;
        }
        case 5:
        {
            b3SphericalJointDef d = b3DefaultSphericalJointDef();
            d.base = base;
            d.enableMotor = true;
            d.motorVelocity = (b3Vec3){1, 2, 3};
            d.maxMotorTorque = 1;
            b3CreateSphericalJoint(world, &d);
            break;
        }
        case 9:
        {
            b3DistanceJointDef d = b3DefaultDistanceJointDef();
            d.base = base;
            b3CreateDistanceJoint(world, &d);
            break;
        }
        case 10:
        {
            b3FilterJointDef d = b3DefaultFilterJointDef();
            d.base = base;
            b3CreateFilterJoint(world, &d);
            break;
        }
        case 11:
        {
            b3MotorJointDef d = b3DefaultMotorJointDef();
            d.base = base;
            b3CreateMotorJoint(world, &d);
            break;
        }
        case 12:
        {
            b3ParallelJointDef d = b3DefaultParallelJointDef();
            d.base = base;
            b3CreateParallelJoint(world, &d);
            break;
        }
        case 13:
        {
            b3PrismaticJointDef d = b3DefaultPrismaticJointDef();
            d.base = base;
            b3CreatePrismaticJoint(world, &d);
            break;
        }
        case 14:
        {
            b3WeldJointDef d = b3DefaultWeldJointDef();
            d.base = base;
            b3CreateWeldJoint(world, &d);
            break;
        }
        case 15:
        {
            b3WheelJointDef d = b3DefaultWheelJointDef();
            d.base = base;
            b3CreateWheelJoint(world, &d);
            break;
        }
    }
}

static unsigned bits(float x)
{
    unsigned result;
    memcpy(&result, &x, sizeof(result));
    return result;
}

static void segment(b3Pos a, b3Pos b, b3HexColor color, void* context)
{
    printf("s %06x %08x %08x %08x %08x %08x %08x\n", color, bits(a.x), bits(a.y), bits(a.z),
           bits(b.x), bits(b.y), bits(b.z));
}

static void point(b3Pos a, float size, b3HexColor color, void* context)
{
    printf("p %06x %08x %08x %08x %08x\n", color, bits(a.x), bits(a.y), bits(a.z), bits(size));
}

static void label(b3Pos a, const char* text, b3HexColor color, void* context)
{
    printf("t %06x %08x %08x %08x %s\n", color, bits(a.x), bits(a.y), bits(a.z), text);
}

int main(int argc, char** argv)
{
    bool drawing = argc == 2 && strcmp(argv[1], "--draw") == 0;
    if (argc > 1 && !drawing)
    {
        b3Recording* rec = b3LoadRecordingFromFile(argv[1]);
        if (rec == NULL)
        {
            return 2;
        }
        int result = b3ValidateReplay(b3Recording_GetData(rec), b3Recording_GetSize(rec), 1) ? 0 : 1;
        b3DestroyRecording(rec);
        return result;
    }
    for (int seed = 0; seed <= (drawing ? 0 : 3); seed++)
    {
        for (int kind = 0; kind < (drawing ? 4 : 17); kind++)
        {
            b3WorldDef wd = b3DefaultWorldDef();
            b3WorldId world = b3CreateWorld(&wd);
            b3Recording* rec = b3CreateRecording(0);
            if (seed == 0)
            {
                b3World_StartRecording(world, rec);
            }
            b3BodyDef bd = b3DefaultBodyDef();
            b3BodyId ground = b3CreateBody(world, &bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            b3MeshData* mesh = NULL;
            b3HeightFieldData* field = NULL;
            b3CompoundData* compound = NULL;
            if (kind == 16)
            {
                mesh = b3CreateGridMesh(3, 3, 1, 1, true);
                b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
                b3CompoundMeshDef child = {mesh, b3Transform_identity, {1, 1, 1}, &material, 1};
                b3CompoundDef def = {0};
                def.meshes = &child;
                def.meshCount = 1;
                compound = b3CreateCompound(&def);
                b3CreateBakedCompoundShape(ground, &sd, compound);
            }
            if (kind == 7)
            {
                mesh = b3CreateGridMesh(3, 3, 1, 1, true);
                b3CreateMeshShape(ground, &sd, mesh, (b3Vec3){1, 1, 1});
            }
            if (kind == 8)
            {
                field = b3CreateGrid(4, 5, (b3Vec3){1, 1, 1}, false);
                b3CreateHeightFieldShape(ground, &sd, field);
            }
            bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position.y = (kind == 7 || kind == 8 || kind == 16) ? 0.499f : 1;
            bd.fixedRotation = kind == 6;
            b3BodyId body = b3CreateBody(world, &bd);
            b3Sphere sphere = {{0}, 0.5f};
            b3ShapeId shape = b3CreateSphereShape(body, &sd, &sphere);
            joint(world, kind, ground, body);
            for (int step = 1; step < seed; ++step)
            {
                b3World_Step(world, 1.0f / 60, 4);
            }
            if (seed != 0)
            {
                b3World_StartRecording(world, rec);
            }
            b3World_Step(world, 1.0f / 60, 4);
            if (kind == 6)
            {
                b3Body_SetFixedRotation(body, false);
                b3Shape_ApplyWind(shape, (b3Vec3){2, 1, 0}, 0.2f, 0.1f, true);
                b3Shape_ApplyBuoyancy(shape, (b3Vec3){0, 1, 0}, (b3Pos){0, 1, 0}, 1,
                                      (b3Vec3){0, 0, 1}, 0.25f, 0.5f, true);
            }
            for (int i = 0; i < 7; ++i)
            {
                b3World_Step(world, 1.0f / 60, 4);
            }
            b3World_StopRecording(world);
            if (drawing)
            {
                b3DebugDraw draw = b3DefaultDebugDraw();
                draw.drawJoints = true;
                draw.drawJointExtras = true;
                draw.jointScale = 1.25f;
                draw.forceScale = 0.02f;
                draw.DrawSegmentFcn = segment;
                draw.DrawPointFcn = point;
                draw.DrawStringFcn = label;
                b3World_Draw(world, &draw, UINT64_MAX);
                b3DestroyRecording(rec);
                b3DestroyWorld(world);
                continue;
            }
            int size = b3Recording_GetSize(rec);
            uint8_t* bytes = malloc(size);
            if (bytes == NULL)
            {
                return 1;
            }
            memcpy(bytes, b3Recording_GetData(rec), size);
            if (seed != 0 && (kind == 7 || kind == 8 || kind == 16))
            {
                // The two body sims precede the first shape in these snapshots. The raw
                // geometry union includes a process address. The registry follows the shape
                // and carries the portable geometry ID and mesh scale used for replay.
                const size_t geometry = 553 + 2 * sizeof(b3BodySim) + 176;
                const void* pointer = mesh != NULL ? (const void*)mesh : (const void*)field;
                if (compound != NULL)
                {
                    pointer = compound;
                }
                if (geometry + 32 > (size_t)size || memcmp(bytes + geometry, &pointer, sizeof(pointer)) != 0)
                {
                    fprintf(stderr, "Unexpected shape layout for %d %d\n", seed, kind);
                    return 1;
                }
                memset(bytes + geometry, 0, 32);
            }
            if (!b3ValidateReplay(bytes, size, 1))
            {
                fprintf(stderr, "Native replay failed for %d %d\n", seed, kind);
                return 1;
            }
            fwrite(&size, sizeof(size), 1, stdout);
            fwrite(bytes, 1, size, stdout);
            free(bytes);
            b3DestroyRecording(rec);
            b3DestroyWorld(world);
            if (compound != NULL)
            {
                b3DestroyCompound(compound);
            }
            if (mesh != NULL)
            {
                b3DestroyMesh(mesh);
            }
            if (field != NULL)
            {
                b3DestroyHeightField(field);
            }
        }
    }
    return ferror(stdout);
}
