package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Mesh / Voxel using the pinned collision_mesh_01 OBJ.
 */
public final class VoxelMesh {
    private VoxelMesh() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        b3Pos origin = new b3Pos(5000.0f, 3500.0f, -7000.0f);

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.name = "ground";
        groundDef.position = origin.copy();
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3MeshData mesh = ObjMeshLoader.createMeshData(
                "data/meshes/collision_mesh_01.obj", 0.01f, true,
                true, true, true);
        b3CreateMeshShape(ground, b3DefaultShapeDef(), mesh, b3Vec3_one);

        b3Vec3[] points = {
                new b3Vec3(-3.13548756f, 3.81141949f, 237.289047f),
                new b3Vec3(-16.2333279f, -23.4977913f, 235.486603f),
                new b3Vec3(-13.8834839f, 6.20244455f, 23.7760544f),
                new b3Vec3(14.0794125f, 4.63170528f, 24.9530792f),
                new b3Vec3(3.98322797f, -16.4192238f, 236.704071f),
                new b3Vec3(-23.3520412f, -3.26714420f, 236.071594f),
                new b3Vec3(13.4517860f, -6.94963741f, 24.4085312f),
                new b3Vec3(-5.24953651f, 13.9316301f, 24.5058060f),
                new b3Vec3(-4.65071201f, -24.1484108f, 235.974121f),
                new b3Vec3(-14.5111103f, -5.37889385f, 23.2315063f),
                new b3Vec3(6.33307076f, 13.2810068f, 24.9935150f),
                new b3Vec3(4.81784487f, -14.6788225f, 23.6787796f),
                new b3Vec3(-14.7180958f, 4.46204281f, 236.801331f),
                new b3Vec3(-23.9796677f, -14.8484812f, 235.527039f),
                new b3Vec3(4.61085415f, -4.83788204f, 237.248611f),
                new b3Vec3(-6.76476669f, -14.0281992f, 23.1910706f)
        };
        for (int i = 0; i < points.length; ++i) {
            b3Vec3 point = points[i];
            points[i] = b3MulSV(0.01f, new b3Vec3(point.y, point.z, point.x));
        }
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        if (hull == null) {
            throw new IllegalStateException("upstream voxel hull is invalid");
        }
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "cylinder";
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(5020.27734f, 3506.22559f, -6986.48584f);
        bodyDef.rotation = new b3Quat(
                new b3Vec3(0.664546967f, 0.669287264f, 0.135021493f),
                0.303646326f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = 0.1f;
        b3CreateHullShape(body, shapeDef, hull);
        b3DestroyHull(hull);

        return new SampleScene("voxel-mesh", world, body, null, null,
                java.util.List.of(), true, () -> b3DestroyMesh(mesh));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
