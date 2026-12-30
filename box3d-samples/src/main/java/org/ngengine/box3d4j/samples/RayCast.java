package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;

import java.util.Locale;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Headless counterpart of Collision / Ray Curtain's closest-hit path.
 */
public final class RayCast {
    private RayCast() {
    }

    public static Result run(int ignoredSteps) {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef sphereDef = b3DefaultBodyDef();
            sphereDef.position = new b3Pos(0.0f, 1.0f, 0.0f);
            b3BodyId sphereBody = b3CreateBody(world, sphereDef);
            b3CreateSphereShape(sphereBody, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1.0f));

            b3BodyDef boxDef = b3DefaultBodyDef();
            boxDef.position = new b3Pos(3.0f, 1.0f, 0.0f);
            b3BodyId boxBody = b3CreateBody(world, boxDef);
            b3CreateHullShape(boxBody, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);

            b3RayResult hit = b3World_CastRayClosest(world, new b3Pos(-5.0f, 1.0f, 0.0f),
                    new b3Vec3(10.0f, 0.0f, 0.0f), b3DefaultQueryFilter());
            return new Result(hit.hit, hit.fraction, hit.point.copy(), hit.normal.copy(), hit.nodeVisits,
                    hit.leafVisits);
        } finally {
            b3DestroyWorld(world);
        }
    }

    public static void main(String[] args) {
        System.out.println(run(0).toLine());
    }

    public static final class Result {
        public final boolean hit;
        public final float fraction;
        public final b3Pos point;
        public final b3Vec3 normal;
        public final int nodeVisits;
        public final int leafVisits;

        Result(boolean hit, float fraction, b3Pos point, b3Vec3 normal, int nodeVisits, int leafVisits) {
            this.hit = hit;
            this.fraction = fraction;
            this.point = point;
            this.normal = normal;
            this.nodeVisits = nodeVisits;
            this.leafVisits = leafVisits;
        }

        public String toLine() {
            return String.format(Locale.ROOT, "ray-cast %s %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d %d",
                    hit, fraction, point.x, point.y, point.z, normal.x, normal.y, normal.z, nodeVisits,
                    leafVisits);
        }
    }
}
