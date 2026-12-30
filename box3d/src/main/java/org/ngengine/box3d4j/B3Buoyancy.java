package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Atan2;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetLengthAndNormalize;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulSM;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3RotateInertia;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sub;

import org.ngengine.box3d4j.B3WorldPort.BodySlot;

/**
 * Submerged volume, center of buoyancy and drag from Box3D acf1467.
 * All clipping and slice integration takes place in the local shape frame.
 */
final class B3Buoyancy {
    private B3Buoyancy() {
    }

    static final class Volume {
        private float volume;
        private b3Vec3 center = new b3Vec3();

        float volume() {
            return volume;
        }

        b3Vec3 center() {
            return center.copy();
        }
    }

    static Volume sphere(b3Sphere sphere, b3Vec3 normal, float offset) {
        float radius = sphere.radius;
        float separation = b3Dot(normal, sphere.center) - offset;
        Volume result = new Volume();
        if (separation >= radius || radius <= 0.0f) {
            return result;
        }
        if (separation <= -radius) {
            result.volume = (4.0f / 3.0f) * B3_PI * radius * radius * radius;
            result.center = sphere.center;
            return result;
        }
        float depth = radius - separation;
        float a = 2.0f * radius - depth;
        float b = 3.0f * radius - depth;
        result.volume = (B3_PI / 3.0f) * depth * depth * b;
        result.center = b3MulSub(sphere.center, 0.75f * a * a / b, normal);
        return result;
    }

    static Volume hull(b3HullData hull, b3Vec3 normal, float offset) {
        float[] depths = new float[hull.vertexCount];
        int deepest = 0;
        float min = Float.MAX_VALUE;
        float max = -Float.MAX_VALUE;
        for (int i = 0; i < depths.length; ++i) {
            float depth = b3Dot(normal, hull.points[i]) - offset;
            depths[i] = depth;
            if (depth < min) {
                min = depth;
                deepest = i;
            }
            max = b3MaxFloat(max, depth);
        }
        Volume result = new Volume();
        if (min >= 0.0f) {
            return result;
        }
        if (max <= 0.0f) {
            result.volume = hull.volume;
            result.center = hull.center;
            return result;
        }

        // A common origin on the water plane gives the cap zero signed volume.
        b3Vec3 origin = b3MulSub(hull.points[deepest], min, normal);
        b3Vec3 moment = new b3Vec3();
        float volume = 0.0f;
        b3Vec3[] clipped = new b3Vec3[2];
        for (int face = 0; face < hull.faceCount; ++face) {
            int first = hull.faces[face].edge;
            int edge = first;
            b3Vec3 fanFirst = null;
            b3Vec3 previous = null;
            int count = 0;
            do {
                int i = hull.edges[edge].origin;
                edge = hull.edges[edge].next;
                int j = hull.edges[edge].origin;
                int size = 0;
                if (depths[i] < 0.0f) {
                    clipped[size++] = b3Sub(hull.points[i], origin);
                }
                if ((depths[i] < 0.0f) != (depths[j] < 0.0f)) {
                    float fraction = depths[i] / (depths[i] - depths[j]);
                    clipped[size++] = b3Lerp(b3Sub(hull.points[i], origin),
                            b3Sub(hull.points[j], origin), fraction);
                }
                for (int k = 0; k < size; ++k) {
                    b3Vec3 point = clipped[k];
                    if (count == 0) {
                        fanFirst = point;
                    } else if (count >= 2) {
                        float tetrahedron = b3Dot(fanFirst, b3Cross(previous, point)) / 6.0f;
                        volume += tetrahedron;
                        moment = b3MulAdd(moment, 0.25f * tetrahedron,
                                b3Add(fanFirst, b3Add(previous, point)));
                    }
                    previous = point;
                    ++count;
                }
            } while (edge != first);
        }
        if (volume > Math.ulp(1.0f) * hull.volume) {
            result.volume = volume;
            result.center = b3MulAdd(origin, 1.0f / volume, moment);
        }
        return result;
    }

    static Volume capsule(b3Capsule capsule, b3Vec3 normal, float offset) {
        float radius = capsule.radius;
        float phi1 = b3Dot(normal, capsule.center1) - offset;
        float phi2 = b3Dot(normal, capsule.center2) - offset;
        Volume result = new Volume();
        if (b3MinFloat(phi1, phi2) >= radius || radius <= 0.0f) {
            return result;
        }
        b3Vec3 center = b3Lerp(capsule.center1, capsule.center2, 0.5f);
        float[] length = new float[1];
        b3Vec3 axis = b3GetLengthAndNormalize(length, b3Sub(capsule.center2, capsule.center1));
        if (length[0] == 0.0f) {
            return sphere(new b3Sphere(center, radius), normal, offset);
        }
        if (b3MaxFloat(phi1, phi2) <= -radius) {
            result.volume = B3_PI * radius * radius * (length[0] + (4.0f / 3.0f) * radius);
            result.center = center;
            return result;
        }
        float half = 0.5f * length[0];
        float cosine = b3Dot(normal, axis);
        b3Vec3 lateral = b3GetLengthAndNormalize(length, b3MulSub(normal, cosine, axis));
        Slicer slicer = new Slicer(radius, 0.5f * (phi1 + phi2), cosine, length[0]);
        slicer.integrate(-half - radius, -half, -half, true);
        slicer.integrate(-half, half, 0.0f, false);
        slicer.integrate(half, half + radius, half, true);
        if (slicer.volume > Float.MIN_NORMAL) {
            float inverse = 1.0f / slicer.volume;
            result.volume = slicer.volume;
            result.center = b3MulAdd(center, slicer.axialMoment * inverse, axis);
            result.center = b3MulAdd(result.center, slicer.lateralMoment * inverse, lateral);
        }
        return result;
    }

    private static final class Slicer {
        private final float radius;
        private final float phi;
        private final float axial;
        private final float lateral;
        private final float[] points = new float[4];
        private float volume;
        private float axialMoment;
        private float lateralMoment;

        private Slicer(float radius, float phi, float axial, float lateral) {
            this.radius = radius;
            this.phi = phi;
            this.axial = axial;
            this.lateral = lateral;
        }

        private float radiusSquared(float t) {
            return b3MaxFloat(0.0f, (radius - t) * (radius + t));
        }

        private void integrate(float lower, float upper, float center, boolean cap) {
            // Split at the two possible transitions between dry, partial and full discs.
            int count = 1;
            points[0] = lower;
            if (cap) {
                float height = phi + axial * center;
                float discriminant = (radius - height) * (radius + height);
                if (discriminant > 0.0f) {
                    float root = lateral * (float) Math.sqrt(discriminant);
                    float base = center - height * axial;
                    points[count++] = base - root;
                    points[count++] = base + root;
                }
            } else if (axial != 0.0f) {
                float extent = lateral * radius;
                float a = (-extent - phi) / axial;
                float b = (extent - phi) / axial;
                points[count++] = b3MinFloat(a, b);
                points[count++] = b3MaxFloat(a, b);
            }
            points[count++] = upper;
            float a = lower;
            for (int i = 1; i < count; ++i) {
                float b = points[i];
                if (b <= a || b > upper) {
                    continue;
                }
                integrateInterval(a, b, center, cap);
                a = b;
            }
        }

        private void integrateInterval(float a, float b, float center, boolean cap) {
            float mid = 0.5f * (a + b);
            float half = 0.5f * (b - a);
            float rho = cap ? (float) Math.sqrt(radiusSquared(mid - center)) : radius;
            float height = phi + axial * mid;
            float extent = lateral * rho;
            if (height >= extent) {
                return;
            }
            if (height <= -extent) {
                if (cap) {
                    float ta = a - center;
                    float tb = b - center;
                    float tm = mid - center;
                    float ra = radiusSquared(ta);
                    float rm = radiusSquared(tm);
                    float rb = radiusSquared(tb);
                    float scale = (B3_PI / 6.0f) * (tb - ta);
                    float part = scale * (ra + 4.0f * rm + rb);
                    volume += part;
                    axialMoment += center * part + scale * (ta * ra + 4.0f * tm * rm + tb * rb);
                } else {
                    float part = B3_PI * radius * radius * (b - a);
                    volume += part;
                    axialMoment += mid * part;
                }
                return;
            }

            // Three-point Gauss-Legendre quadrature on the partially submerged interval.
            float first = mid - 0.774596669f * half;
            float last = mid + 0.774596669f * half;
            float weight = half * (5.0f / 9.0f);
            addSlice(first, cap ? (float) Math.sqrt(radiusSquared(first - center)) : radius, weight);
            addSlice(mid, rho, half * (8.0f / 9.0f));
            addSlice(last, cap ? (float) Math.sqrt(radiusSquared(last - center)) : radius, weight);
        }

        private void addSlice(float t, float rho, float weight) {
            float height = phi + axial * t;
            float extent = lateral * rho;
            if (height >= extent) {
                return;
            }
            if (height <= -extent) {
                float area = B3_PI * rho * rho;
                volume += weight * area;
                axialMoment += weight * t * area;
                return;
            }
            float y = height / extent;
            float q2 = b3MaxFloat(0.0f, (1.0f - y) * (1.0f + y));
            float q = (float) Math.sqrt(q2);
            float segment;
            if (y > 0.99f) {
                segment = q * q2 * ((2.0f / 3.0f) + q2 * (0.2f + q2 * (3.0f / 28.0f)));
            } else {
                segment = b3MaxFloat(0.0f, b3Atan2(q, y) - y * q);
            }
            float area = rho * rho * segment;
            volume += weight * area;
            axialMoment += weight * t * area;
            lateralMoment -= weight * (2.0f / 3.0f) * rho * rho * rho * q * q2;
        }
    }

    private static float maxRowSum(b3Matrix3 m) {
        float x = b3AbsFloat(m.cx.x) + b3AbsFloat(m.cy.x) + b3AbsFloat(m.cz.x);
        float y = b3AbsFloat(m.cx.y) + b3AbsFloat(m.cy.y) + b3AbsFloat(m.cz.y);
        float z = b3AbsFloat(m.cx.z) + b3AbsFloat(m.cy.z) + b3AbsFloat(m.cz.z);
        return b3MaxFloat(x, b3MaxFloat(y, z));
    }

    static void apply(BodySlot body, Volume submerged, b3Vec3 gravity, float invDt, float density,
            b3Vec3 waterVelocity, float linearDrag, float angularDrag, b3MassData unitMass, boolean wake) {
        if (submerged.volume <= 0.0f) {
            return;
        }
        float displacedMass = density * submerged.volume;
        b3Vec3 lever = b3RotateVector(body.rotation, b3Sub(submerged.center, body.localCenter));
        b3Vec3 buoyancy = b3MulSV(-displacedMass, gravity);
        b3Vec3 velocity = b3Add(body.linearVelocity, b3Cross(body.angularVelocity, lever));
        float coefficient = linearDrag * displacedMass;
        float leverSquared = b3LengthSquared(lever);
        float inverseBound = maxRowSum(body.worldInverseInertia);
        float k = body.inverseMass + inverseBound * leverSquared;
        if (k > 0.0f) {
            coefficient = b3MinFloat(coefficient, invDt / k);
        }
        b3Vec3 force = b3Add(buoyancy, b3MulSV(coefficient, b3Sub(waterVelocity, velocity)));
        b3Vec3 torque = b3Cross(lever, force);
        if (angularDrag > 0.0f && unitMass.mass > 0.0f) {
            b3Matrix3 inertia = b3MulSM(displacedMass / unitMass.mass,
                    b3RotateInertia(body.rotation, unitMass.inertia));
            float bound = maxRowSum(inertia);
            if (inverseBound > 0.0f && bound > 0.0f) {
                float remaining = invDt / inverseBound - coefficient * leverSquared;
                angularDrag = b3MinFloat(angularDrag, b3MaxFloat(0.0f, remaining) / bound);
            }
            torque = b3MulSub(torque, angularDrag, b3MulMV(inertia, body.angularVelocity));
        }
        B3WorldPort.applyFluidForces(body, force, torque, wake);
    }
}
