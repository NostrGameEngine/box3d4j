// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldPoint;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CollideMeshAndHull;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangles;
import static org.ngengine.box3d4j.B3.b3GetMeshVertices;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Max;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3Min;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetAABB;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToPos;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Regression scenes for triangle seams and support spanning many BVH leaves.
 */
final class MeshSeamTest {
    @Test
    void meshApexContact() {
        b3Vec3[] vertices = {
                new b3Vec3(0.0f, 0.0f, 0.0f),
                new b3Vec3(1.08f, -1.9f, -0.45f),
                new b3Vec3(-1.1f, -0.89f, -0.35f),
                new b3Vec3(-1.73f, -1.91f, -0.06f),
                new b3Vec3(-0.8f, -1.45f, 0.27f),
                new b3Vec3(0.35f, -1.63f, 0.35f),
                new b3Vec3(0.79f, -1.96f, 0.07f),
        };

        int[] indices = {
                0,
                1,
                2,
                0,
                2,
                3,
                0,
                3,
                4,
                0,
                4,
                5,
                0,
                5,
                6,
                0,
                6,
                1,
        };

        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = indices.length / 3;
        def.identifyEdges = true;
        b3MeshData mesh = b3CreateMesh(def, null, 0);
        assertTrue(mesh != null);

        b3Vec3[] directions = {
                new b3Vec3(-0.5703f, 0.7369f, 0.3629f),
                new b3Vec3(0.8019f, 0.4956f, 0.3337f),
        };

        // Dropping every vertex manifold here lets the body sink a full step before the deep overlap
        // fallback catches it
        for (int i = 0; i < directions.length; ++i) {
            b3Vec3 direction = b3Normalize(directions[i]);
            assertTrue(apexImpact(mesh, direction, false) > -B3_LINEAR_SLOP());
            assertTrue(apexImpact(mesh, direction, true) > -B3_LINEAR_SLOP());
        }

        b3DestroyMesh(mesh);
    }

    @Test
    void meshManyTriangles() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3MeshData mesh = b3CreateGridMesh(40, 40, 0.25f, 0, true);
        assertTrue(mesh != null);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateMeshShape(groundId, shapeDef, mesh, b3Vec3_one);

        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 0.5f, 0.0f);
        b3BodyId boxId = b3CreateBody(worldId, bodyDef);

        b3BoxHull box = b3MakeBoxHull(3.0f, 0.5f, 3.0f);
        b3ShapeId boxShapeId = b3CreateHullShape(boxId, shapeDef, box.base);

        for (int step = 0; step < 30; ++step) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);
        }

        b3Pos position = b3Body_GetPosition(boxId);
        b3Quat rotation = b3Body_GetRotation(boxId);

        assertTrue(b3AbsFloat((float) position.y - 0.5f) < 0.02f);
        assertTrue(b3AbsFloat(rotation.v.x) < 0.001f);
        assertTrue(b3AbsFloat(rotation.v.z) < 0.001f);

        b3Vec3 lower = new b3Vec3(Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE);
        b3Vec3 upper = new b3Vec3(-Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE);

        b3ContactData[] contacts = new b3ContactData[4];
        int contactCount = b3Body_GetContactData(boxId, contacts, contacts.length);
        for (int i = 0; i < contactCount; ++i) {
            boolean boxIsA = contacts[i].shapeIdA.index1 == boxShapeId.index1;
            for (int j = 0; j < contacts[i].manifoldCount; ++j) {
                b3Manifold manifold = contacts[i].manifolds[j];
                for (int k = 0; k < manifold.pointCount; ++k) {
                    b3Vec3 anchor = boxIsA ? manifold.points[k].anchorA : manifold.points[k].anchorB;
                    lower = b3Min(lower, anchor);
                    upper = b3Max(upper, anchor);
                }
            }
        }

        assertTrue(lower.x < -2.5f && upper.x > 2.5f);
        assertTrue(lower.z < -2.5f && upper.z > 2.5f);

        b3DestroyWorld(worldId);
        b3DestroyMesh(mesh);
    }

    @Test
    void meshcapsuleOverCrest() {
        capsuleOverCrest(false);
        capsuleOverCrest(true);
    }

    @Test
    void meshwideHullSlide() {
        wideHullSlide(b3Vec3_one);
        wideHullSlide(new b3Vec3(-1.0f, 1.0f, 1.0f));
    }

    @Test
    void meshHullOnSaddleRidge() {
        b3Vec3 ridgeStart = new b3Vec3(-2.0f, -0.004f, 0.0f);
        b3Vec3 saddle = new b3Vec3(0.0f, 0.0f, 0.0f);

        b3Vec3[] vertices = {
                new b3Vec3(-2.0f, -0.7f, -1.0f),
                ridgeStart,
                new b3Vec3(-2.0f, -0.7f, 1.0f),
                new b3Vec3(0.0f, -0.7f, -1.0f),
                saddle,
                new b3Vec3(0.0f, -0.7f, 1.0f),
                new b3Vec3(1.0f, -0.4f, -1.0f),
                new b3Vec3(1.0f, 0.3f, 0.0f),
                new b3Vec3(1.0f, -0.4f, 1.0f),
        };

        int[] indices = {
                0,
                1,
                3,
                3,
                1,
                4,
                1,
                2,
                4,
                4,
                2,
                5,
                3,
                4,
                6,
                6,
                4,
                7,
                4,
                5,
                7,
                7,
                5,
                8,
        };

        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = indices.length / 3;
        def.identifyEdges = true;
        b3MeshData meshData = b3CreateMesh(def, null, 0);
        assertTrue(meshData != null);

        // The footprint covers the saddle and a stretch of the ridge, slightly overlapping
        float hy = 0.1f;
        b3BoxHull box = b3MakeBoxHull(0.46f, hy, 0.5f);
        b3Transform transform = new b3Transform(new b3Vec3(-0.44f, hy - 0.004f, 0.0f), b3Quat_identity);

        b3Mesh mesh = new b3Mesh(meshData, b3Vec3_one);
        b3Manifold[] manifolds = new b3Manifold[16];
        int manifoldCount =
                b3CollideMeshAndHull(manifolds, manifolds.length, mesh, box.base, transform, true, true);

        int ridgePointCount = 0;
        for (int i = 0; i < manifoldCount; ++i) {
            b3Manifold manifold = manifolds[i];
            for (int j = 0; j < manifold.pointCount; ++j) {
                int triangleIndex = manifold.points[j].triangleIndex;
                if (hasVertex(meshData, triangleIndex, ridgeStart)
                        && hasVertex(meshData, triangleIndex, saddle)) {
                    ridgePointCount += 1;
                    assertTrue(manifold.normal.y > 0.999f);
                }
            }
        }

        assertTrue(ridgePointCount > 0);

        b3DestroyMesh(meshData);
    }

    @Test
    void meshSphereOnRidge() {
        b3Vec3[] vertices = {
                new b3Vec3(-2.0f, -0.7f, -1.0f),
                new b3Vec3(0.0f, 0.0f, -1.0f),
                new b3Vec3(2.0f, -0.7f, -1.0f),
                new b3Vec3(-2.0f, -0.7f, 1.0f),
                new b3Vec3(0.0f, 0.0f, 1.0f),
                new b3Vec3(2.0f, -0.7f, 1.0f),
        };

        int[] indices = {
                0,
                3,
                1,
                3,
                4,
                1,
                1,
                4,
                2,
                4,
                5,
                2,
        };

        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = indices.length / 3;
        def.identifyEdges = true;
        b3MeshData mesh = b3CreateMesh(def, null, 0);
        assertTrue(mesh != null);

        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateMeshShape(groundId, shapeDef, mesh, b3Vec3_one);

        float radius = 0.25f;
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, radius, 0.0f);
        b3BodyId sphereId = b3CreateBody(worldId, bodyDef);
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, radius);
        b3CreateSphereShape(sphereId, shapeDef, sphere);

        for (int step = 0; step < 30; ++step) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);

            b3ContactData[] contacts = new b3ContactData[4];
            int contactCount = b3Body_GetContactData(sphereId, contacts, contacts.length);
            assertTrue(contactCount == 1);
            assertTrue(contacts[0].manifoldCount >= 1);

            for (int j = 0; j < contacts[0].manifoldCount; ++j) {
                assertTrue(b3AbsFloat(contacts[0].manifolds[j].normal.y) > 0.99f);
            }
        }

        b3Pos position = b3Body_GetPosition(sphereId);
        assertTrue(position.y > 0.9f * radius);

        b3DestroyWorld(worldId);
        b3DestroyMesh(mesh);
    }

    private static void wideHullSlide(b3Vec3 meshScale) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3MeshData mesh = b3CreateGridMesh(120, 40, 0.25f, 0, true);
        assertTrue(mesh != null);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateMeshShape(groundId, shapeDef, mesh, meshScale);

        float speed = 4.0f;
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-10.0f, 0.5f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3(speed, 0.0f, 0.0f);
        b3BodyId boxId = b3CreateBody(worldId, bodyDef);

        b3BoxHull box = b3MakeBoxHull(1.25f, 0.5f, 1.25f);
        shapeDef.baseMaterial.friction = 0.0f;
        b3CreateHullShape(boxId, shapeDef, box.base);

        int ghostCount = 0;
        for (int step = 0; step < 120; ++step) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);

            b3ContactData[] contacts = new b3ContactData[4];
            int contactCount = b3Body_GetContactData(boxId, contacts, contacts.length);
            for (int i = 0; i < contactCount; ++i) {
                for (int j = 0; j < contacts[i].manifoldCount; ++j) {
                    if (b3AbsFloat(contacts[i].manifolds[j].normal.y) < 0.99f) {
                        ghostCount += 1;
                    }
                }
            }
        }

        b3Vec3 velocity = b3Body_GetLinearVelocity(boxId);

        assertTrue(ghostCount == 0);
        assertTrue(velocity.x > 0.99f * speed);
        assertTrue(b3AbsFloat(velocity.y) < 0.01f);

        b3DestroyWorld(worldId);
        b3DestroyMesh(mesh);
    }

    private static boolean hasVertex(b3MeshData mesh, int triangleIndex, b3Vec3 point) {
        b3MeshTriangle triangle = b3GetMeshTriangles(mesh)[triangleIndex];
        b3Vec3[] vertices = b3GetMeshVertices(mesh);
        int[] indices = {triangle.index1, triangle.index2, triangle.index3};
        for (int i = 0; i < 3; ++i) {
            if (b3DistanceSquared(vertices[indices[i]], point) < 1.0e-8f) {
                return true;
            }
        }

        return false;
    }

    private static boolean isProfileGhost(
            b3Vec2[] profile, int count, b3Vec3 normal, float xMin, float xMax) {
        float tolerance = 5.0f * B3_PI / 180.0f;
        if (b3AbsFloat(normal.z) > (float) Math.sin(tolerance)) {
            return true;
        }

        float lower = B3_PI;
        float upper = -B3_PI;
        for (int k = 0; k + 1 < count; ++k) {
            if (profile[k + 1].x < xMin || xMax < profile[k].x) {
                continue;
            }

            b3Vec2 a = profile[k];
            b3Vec2 b = profile[k + 1];
            float angle = (float) Math.atan2(b.x - a.x, a.y - b.y);
            lower = b3MinFloat(lower, angle);
            upper = b3MaxFloat(upper, angle);
        }

        float angle = (float) Math.atan2(normal.y, normal.x);
        return angle < lower - tolerance || upper + tolerance < angle;
    }

    private static void capsuleOverCrest(boolean mirror) {
        b3Vec2[] profile = {new b3Vec2(-20.0f, 0.0f), new b3Vec2(-10.0f, 0.0f), new b3Vec2(0.0f, 1.0f),
                new b3Vec2(10.0f, 0.0f), new b3Vec2(20.0f, 0.0f)};
        int profileCount = profile.length;

        // Quarter meter cells with alternating diagonals, like cooked level geometry
        float cellSize = 0.25f;
        b3Vec2[] points = new b3Vec2[256];
        int pointCount = 0;
        points[pointCount++] = profile[0];
        for (int k = 0; k + 1 < profileCount; ++k) {
            b3Vec2 a = profile[k];
            b3Vec2 b = profile[k + 1];
            float length = (float) Math.sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
            int n = (int) (float) Math.ceil(length / cellSize - 0.01f);
            for (int s = 1; s <= n; ++s) {
                assertTrue(pointCount < points.length);
                float t = (float) s / (float) n;
                points[pointCount++] = new b3Vec2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
            }
        }

        // Mirror the data and flip it back with the mesh scale, so the world geometry is the same
        float halfWidth = 3.0f;
        int zCount = 24;
        int stride = zCount + 1;
        float sign = mirror ? -1.0f : 1.0f;

        int vertexCount = pointCount * stride;
        b3Vec3[] vertices = new b3Vec3[vertexCount];
        for (int i = 0; i < pointCount; ++i) {
            for (int j = 0; j <= zCount; ++j) {
                float z = -halfWidth + 2.0f * halfWidth * (float) j / (float) zCount;
                vertices[i * stride + j] = new b3Vec3(sign * points[i].x, points[i].y, z);
            }
        }

        int triangleCount = 2 * (pointCount - 1) * zCount;
        int[] indices = new int[3 * triangleCount];
        int indexCount = 0;
        for (int i = 0; i + 1 < pointCount; ++i) {
            for (int j = 0; j < zCount; ++j) {
                int a = i * stride + j;
                int b = a + 1;
                int c = a + stride + 1;
                int d = a + stride;

                int[] corners = {a, b, c, c, d, a};
                if (((i + j) & 1) != 0) {
                    int[] alternate = {a, b, d, b, c, d};
                    corners = alternate;
                }

                for (int k = 0; k < 6; k += 3) {
                    indices[indexCount++] = corners[k];
                    indices[indexCount++] = mirror ? corners[k + 2] : corners[k + 1];
                    indices[indexCount++] = mirror ? corners[k + 1] : corners[k + 2];
                }
            }
        }

        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertexCount;
        def.indices = indices;
        def.triangleCount = triangleCount;
        def.identifyEdges = true;
        b3MeshData mesh = b3CreateMesh(def, null, 0);

        assertTrue(mesh != null);

        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3Vec3 scale = mirror ? new b3Vec3(-1.0f, 1.0f, 1.0f) : b3Vec3_one;
        b3CreateMeshShape(groundId, shapeDef, mesh, scale);

        float radius = 0.2f;
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-16.0f, radius + 0.01f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3(6.0f, 0.0f, 0.0f);
        bodyDef.enableSleep = false;
        b3BodyId capsuleId = b3CreateBody(worldId, bodyDef);

        b3Capsule capsule =
                new b3Capsule(new b3Vec3(0.0f, 0.0f, -0.4f), new b3Vec3(0.0f, 0.0f, 0.4f), radius);
        shapeDef.baseMaterial.friction = 0.0f;
        b3ShapeId capsuleShapeId = b3CreateCapsuleShape(capsuleId, shapeDef, capsule);

        int ghostCount = 0;
        for (int step = 0; step < 600 && b3Body_GetPosition(capsuleId).x < 15.0f; ++step) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);

            b3AABB bounds = b3Shape_GetAABB(capsuleShapeId);
            float xMin = (float) bounds.lowerBound.x - 0.1f;
            float xMax = (float) bounds.upperBound.x + 0.1f;

            b3ContactData[] contacts = new b3ContactData[4];
            int contactCount = b3Body_GetContactData(capsuleId, contacts, contacts.length);
            for (int i = 0; i < contactCount; ++i) {
                boolean capsuleIsA = contacts[i].shapeIdA.index1 == capsuleShapeId.index1;
                for (int j = 0; j < contacts[i].manifoldCount; ++j) {
                    b3Manifold manifold = contacts[i].manifolds[j];

                    // Speculative points that never pushed are harmless
                    float impulse = 0.0f;
                    for (int k = 0; k < manifold.pointCount; ++k) {
                        impulse += manifold.points[k].totalNormalImpulse;
                    }

                    b3Vec3 normal = capsuleIsA ? b3Neg(manifold.normal) : manifold.normal;
                    if (impulse > 0.0f && isProfileGhost(profile, profileCount, normal, xMin, xMax)) {
                        ghostCount += 1;
                    }
                }
            }
        }

        assertTrue(ghostCount == 0);
        assertTrue(b3Body_GetPosition(capsuleId).x >= 15.0f);

        b3DestroyWorld(worldId);
        b3DestroyMesh(mesh);
    }

    private static float apexImpact(b3MeshData mesh, b3Vec3 direction, boolean useCapsule) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = b3Vec3_zero;
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateMeshShape(groundId, shapeDef, mesh, b3Vec3_one);

        float radius = 0.25f;
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = b3ToPos(b3MulSV(radius + 0.1f, direction));
        bodyDef.linearVelocity = b3MulSV(-2.0f, direction);
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        // The capsule points away from the apex, so its lower end is the closest point
        b3Vec3 tip = b3MulSV(0.5f, direction);
        if (useCapsule) {
            b3Capsule capsule = new b3Capsule(b3Vec3_zero, tip, radius);
            b3CreateCapsuleShape(bodyId, shapeDef, capsule);
        } else {
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, radius);
            b3CreateSphereShape(bodyId, shapeDef, sphere);
        }

        float minSeparation = Float.MAX_VALUE;
        for (int step = 0; step < 60; ++step) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);

            b3Pos p1 = b3Body_GetWorldPoint(bodyId, b3Vec3_zero);
            b3Pos p2 = b3Body_GetWorldPoint(bodyId, useCapsule ? tip : b3Vec3_zero);
            b3Vec3 a = b3ToVec3(p1);
            b3Vec3 segment = b3Sub(b3ToVec3(p2), a);
            float lengthSquared = b3LengthSquared(segment);
            float t = lengthSquared > 0.0f ? b3ClampFloat(-b3Dot(a, segment) / lengthSquared, 0.0f, 1.0f)
                                           : 0.0f;
            float distance = b3Length(b3MulAdd(a, t, segment));
            minSeparation = b3MinFloat(minSeparation, distance - radius);
        }

        b3DestroyWorld(worldId);
        return minSeparation;
    }
}
