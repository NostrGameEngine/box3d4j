package org.box3d4j;

import static org.box3d4j.B3.B3_GRAPH_COLOR_COUNT;
import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetContactData;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetMassData;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3World_GetBodyEvents;
import static org.box3d4j.B3.b3World_GetBounds;
import static org.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.box3d4j.samples.Arch;
import org.box3d4j.samples.BallAndChain;
import org.box3d4j.samples.BodyCast;
import org.box3d4j.samples.BodyType;
import org.box3d4j.samples.BounceHouse;
import org.box3d4j.samples.BoxStack;
import org.box3d4j.samples.Bridge;
import org.box3d4j.samples.BulletVersusStack;
import org.box3d4j.samples.CapsuleStack;
import org.box3d4j.samples.CardHouse;
import org.box3d4j.samples.CardHouseThick;
import org.box3d4j.samples.CompoundHulls;
import org.box3d4j.samples.CompoundSpheres;
import org.box3d4j.samples.ConveyorBelt;
import org.box3d4j.samples.ConveyorMesh;
import org.box3d4j.samples.Cylinder;
import org.box3d4j.samples.CylinderStack;
import org.box3d4j.samples.DisableBody;
import org.box3d4j.samples.DistanceJointSample;
import org.box3d4j.samples.Dominoes;
import org.box3d4j.samples.Door;
import org.box3d4j.samples.DoubleDomino;
import org.box3d4j.samples.Driving;
import org.box3d4j.samples.FilterJointSample;
import org.box3d4j.samples.FixedRotation;
import org.box3d4j.samples.GearLift;
import org.box3d4j.samples.GridMesh;
import org.box3d4j.samples.HeightField;
import org.box3d4j.samples.HighMassRatio1;
import org.box3d4j.samples.HighResistance;
import org.box3d4j.samples.HitEvent;
import org.box3d4j.samples.HumpMesh;
import org.box3d4j.samples.IsFast;
import org.box3d4j.samples.IsotropicFriction;
import org.box3d4j.samples.JengaStack;
import org.box3d4j.samples.JointEvent;
import org.box3d4j.samples.Kinematic;
import org.box3d4j.samples.LockMixing;
import org.box3d4j.samples.MeshDrop;
import org.box3d4j.samples.MeshDropUnitTest;
import org.box3d4j.samples.MeshTile;
import org.box3d4j.samples.MotionLocksSample;
import org.box3d4j.samples.MotorJointSample;
import org.box3d4j.samples.MoveEvent;
import org.box3d4j.samples.NeedleMesh;
import org.box3d4j.samples.OverflowColorPile;
import org.box3d4j.samples.OverlapRecovery;
import org.box3d4j.samples.ParallelJointSample;
import org.box3d4j.samples.PersistentContact;
import org.box3d4j.samples.PrismaticJointSample;
import org.box3d4j.samples.Pyramid2D;
import org.box3d4j.samples.RayCurtain;
import org.box3d4j.samples.RevoluteJointSample;
import org.box3d4j.samples.SampleScene;
import org.box3d4j.samples.SensorHits;
import org.box3d4j.samples.SensorVisit;
import org.box3d4j.samples.SimpleCompound;
import org.box3d4j.samples.SingleBox;
import org.box3d4j.samples.SlideTwist;
import org.box3d4j.samples.SphereStack;
import org.box3d4j.samples.SphericalJointSample;
import org.box3d4j.samples.SpinningBooks;
import org.box3d4j.samples.SpinningStick;
import org.box3d4j.samples.Stall;
import org.box3d4j.samples.StaticInvoke;
import org.box3d4j.samples.ThinWall;
import org.box3d4j.samples.TileFloor;
import org.box3d4j.samples.TinyPyramid;
import org.box3d4j.samples.TopDownFriction;
import org.box3d4j.samples.Wedge;
import org.box3d4j.samples.Weeble;
import org.box3d4j.samples.WeldJointSample;
import org.box3d4j.samples.WheelJointSample;
import org.box3d4j.samples.Wind;
import org.box3d4j.samples.WindDrop;
import org.box3d4j.samples.WindFlap;
import org.junit.jupiter.api.Test;

/**
 * Exact native state-hash oracle for direct sample setup ports.
 */
final class SampleSetupParityTest {
    @Test
    void shapeSampleSetupsMatchPinnedNativeWorldState() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = HighResistance.createScene()) {
            add(lines, "high-resistance", scene);
        }
        try (SampleScene scene = IsotropicFriction.createScene()) {
            add(lines, "isotropic-friction", scene);
        }
        try (SampleScene scene = SlideTwist.createScene()) {
            add(lines, "slide-twist", scene);
        }
        try (SampleScene scene = RayCurtain.createScene()) {
            add(lines, "ray-curtain", scene);
        }
        try (SampleScene scene = SimpleCompound.createScene()) {
            add(lines, "simple-compound", scene);
        }
        try (SampleScene scene = CompoundSpheres.createScene()) {
            add(lines, "compound-spheres", scene);
        }
        try (SampleScene scene = CompoundHulls.createScene()) {
            add(lines, "compound-hulls", scene);
        }
        try (SampleScene scene = TileFloor.createScene()) {
            add(lines, "tile-floor", scene);
        }
        try (SampleScene scene = MeshTile.createScene()) {
            add(lines, "mesh-tile", scene);
        }
        try (SampleScene scene = HeightField.createScene()) {
            add(lines, "height-field", scene);
        }
        try (SampleScene scene = GridMesh.createScene()) {
            add(lines, "grid-mesh", scene);
            stepAndAdd(lines, "grid-mesh-step2", scene);
        }
        try (SampleScene scene = SingleBox.createScene()) {
            add(lines, "single-box", scene);
        }
        try (SampleScene scene = SphereStack.createScene()) {
            add(lines, "sphere-stack", scene);
            stepAndAdd(lines, "sphere-stack-step2", scene);
        }
        try (SampleScene scene = CapsuleStack.createScene()) {
            add(lines, "capsule-stack", scene);
            stepAndAdd(lines, "capsule-stack-step2", scene);
        }
        try (SampleScene scene = Cylinder.createScene()) {
            add(lines, "cylinder", scene);
            stepAndAdd(lines, "cylinder-step2", scene);
        }
        try (SampleScene scene = CylinderStack.createScene()) {
            add(lines, "cylinder-stack", scene);
            addMass(lines, "cylinder-stack-mass", scene.focusBody());
            scene.step();
            add(lines, "cylinder-stack-step1", scene);
            addFocusBody(lines, "cylinder-stack-focus-step1", scene.focusBody());
            addContacts(lines, "cylinder-stack-contact-step1", scene.focusBody());
            scene.step();
            add(lines, "cylinder-stack-step2", scene);
            addMovedBodies(lines, "cylinder-stack-body", scene);
            addContacts(lines, "cylinder-stack-contact", scene.focusBody());
        }
        try (SampleScene scene = BoxStack.createScene()) {
            add(lines, "box-stack", scene);
        }
        try (SampleScene scene = Wedge.createScene()) {
            add(lines, "wedge", scene);
        }
        try (SampleScene scene = Pyramid2D.createScene()) {
            add(lines, "pyramid2d", scene);
        }
        try (SampleScene scene = CardHouseThick.createScene()) {
            add(lines, "card-house-thick", scene);
        }
        try (SampleScene scene = CardHouse.createScene()) {
            add(lines, "card-house", scene);
        }
        try (SampleScene scene = JengaStack.createScene()) {
            add(lines, "jenga-stack", scene);
        }
        try (SampleScene scene = Dominoes.createScene()) {
            add(lines, "dominoes", scene);
        }
        try (SampleScene scene = Arch.createScene()) {
            add(lines, "arch", scene);
        }
        try (SampleScene scene = DoubleDomino.createScene()) {
            add(lines, "double-domino", scene);
        }
        try (SampleScene scene = SpinningBooks.createScene()) {
            add(lines, "spinning-books", scene);
        }
        try (SampleScene scene = LockMixing.createScene()) {
            add(lines, "lock-mixing", scene);
            stepAndAdd(lines, "lock-mixing-step2", scene);
        }
        try (SampleScene scene = FixedRotation.createScene()) {
            add(lines, "fixed-rotation", scene);
            stepAndAdd(lines, "fixed-rotation-step2", scene);
        }
        try (SampleScene scene = ThinWall.createScene()) {
            add(lines, "thin-wall", scene);
            stepAndAdd(lines, "thin-wall-step2", scene);
        }
        try (SampleScene scene = HighMassRatio1.createScene()) {
            add(lines, "high-mass-ratio-1", scene);
            stepAndAdd(lines, "high-mass-ratio-1-step2", scene);
        }
        try (SampleScene scene = TinyPyramid.createScene()) {
            add(lines, "tiny-pyramid", scene);
        }
        try (SampleScene scene = OverlapRecovery.createScene()) {
            add(lines, "overlap-recovery", scene);
        }
        try (SampleScene scene = OverflowColorPile.createScene()) {
            add(lines, "overflow-color-pile", scene);
            for (int i = 0; i < 10; ++i) {
                scene.step();
            }
            addOverflowCounts(lines, "overflow-color-pile-step10", scene);
        }
        try (SampleScene scene = SensorVisit.createScene()) {
            add(lines, "sensor-visit", scene);
        }
        try (SampleScene scene = HitEvent.createScene()) {
            add(lines, "hit-event", scene);
        }
        try (SampleScene scene = MoveEvent.createScene()) {
            add(lines, "move-event", scene);
        }
        try (SampleScene scene = JointEvent.createScene()) {
            add(lines, "joint-event", scene);
        }
        try (SampleScene scene = PersistentContact.createScene()) {
            add(lines, "persistent-contact", scene);
        }
        try (SampleScene scene = SensorHits.createScene()) {
            add(lines, "sensor-hits", scene);
        }
        try (SampleScene scene = DistanceJointSample.createScene()) {
            add(lines, "distance-joint", scene);
            stepAndAdd(lines, "distance-joint-step2", scene);
        }
        try (SampleScene scene = FilterJointSample.createScene()) {
            add(lines, "filter-joint", scene);
            stepAndAdd(lines, "filter-joint-step2", scene);
        }
        try (SampleScene scene = BodyType.createScene()) {
            add(lines, "body-type", scene);
            stepAndAdd(lines, "body-type-step2", scene);
        }
        try (SampleScene scene = Weeble.createScene()) {
            add(lines, "weeble", scene);
            stepAndAdd(lines, "weeble-step2", scene);
        }
        try (SampleScene scene = DisableBody.createScene()) {
            add(lines, "disable-body", scene);
            stepAndAdd(lines, "disable-body-step2", scene);
        }
        try (SampleScene scene = Kinematic.createScene()) {
            add(lines, "kinematic", scene);
            for (int i = 0; i < 124; ++i) {
                scene.step();
            }
            add(lines, "kinematic-step124", scene);
            addFocusBody(lines, "kinematic-body-step124", scene.focusBody());
        }
        try (SampleScene scene = MotorJointSample.createScene()) {
            add(lines, "motor-joint", scene);
            stepAndAdd(lines, "motor-joint-step2", scene);
        }
        try (SampleScene scene = PrismaticJointSample.createScene()) {
            add(lines, "prismatic-joint", scene);
            stepAndAdd(lines, "prismatic-joint-step2", scene);
        }
        try (SampleScene scene = SphericalJointSample.createScene()) {
            add(lines, "spherical-joint", scene);
            stepAndAdd(lines, "spherical-joint-step2", scene);
        }
        try (SampleScene scene = ParallelJointSample.createScene()) {
            add(lines, "parallel-joint", scene);
            stepAndAdd(lines, "parallel-joint-step2", scene);
        }
        try (SampleScene scene = RevoluteJointSample.createScene()) {
            add(lines, "revolute-joint", scene);
            stepAndAdd(lines, "revolute-joint-step2", scene);
        }
        try (SampleScene scene = WeldJointSample.createScene()) {
            add(lines, "weld-joint", scene);
            stepAndAdd(lines, "weld-joint-step2", scene);
        }
        try (SampleScene scene = WheelJointSample.createScene()) {
            add(lines, "wheel-joint", scene);
            stepAndAdd(lines, "wheel-joint-step2", scene);
        }
        try (SampleScene scene = BallAndChain.createScene()) {
            add(lines, "ball-and-chain", scene);
            stepAndAdd(lines, "ball-and-chain-step2", scene);
        }
        try (SampleScene scene = TopDownFriction.createScene()) {
            add(lines, "top-down-friction", scene);
            stepAndAdd(lines, "top-down-friction-step2", scene);
        }
        try (SampleScene scene = Door.createScene()) {
            add(lines, "door", scene);
            stepAndAdd(lines, "door-step2", scene);
        }
        try (SampleScene scene = Bridge.createScene()) {
            add(lines, "bridge", scene);
            stepAndAdd(lines, "bridge-step2", scene);
        }
        try (SampleScene scene = MotionLocksSample.createScene()) {
            add(lines, "motion-locks", scene);
            stepAndAdd(lines, "motion-locks-step2", scene);
        }
        try (SampleScene scene = Driving.createScene()) {
            add(lines, "driving", scene);
            stepAndAdd(lines, "driving-step2", scene);
        }
        try (SampleScene scene = GearLift.createScene()) {
            add(lines, "gear-lift", scene);
            stepAndAdd(lines, "gear-lift-step2", scene);
        }
        try (SampleScene scene = StaticInvoke.createScene()) {
            add(lines, "static-invoke", scene);
            for (int i = 0; i < 20; ++i) {
                scene.step();
            }
            add(lines, "static-invoke-step20", scene);
        }
        try (SampleScene scene = ConveyorBelt.createScene()) {
            add(lines, "conveyor-belt", scene);
            stepAndAdd(lines, "conveyor-belt-step2", scene);
        }
        try (SampleScene scene = ConveyorMesh.createScene()) {
            add(lines, "conveyor-mesh", scene);
            stepAndAdd(lines, "conveyor-mesh-step2", scene);
        }
        try (SampleScene scene = Wind.createScene()) {
            add(lines, "wind", scene);
            stepAndAdd(lines, "wind-step2", scene);
        }
        try (SampleScene scene = WindDrop.createScene()) {
            add(lines, "wind-drop", scene);
            stepAndAdd(lines, "wind-drop-step2", scene);
        }
        try (SampleScene scene = WindFlap.createScene()) {
            add(lines, "wind-flap", scene);
            stepAndAdd(lines, "wind-flap-step2", scene);
        }
        try (SampleScene scene = BodyCast.createScene()) {
            add(lines, "body-cast", scene);
            addBodyCast(lines, "body-cast-query", BodyCast.query(scene.focusBody()));
            scene.step();
            scene.step();
            add(lines, "body-cast-query2", scene);
        }
        try (SampleScene scene = BounceHouse.createScene()) {
            add(lines, "bounce-house", scene);
            stepAndAdd(lines, "bounce-house-step2", scene);
        }
        try (SampleScene scene = SpinningStick.createScene()) {
            add(lines, "spinning-stick", scene);
            stepAndAdd(lines, "spinning-stick-step2", scene);
        }
        try (SampleScene scene = BulletVersusStack.createScene()) {
            add(lines, "bullet-vs-stack", scene);
            scene.controls().get(0).activate();
            add(lines, "bullet-vs-stack-launch", scene);
            stepAndAdd(lines, "bullet-vs-stack-step2", scene);
        }
        try (SampleScene scene = NeedleMesh.createScene()) {
            add(lines, "needle-mesh", scene);
            stepAndAdd(lines, "needle-mesh-step2", scene);
        }
        try (SampleScene scene = MeshDrop.createScene(null, (int) 3963634789L)) {
            add(lines, "mesh-drop", scene);
        }
        try (SampleScene scene = MeshDropUnitTest.createScene()) {
            add(lines, "mesh-drop-unit-test", scene);
        }
        try (SampleScene scene = HumpMesh.createScene()) {
            add(lines, "hump-mesh", scene);
            stepAndAdd(lines, "hump-mesh-step2", scene);
        }
        try (SampleScene scene = IsFast.createScene()) {
            add(lines, "is-fast", scene);
            stepAndAdd(lines, "is-fast-step2", scene);
        }
        try (SampleScene scene = Stall.createScene()) {
            add(lines, "stall", scene);
            scene.step();
            add(lines, "stall-step1", scene);
            addFocusBody(lines, "stall-body-step1", scene.focusBody());
            scene.step();
            add(lines, "stall-step2", scene);
            addFocusBody(lines, "stall-body-step2", scene.focusBody());
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void add(List<String> lines, String name, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        b3AABB bounds = b3World_GetBounds(scene.worldId());
        lines.add(String.format(Locale.ROOT,
                "%s %016x %d %d %d %d %08x %08x %08x %08x %08x %08x",
                name, B3WorldPort.getWorldStateHashForTest(scene.worldId()),
                counters.bodyCount, counters.shapeCount, counters.contactCount, counters.jointCount,
                Float.floatToRawIntBits(bounds.lowerBound.x),
                Float.floatToRawIntBits(bounds.lowerBound.y),
                Float.floatToRawIntBits(bounds.lowerBound.z),
                Float.floatToRawIntBits(bounds.upperBound.x),
                Float.floatToRawIntBits(bounds.upperBound.y),
                Float.floatToRawIntBits(bounds.upperBound.z)));
    }

    private static void addBodyState(List<String> lines, String name, SampleScene scene,
            int bodyIndex) {
        StringBuilder line = new StringBuilder(name).append(' ').append(bodyIndex + 1);
        for (int bits : B3WorldPort.getBodyStateBitsForTest(scene.worldId(), bodyIndex)) {
            line.append(String.format(Locale.ROOT, " %08x", bits));
        }
        lines.add(line.toString());
    }

    private static void addBodyCast(List<String> lines, String name, BodyCast.QueryResult result) {
        b3BodyCastResult ray = result.ray;
        b3BodyCastResult shape = result.shape;
        lines.add(String.format(Locale.ROOT,
                "%s %d %08x %08x %08x %08x %08x %08x %08x %d %08x %08x %08x %08x %08x %08x %08x %d %d",
                name, ray.hit ? 1 : 0, Float.floatToRawIntBits(ray.fraction),
                Float.floatToRawIntBits(ray.point.x), Float.floatToRawIntBits(ray.point.y),
                Float.floatToRawIntBits(ray.point.z), Float.floatToRawIntBits(ray.normal.x),
                Float.floatToRawIntBits(ray.normal.y), Float.floatToRawIntBits(ray.normal.z),
                shape.hit ? 1 : 0, Float.floatToRawIntBits(shape.fraction),
                Float.floatToRawIntBits(shape.point.x), Float.floatToRawIntBits(shape.point.y),
                Float.floatToRawIntBits(shape.point.z), Float.floatToRawIntBits(shape.normal.x),
                Float.floatToRawIntBits(shape.normal.y), Float.floatToRawIntBits(shape.normal.z),
                result.overlaps ? 1 : 0, result.planeCount));
    }

    private static void addOverflowCounts(List<String> lines, String name, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        lines.add(String.format(Locale.ROOT, "%s %d %d", name, counters.contactCount,
                counters.colorCounts[B3_GRAPH_COLOR_COUNT - 1]));
    }

    private static void stepAndAdd(List<String> lines, String name, SampleScene scene) {
        scene.step();
        scene.step();
        add(lines, name, scene);
    }

    private static void addMovedBodies(List<String> lines, String name, SampleScene scene) {
        b3BodyMoveEvent[] events = b3World_GetBodyEvents(scene.worldId()).moveEvents;
        Arrays.sort(events,
                java.util.Comparator.comparingInt((b3BodyMoveEvent event) -> event.bodyId.index1));
        for (b3BodyMoveEvent event : events) {
            b3BodyId body = event.bodyId;
            b3Pos position = b3Body_GetPosition(body);
            b3Quat rotation = b3Body_GetRotation(body);
            b3Vec3 linearVelocity = b3Body_GetLinearVelocity(body);
            b3Vec3 angularVelocity = b3Body_GetAngularVelocity(body);
            lines.add(String.format(Locale.ROOT,
                    "%s %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                    name, body.index1,
                    Float.floatToRawIntBits(position.x), Float.floatToRawIntBits(position.y),
                    Float.floatToRawIntBits(position.z), Float.floatToRawIntBits(rotation.v.x),
                    Float.floatToRawIntBits(rotation.v.y), Float.floatToRawIntBits(rotation.v.z),
                    Float.floatToRawIntBits(rotation.s), Float.floatToRawIntBits(linearVelocity.x),
                    Float.floatToRawIntBits(linearVelocity.y), Float.floatToRawIntBits(linearVelocity.z),
                    Float.floatToRawIntBits(angularVelocity.x), Float.floatToRawIntBits(angularVelocity.y),
                    Float.floatToRawIntBits(angularVelocity.z)));
        }
    }

    private static void addFocusBody(List<String> lines, String name, b3BodyId body) {
        b3Pos position = b3Body_GetPosition(body);
        b3Quat rotation = b3Body_GetRotation(body);
        b3Vec3 linearVelocity = b3Body_GetLinearVelocity(body);
        b3Vec3 angularVelocity = b3Body_GetAngularVelocity(body);
        lines.add(String.format(Locale.ROOT,
                "%s %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                name, body.index1,
                Float.floatToRawIntBits(position.x), Float.floatToRawIntBits(position.y),
                Float.floatToRawIntBits(position.z), Float.floatToRawIntBits(rotation.v.x),
                Float.floatToRawIntBits(rotation.v.y), Float.floatToRawIntBits(rotation.v.z),
                Float.floatToRawIntBits(rotation.s), Float.floatToRawIntBits(linearVelocity.x),
                Float.floatToRawIntBits(linearVelocity.y), Float.floatToRawIntBits(linearVelocity.z),
                Float.floatToRawIntBits(angularVelocity.x), Float.floatToRawIntBits(angularVelocity.y),
                Float.floatToRawIntBits(angularVelocity.z)));
    }

    private static void addContacts(List<String> lines, String name, b3BodyId body) {
        b3ContactData[] contacts = new b3ContactData[8];
        int count = b3Body_GetContactData(body, contacts, contacts.length);
        lines.add(name + " " + count);
        for (int contactIndex = 0; contactIndex < count; ++contactIndex) {
            b3ContactData contact = contacts[contactIndex];
            for (int manifoldIndex = 0; manifoldIndex < contact.manifoldCount; ++manifoldIndex) {
                b3Manifold manifold = contact.manifolds[manifoldIndex];
                lines.add(String.format(Locale.ROOT, "%s-m %d %d %08x %08x %08x",
                        name, manifoldIndex, manifold.pointCount,
                        Float.floatToRawIntBits(manifold.normal.x),
                        Float.floatToRawIntBits(manifold.normal.y),
                        Float.floatToRawIntBits(manifold.normal.z)));
                for (int pointIndex = 0; pointIndex < manifold.pointCount; ++pointIndex) {
                    b3ManifoldPoint point = manifold.points[pointIndex];
                    lines.add(String.format(Locale.ROOT,
                            "%s-p %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %d",
                            name, manifoldIndex, pointIndex,
                            Float.floatToRawIntBits(point.anchorA.x),
                            Float.floatToRawIntBits(point.anchorA.y),
                            Float.floatToRawIntBits(point.anchorA.z),
                            Float.floatToRawIntBits(point.anchorB.x),
                            Float.floatToRawIntBits(point.anchorB.y),
                            Float.floatToRawIntBits(point.anchorB.z),
                            Float.floatToRawIntBits(point.separation),
                            Float.floatToRawIntBits(point.normalImpulse),
                            Float.floatToRawIntBits(point.totalNormalImpulse), point.featureId));
                }
            }
        }
    }

    private static void addMass(List<String> lines, String name, b3BodyId body) {
        b3MassData mass = b3Body_GetMassData(body);
        lines.add(String.format(Locale.ROOT,
                "%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                name, Float.floatToRawIntBits(mass.mass),
                Float.floatToRawIntBits(mass.center.x), Float.floatToRawIntBits(mass.center.y),
                Float.floatToRawIntBits(mass.center.z), Float.floatToRawIntBits(mass.inertia.cx.x),
                Float.floatToRawIntBits(mass.inertia.cx.y), Float.floatToRawIntBits(mass.inertia.cx.z),
                Float.floatToRawIntBits(mass.inertia.cy.x), Float.floatToRawIntBits(mass.inertia.cy.y),
                Float.floatToRawIntBits(mass.inertia.cy.z), Float.floatToRawIntBits(mass.inertia.cz.x),
                Float.floatToRawIntBits(mass.inertia.cz.y), Float.floatToRawIntBits(mass.inertia.cz.z)));
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_sample_setup_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2",
                "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_sample_setup_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
        process = new ProcessBuilder(executable.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return text;
    }
}
