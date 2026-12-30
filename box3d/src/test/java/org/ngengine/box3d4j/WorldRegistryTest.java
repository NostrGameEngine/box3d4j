package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_IS_NULL;
import static org.ngengine.box3d4j.B3.B3_MAX_WORLD_IDS;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetWorld;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3GetWorldCount;
import static org.ngengine.box3d4j.B3.b3LoadWorldId;
import static org.ngengine.box3d4j.B3.b3Shape_GetWorld;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3StoreShapeId;
import static org.ngengine.box3d4j.B3.b3StoreWorldId;
import static org.ngengine.box3d4j.B3.b3World_GetGravity;
import static org.ngengine.box3d4j.B3.b3World_GetUserData;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

/**
 * Public world lifecycle and boundary tests of the production metadata allocator.
 */
final class WorldRegistryTest {
    private static final class Slot {
        final int index;
        final int generation;

        Slot(int index, int generation) {
            this.index = index;
            this.generation = generation;
        }
    }

    @Test
    void oneHundredTwentyNineRealWorldsHaveIndependentBodiesShapesQueriesAndCleanup() {
        synchronized (B3WorldPort.class) {
            int originalCount = b3GetWorldCount();
            List<b3WorldId> worlds = new ArrayList<>();
            List<b3BodyId> bodies = new ArrayList<>();
            List<b3ShapeId> shapes = new ArrayList<>();
            try {
                for (int index = 0; index < 129; index++) {
                    b3WorldDef definition = b3DefaultWorldDef();
                    definition.userData = "world-" + index;
                    b3WorldId world = b3CreateWorld(definition);
                    worlds.add(world);
                    assertTrue(b3World_IsValid(world));
                    assertEquals(world.index1, b3LoadWorldId(b3StoreWorldId(world)).index1);
                    assertEquals(world.generation, b3LoadWorldId(b3StoreWorldId(world)).generation);
                    b3BodyDef bodyDefinition = b3DefaultBodyDef();
                    bodyDefinition.type = b3_dynamicBody;
                    bodyDefinition.position = new b3Pos(0, 5, 0);
                    b3BodyId body = b3CreateBody(world, bodyDefinition);
                    bodies.add(body);
                    b3ShapeId shape = b3CreateSphereShape(body, b3DefaultShapeDef(),
                            new b3Sphere(new b3Vec3(), 0.5f));
                    shapes.add(shape);
                    assertTrue(b3Body_IsValid(body));
                    assertTrue(b3Shape_IsValid(shape));
                    assertEquals(world.index1, b3Body_GetWorld(body).index1);
                    assertEquals(world.index1, b3Shape_GetWorld(shape).index1);
                }
                assertEquals(originalCount + 129, b3GetWorldCount());
                assertEquals(129, worlds.stream().map(B3::b3StoreWorldId).distinct().count());
                b3AABB bounds = new b3AABB(new b3Vec3(-1, 4, -1), new b3Vec3(1, 6, 1));
                for (int index = 0; index < worlds.size(); index++) {
                    b3WorldId world = worlds.get(index);
                    b3ShapeId expectedShape = shapes.get(index);
                    AtomicInteger hits = new AtomicInteger();
                    assertEquals("world-" + index, b3World_GetUserData(world));
                    b3World_OverlapAABB(world, bounds, b3DefaultQueryFilter(),
                            (b3ShapeId shape, Object context) -> {
                                assertEquals(b3StoreShapeId(expectedShape), b3StoreShapeId(shape));
                                hits.incrementAndGet();
                                return true;
                            }, null);
                    assertEquals(1, hits.get(), "A query must see only its own world's shape");
                }
                b3Pos untouched = b3Body_GetPosition(bodies.get(1));
                b3World_Step(worlds.get(0), 1.0f / 60.0f, 1);
                assertTrue(b3Body_GetPosition(bodies.get(0)).y < 5);
                assertEquals(untouched.y, b3Body_GetPosition(bodies.get(1)).y);
                b3DistanceJointDef foreignJoint = b3DefaultDistanceJointDef();
                foreignJoint.base.bodyIdA = bodies.get(0);
                foreignJoint.base.bodyIdB = bodies.get(1);
                assertThrows(IllegalArgumentException.class,
                        () -> b3CreateDistanceJoint(worlds.get(0), foreignJoint));
            } finally {
                for (int index = worlds.size() - 1; index >= 0; index--) {
                    b3DestroyWorld(worlds.get(index));
                }
            }
            assertEquals(originalCount, b3GetWorldCount());
            for (b3WorldId world : worlds) {
                assertFalse(b3World_IsValid(world));
            }
            for (b3BodyId body : bodies) {
                assertFalse(b3Body_IsValid(body));
            }
            for (b3ShapeId shape : shapes) {
                assertFalse(b3Shape_IsValid(shape));
            }
        }
    }

    @Test
    void destroyedWorldSlotReusesWithFreshGenerationAndStaleDestroyCannotCloseReplacement() {
        synchronized (B3WorldPort.class) {
            b3WorldId old = b3CreateWorld(b3DefaultWorldDef());
            int stored = b3StoreWorldId(old);
            b3DestroyWorld(old);
            b3WorldId replacement = b3CreateWorld(b3DefaultWorldDef());
            try {
                assertEquals(old.index1, replacement.index1);
                assertEquals(old.generation + 1, replacement.generation);
                assertFalse(b3World_IsValid(old));
                assertFalse(b3World_IsValid(b3LoadWorldId(stored)));
                b3DestroyWorld(old);
                assertTrue(b3World_IsValid(replacement));
                assertThrows(IllegalArgumentException.class, () -> b3World_GetGravity(old));
            } finally {
                b3DestroyWorld(replacement);
            }
        }
    }

    @Test
    void actualReplayReplacementKeepsTheWorldBindingAndLiveCount() {
        synchronized (B3WorldPort.class) {
            b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
            int stored = b3StoreWorldId(world);
            int count = b3GetWorldCount();
            try {
                b3WorldDef resetDefinition = b3DefaultWorldDef();
                resetDefinition.gravity = new b3Vec3(0, -3, 0);
                B3WorldPort.DebugShapeRestore detached = B3WorldPort.resetWorldForReplay(world,
                        resetDefinition);
                B3WorldPort.finishWorldReplayReset(world, detached, true);
                assertTrue(b3World_IsValid(world));
                assertTrue(b3World_IsValid(b3LoadWorldId(stored)));
                assertEquals(count, b3GetWorldCount());
                assertEquals(-3.0f, b3World_GetGravity(world).y);
            } finally {
                b3DestroyWorld(world);
            }
        }
    }

    @Test
    void actualAllocatorGrowsLazilyAndExhaustsTheUnsignedWorldIndexSpaceWithoutMintingIds() {
        B3WorldRegistry<Slot> registry = new B3WorldRegistry<>(2, B3_MAX_WORLD_IDS);
        assertEquals(2, registry.capacity());
        List<Slot> slots = new ArrayList<>();
        for (int index = 0; index < B3_MAX_WORLD_IDS; index++) {
            Slot slot = registry.create(Slot::new);
            slots.add(slot);
            assertEquals(index, slot.index);
            assertEquals(0, slot.generation);
        }
        assertEquals(B3_MAX_WORLD_IDS, registry.size());
        assertEquals(B3_MAX_WORLD_IDS, registry.capacity());
        Slot last = slots.get(slots.size() - 1);
        b3WorldId encodedLast = b3LoadWorldId(b3StoreWorldId(new b3WorldId(last.index + 1, last.generation)));
        assertEquals(0xFFFF, encodedLast.index1);
        assertFalse(B3_IS_NULL(encodedLast));
        AtomicInteger unexpectedFactories = new AtomicInteger();
        assertThrows(IllegalStateException.class,
                () -> registry.create((Integer index, Integer generation) -> {
                    unexpectedFactories.incrementAndGet();
                    return new Slot(index, generation);
                }));
        assertEquals(0, unexpectedFactories.get());
        assertEquals(B3_MAX_WORLD_IDS, registry.size());
        Slot removed = slots.get(129);
        registry.remove(removed.index, removed);
        Slot reused = registry.create(Slot::new);
        assertEquals(removed.index, reused.index);
        assertEquals(1, reused.generation);
        assertSame(reused, registry.get(129));
        assertThrows(IllegalStateException.class, () -> registry.remove(129, removed));
        assertSame(reused, registry.get(129));
    }

    @Test
    void exhaustedGenerationRetiresTheSlotInsteadOfMakingAnAncientWorldIdValidAgain() {
        B3WorldRegistry<Slot> registry = new B3WorldRegistry<>(1, 1);
        for (int generation = 0; generation <= 0xFFFF; generation++) {
            Slot slot = registry.create(Slot::new);
            assertEquals(0, slot.index);
            assertEquals(generation, slot.generation);
            registry.remove(0, slot);
        }
        assertEquals(0, registry.size());
        assertNull(registry.get(0));
        assertThrows(IllegalStateException.class, () -> registry.create(Slot::new));
        assertEquals(1, registry.capacity());
    }

    @Test
    void failedPhysicalFactoryAndWrongOwnerCannotPublishRefundOrReplaceAnotherWorld() {
        B3WorldRegistry<Slot> registry = new B3WorldRegistry<>(1, 2);
        RuntimeException physicalRefusal = new IllegalStateException("controlled allocation refusal");
        assertSame(physicalRefusal, assertThrows(RuntimeException.class,
                () -> registry.create((Integer index, Integer generation) -> {
                    throw physicalRefusal;
                })));
        assertEquals(0, registry.size());
        assertNull(registry.get(0));
        Slot live = registry.create(Slot::new);
        Slot foreign = new Slot(live.index, live.generation);
        assertThrows(IllegalStateException.class, () -> registry.remove(0, foreign));
        assertThrows(IllegalStateException.class, () -> registry.replace(0, foreign, new Slot(0, 0)));
        assertSame(live, registry.get(0));
        assertEquals(1, registry.size());
        Slot replacement = new Slot(live.index, live.generation);
        registry.replace(0, live, replacement);
        assertSame(replacement, registry.get(0));
        assertEquals(1, registry.size());
        assertThrows(NullPointerException.class,
                () -> registry.create((Integer index, Integer generation) -> null));
        assertEquals(1, registry.size());
        assertSame(replacement, registry.get(0));
        assertEquals(2, registry.capacity(),
                "A failed factory may grow bounded metadata but cannot publish a world");
        Slot recovered = registry.create(Slot::new);
        assertEquals(1, recovered.index);
        assertEquals(0, recovered.generation, "Failed construction must not consume a generation");
        assertEquals(2, registry.size());
        registry.remove(0, replacement);
        registry.remove(1, recovered);
        assertEquals(0, registry.create(Slot::new).index,
                "Allocation keeps the original lowest-free-slot order despite destruction order");
    }
}
