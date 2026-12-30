package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_DEFAULT_MASK_BITS;
import static org.ngengine.box3d4j.B3.b3DefaultDebugDraw;
import static org.ngengine.box3d4j.B3.b3World_Draw;
import static org.ngengine.box3d4j.B3.b3_hullShape;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicInteger;
import org.ngengine.box3d4j.samples.CapsulePlane;
import org.ngengine.box3d4j.samples.HelloWorld;
import org.ngengine.box3d4j.samples.RayCast;
import org.ngengine.box3d4j.samples.SampleCatalog;
import org.ngengine.box3d4j.samples.SampleResult;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.WorldDebugHooks;
import org.junit.jupiter.api.Test;

final class HeadlessSampleTest {
    @Test
    void liveScenesStepAndCloseWithFiniteState() {
        assertEquals(224, SampleCatalog.entries().size());
        for (SampleCatalog.Entry entry : SampleCatalog.entries()) {
            if ("Benchmark".equals(entry.category)) {
                assertTrue(entry.hasLiveScene(), entry.qualifiedName());
                continue;
            }
            assertFalse(entry.run(2).isBlank(), entry.qualifiedName());
            if (!entry.hasLiveScene()) {
                continue;
            }
            try (SampleScene scene = entry.createScene()) {
                scene.step();
                SampleResult result = scene.result();
                if ("Geometry".equals(entry.category) || "Manifold".equals(entry.category)
                        || "Mesh / Creation Benchmark".equals(entry.qualifiedName())
                        || "Issues / Thin Slab Hull".equals(entry.qualifiedName())
                        || "Issues / Hull Crash".equals(entry.qualifiedName())
                        || "Collision / Encroach Cast".equals(entry.qualifiedName())
                        || "Collision / Hull 2D".equals(entry.qualifiedName())
                        || "Collision / Cast World".equals(entry.qualifiedName())
                        || "Collision / Shape Cast Debug".equals(entry.qualifiedName())
                        || "Collision / Distance Debug".equals(entry.qualifiedName())
                        || "Collision / Shape Distance".equals(entry.qualifiedName())
                        || "Collision / Time of Impact".equals(entry.qualifiedName())
                        || "Tree / Benchmark".equals(entry.qualifiedName())
                        || "Benchmark / Hull".equals(entry.qualifiedName())) {
                    assertEquals(0, result.bodyCount, entry.qualifiedName());
                    assertEquals(0, result.shapeCount, entry.qualifiedName());
                } else {
                    assertTrue(result.bodyCount > 0, entry.qualifiedName());
                    assertTrue(result.shapeCount > 0, entry.qualifiedName());
                }
                assertTrue(Double.isFinite(result.position.x));
                assertTrue(Double.isFinite(result.position.y));
                assertTrue(Double.isFinite(result.position.z));
            }
        }
    }

    @Test
    void querySamplesExerciseClosestRayAndMoverPlaneSolver() {
        RayCast.Result ray = RayCast.run(0);
        assertTrue(ray.hit);
        assertEquals(0.4f, ray.fraction, 1.0e-6f);
        assertEquals(-1.0f, ray.normal.x, 1.0e-6f);

        CapsulePlane.Result mover = CapsulePlane.run(0);
        assertTrue(mover.planeCount > 0);
        assertTrue(mover.iterationCount >= 0);
        assertTrue(B3.b3LengthSquared(mover.delta) > 0.0f);
    }

    @Test
    void liveSceneInstallsAndReleasesRendererOwnedShapes() {
        AtomicInteger created = new AtomicInteger();
        AtomicInteger destroyed = new AtomicInteger();
        WorldDebugHooks hooks = new WorldDebugHooks(
                (b3DebugShape shape, Object context) -> {
                    created.incrementAndGet();
                    assertEquals(b3_hullShape, shape.type);
                    assertNotNull(shape.hull);
                    return new Object();
                },
                (Object shape, Object context) -> destroyed.incrementAndGet(),
                this);

        try (SampleScene scene = HelloWorld.createScene(hooks)) {
            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            b3World_Draw(scene.worldId(), draw, B3_DEFAULT_MASK_BITS);
            assertEquals(2, created.get());
            assertEquals(0, destroyed.get());
        }
        assertEquals(created.get(), destroyed.get());
    }
}
