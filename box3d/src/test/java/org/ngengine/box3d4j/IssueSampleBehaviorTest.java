package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.ngengine.box3d4j.samples.IssueCapsuleMesh;
import org.ngengine.box3d4j.samples.IssueConvexJitter;
import org.ngengine.box3d4j.samples.IssueCrash;
import org.ngengine.box3d4j.samples.IssueDumpLoader;
import org.ngengine.box3d4j.samples.IssueHullCrash;
import org.ngengine.box3d4j.samples.IssueMultiplePrismatic;
import org.ngengine.box3d4j.samples.IssueSBoxMover;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class IssueSampleBehaviorTest {
    @Test
    void issueFixturesExposeThePinnedCountsAndOnlyUpstreamControl() {
        List<SampleScene> scenes = List.of(IssueDumpLoader.createScene(),
                IssueCrash.createScene(), IssueMultiplePrismatic.createScene(),
                IssueHullCrash.createScene(), IssueConvexJitter.createScene(),
                IssueSBoxMover.createScene(), IssueCapsuleMesh.createScene());
        int[][] expected = { { 2, 2, 0, 0 }, { 3, 3, 0, 1 }, { 7, 6, 6, 0 }, { 0, 0, 0, 0 },
                { 3, 3, 0, 0 }, { 3, 3, 0, 0 }, { 3, 3, 0, 0 } };
        for (int i = 0; i < scenes.size(); ++i) {
            try (SampleScene scene = scenes.get(i)) {
                b3Counters counters = b3World_GetCounters(scene.worldId());
                assertEquals(expected[i][0], counters.bodyCount, scene.name());
                assertEquals(expected[i][1], counters.shapeCount, scene.name());
                assertEquals(expected[i][2], counters.jointCount, scene.name());
                assertEquals(expected[i][3], scene.controls().size(), scene.name());
                scene.step();
            }
        }
    }

    @Test
    void crashAddJointActionCreatesEveryRequestedWeld() {
        try (SampleScene scene = IssueCrash.createScene()) {
            SampleControl control = scene.controls().get(0);
            assertEquals("add-joint", control.id);
            control.activate();
            control.activate();
            assertEquals(2, b3World_GetCounters(scene.worldId()).jointCount);
        }
    }
}
