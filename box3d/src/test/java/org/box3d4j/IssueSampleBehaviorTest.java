package org.box3d4j;

import org.box3d4j.samples.*;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.box3d4j.B3.*;
import static org.junit.jupiter.api.Assertions.*;

final class IssueSampleBehaviorTest {
    @Test void issueFixturesExposeThePinnedCountsAndOnlyUpstreamControl() {
        List<SampleScene> scenes = List.of(IssueDumpLoader.createScene(),
            IssueCrash.createScene(), IssueMultiplePrismatic.createScene(),
            IssueHullCrash.createScene(), IssueConvexJitter.createScene(),
            IssueSBoxMover.createScene(), IssueCapsuleMesh.createScene());
        int[][] expected = {{2,2,0,0}, {3,3,0,1}, {7,6,6,0}, {0,0,0,0},
            {3,3,0,0}, {3,3,0,0}, {3,3,0,0}};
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

    @Test void crashAddJointActionCreatesEveryRequestedWeld() {
        try (SampleScene scene = IssueCrash.createScene()) {
            SampleControl control = scene.controls().get(0);
            assertEquals("add-joint", control.id);
            control.activate();
            control.activate();
            assertEquals(2, b3World_GetCounters(scene.worldId()).jointCount);
        }
    }
}
