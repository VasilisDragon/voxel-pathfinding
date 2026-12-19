// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.Test;

/** Offline replay of two voxel snapshots recorded by Cairn. */
class Nav3DCollectCorpusTest {
    private static Nav3DRecording load(String resource) throws Exception {
        try (InputStream in = Nav3DCollectCorpusTest.class.getResourceAsStream(resource)) {
            assertNotNull(in, "missing fixture: " + resource);
            return Nav3DRecording.fromJson(new String(in.readAllBytes(), StandardCharsets.UTF_8));
        }
    }

    @Test
    void realDescentDropIsReachableByThreeDTraversal() throws Exception {
        Nav3DRecording rec = load("/nav-recordings/r5-nav3d-collect-reachable.json");
        assertTrue(rec.liveRouteFound, "captured live verdict was reachable");
        assertEquals("reachable_pickup_cell", rec.liveFailureReason);

        CollectTarget3DPlanner.TargetPlan plan = rec.reproduceCollectTarget();
        assertNotNull(plan.cell(), "3-D planner reaches the drop on the real capture");
        assertFalse(plan.route().isEmpty(), "the pickup cell is reachable via a real route");
        assertEquals("reachable_pickup_cell", plan.reason());
        assertTrue(plan.cell().y() < rec.start().y(), "reaches a cell below the bot (multi-level)");
    }

    @Test
    void secondCaptureHasNoReachableTraversalPickup() throws Exception {
        Nav3DRecording rec = load("/nav-recordings/r5-nav3d-collect-unreachable.json");
        assertFalse(rec.liveRouteFound, "captured live verdict was unreachable");
        assertEquals("no_reachable_pickup_cell", rec.liveFailureReason);
        assertTrue(rec.reproducesLiveCollectOutcome(), rec.summary());
        assertNull(rec.reproduceCollectTarget().cell());
    }
}
