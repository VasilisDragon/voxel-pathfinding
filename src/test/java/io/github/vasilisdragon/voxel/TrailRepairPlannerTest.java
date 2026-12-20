// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import io.github.vasilisdragon.voxel.LocalEgressPlannerTest.TestWorld;
import java.util.List;
import org.junit.jupiter.api.Test;

import static io.github.vasilisdragon.voxel.TrailRepairPlanner.*;
import static org.junit.jupiter.api.Assertions.*;

class TrailRepairPlannerTest {
    private static final VoxelCell START = cell(0, 0);
    private static final VoxelCell BLOCKED = cell(1, 0);
    private static final VoxelCell GOAL = cell(2, 0);
    private static final List<VoxelCell> ROUTE = List.of(START, BLOCKED, GOAL);
    private static final List<VoxelCell> BYPASS = List.of(START, cell(0, -1), cell(1, -1), cell(2, -1), GOAL);

    @Test
    void fillsOnlyMissingCellsAndNeverCrossesPriorTrail() {
        var world = walkway(BYPASS);
        var gap = fillGap(world, START, GOAL, List.of(START));
        assertEquals(BYPASS, gap.connector());
        assertEquals(-1, gap.rejoinIndex());
        assertNull(gap.rejoinWaypoint());
        assertThrows(UnsupportedOperationException.class, () -> gap.connector().clear());
        assertEquals(List.of(START), fillGap(world, START, START, List.of(START)).connector());
        assertEquals("existing_route_intersection",
            fillGap(world, START, GOAL, List.of(cell(0, -1), START)).failureReason());
        assertEquals("gap_out_of_bounds", fillGap(world, START, cell(5, 0), List.of()).failureReason());
    }

    @Test
    void acceptsStairsInBothDirectionsButNeverAOneWayDropOrLowCeiling() {
        var high = new VoxelCell(1, 1, 0);
        var stairs = List.of(START, high, GOAL);
        var world = walkway(stairs);
        assertEquals(stairs, fillGap(world, START, GOAL, List.of()).connector());
        assertTrue(reversibleStep(world, high, START));
        world.solid(0, 2, 0);
        assertFalse(reversibleStep(world, START, high));
        assertFalse(fillGap(world, START, GOAL, List.of()).found());
        var low = new VoxelCell(1, -2, 0);
        var cliff = walkway(List.of(START, low));
        assertEquals(low, VoxelAStar.resolveTraversalMove(cliff, START, BLOCKED).destination());
        assertFalse(reversibleStep(cliff, START, low));
        assertEquals("no_safe_connector", fillGap(cliff, START, low, List.of()).failureReason());
    }

    @Test
    void rejectsWaterAdjacentLavaAndProtectedBlocksAnywhereInTheColumn() {
        var wet = walkway(BYPASS);
        wet.water(1, 0, -1);
        assertFalse(rejoin(wet, ROUTE, 1).found());
        var hot = walkway(BYPASS);
        hot.lava(1, -1, -2);
        assertFalse(fillGap(hot, START, GOAL, List.of()).found());
        for (int y : new int[]{-1, 0, 1}) {
            var world = walkway(BYPASS);
            var protectedCell = new VoxelCell(1, y, -1);
            assertEquals("no_safe_connector", rejoin(world, ROUTE, 1, protectedCell::equals).failureReason());
        }
    }

    @Test
    void prefersAnEarlierRejoinEvenWhenALaterOneIsCloser() {
        var world = walkway(BYPASS);
        world.floor(0, 2, 1, 1, -1);
        var route = List.of(START, BLOCKED, GOAL, cell(2, 1), cell(1, 1), cell(0, 1));
        var result = rejoin(world, route, 1);
        assertEquals(BYPASS, result.connector());
        assertEquals(GOAL, result.rejoinWaypoint());
        assertEquals(2, result.rejoinIndex());
        assertEquals(1, result.skippedCells());
        // The adjacent fallback is known before the preferred endpoint is settled.
        assertEquals("expanded_budget", rejoin(world, route, 1, null, 2).failureReason());
        var fallback = rejoin(world, route, 1, cell(1, -1)::equals);
        assertEquals(5, fallback.rejoinIndex());
        assertEquals(List.of(START, cell(0, 1)), fallback.connector());
    }

    @Test
    void cannotBorrowTheRoutePrefixOrRejoinPastTheWindow() {
        var world = walkway(BYPASS);
        var prefix = List.of(cell(1, -1), cell(0, -1), START, BLOCKED, GOAL);
        assertFalse(rejoin(world, prefix, 3).found());
        var distant = List.of(START, BLOCKED, cell(5, 0), cell(6, 0), cell(7, 0), cell(8, 0),
            cell(9, 0), cell(10, 0), cell(11, 0), cell(12, 0), GOAL);
        assertEquals("no_forward_rejoin", rejoin(world, distant, 1).failureReason());
        assertEquals("no_forward_rejoin", rejoin(walkway(ROUTE), ROUTE, 2).failureReason());
    }

    @Test
    void repeatedWaypointsCannotReopenTheBlockedCellOrThePrefix() {
        var prior = cell(0, 1);
        var world = walkway(BYPASS);
        world.support(0, -1, 1);
        world.support(1, -1, 0);
        var loop = List.of(prior, START, BLOCKED, prior, BLOCKED, GOAL);
        var result = rejoin(world, loop, 2);
        assertEquals(5, result.rejoinIndex());
        assertEquals(BYPASS, result.connector());
    }

    @Test
    void theCallerCanRequireKnownNeighborsOnEveryDetourColumn() {
        var world = new TestWorld(-1, 3, -2, 2, -1, 1);
        for (var cell : BYPASS) world.support(cell.x(), -1, cell.z());
        assertTrue(rejoin(world, ROUTE, 1).found());
        var strict = rejoin(world, ROUTE, 1, c -> c.z() == world.minZ() || c.z() == world.maxZ()
            || c.x() == world.minX() || c.x() == world.maxX());
        assertEquals("no_safe_connector", strict.failureReason());
    }

    @Test
    void aBudgetNeverReturnsAPartialConnector() {
        var eight = List.of(START, cell(0, 1), cell(0, 2), cell(1, 2), cell(2, 2), cell(3, 2),
            cell(3, 1), cell(3, 0));
        var world = walkway(eight);
        assertEquals(eight, fillGap(world, START, eight.getLast(), List.of(), 8).connector());
        for (int limit = 0; limit < 8; limit++) {
            var gap = fillGap(world, START, eight.getLast(), List.of(), limit);
            assertEquals("expanded_budget", gap.failureReason());
            assertFalse(gap.found());
            assertEquals(limit, gap.expandedCells());
        }
        world.support(4, -1, 0);
        assertEquals("route_cell_limit", fillGap(world, START, cell(4, 0), List.of()).failureReason());
    }

    private static VoxelCell cell(int x, int z) {
        return new VoxelCell(x, 0, z);
    }

    private static TestWorld walkway(List<VoxelCell> path) {
        var world = new TestWorld(-3, 6, -4, 4, -3, 3);
        for (var cell : path) world.support(cell.x(), cell.y() - 1, cell.z());
        return world;
    }
}
