// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;

class VoxelAStarTest {
    @Test
    void singleMoveRequiresOneHorizontalUnitAndStaysInBounds() {
        var world = new TestVoxelWorld(0, 1, 63, 65, 0, 0);
        world.floor(0, 1, 0, 0, 63);
        var from = new VoxelCell(0, 64, 0);
        assertEquals(new VoxelAStar.Move(null, 0, "invalid_request"),
            VoxelAStar.resolveTraversalMove(world, from, null));
        for (var delta : List.of(new VoxelCell(0, 0, 0), new VoxelCell(1, 1, 0), new VoxelCell(1, 0, -1),
                new VoxelCell(0, 0, 2), new VoxelCell(Integer.MIN_VALUE, 0, 0))) {
            assertEquals(new VoxelAStar.Move(null, 0, "invalid_delta"),
                VoxelAStar.resolveTraversalMove(world, from, delta), delta.toString());
        }
        assertEquals(new VoxelAStar.Move(null, 0, "out_of_bounds"),
            VoxelAStar.resolveTraversalMove(world, from, new VoxelCell(-1, 0, 0)));
    }

    @Test
    void traversalCannotWrapAroundIntegerCoordinates() {
        int min = Integer.MIN_VALUE;
        int max = Integer.MAX_VALUE;
        var world = new TestVoxelWorld(min, max, min, max, min, max);
        world.support(max, 0, min);
        world.support(min, 0, min);
        world.support(max, 0, max);
        var corner = new VoxelCell(max, 1, min);
        for (var delta : List.of(new VoxelCell(1, 0, 0), new VoxelCell(0, 0, -1))) {
            assertEquals(new VoxelAStar.Move(null, 0, "out_of_bounds"),
                VoxelAStar.resolveTraversalMove(world, corner, delta));
        }

        world.support(0, min, 0);
        world.support(1, max - 2, 0);
        assertEquals(new VoxelAStar.Move(null, 0, "no_traversable_destination"),
            VoxelAStar.resolveTraversalMove(world, new VoxelCell(0, min + 1, 0), new VoxelCell(1, 0, 0)));
        world.support(2, max - 1, 0);
        assertEquals(new VoxelAStar.Move(null, 0, "no_traversable_destination"),
            VoxelAStar.resolveTraversalMove(world, new VoxelCell(1, max - 1, 0), new VoxelCell(1, 0, 0)));
    }

    @Test
    void routesAcrossSameLevelTraversal() {
        TestVoxelWorld world = new TestVoxelWorld(0, 4, 63, 66, 0, 0);
        world.floor(0, 4, 0, 0, 63);

        List<VoxelCell> route = VoxelAStar.route(world, new VoxelCell(0, 64, 0), new VoxelCell(4, 64, 0));

        assertEquals(List.of(
            new VoxelCell(0, 64, 0),
            new VoxelCell(1, 64, 0),
            new VoxelCell(2, 64, 0),
            new VoxelCell(3, 64, 0),
            new VoxelCell(4, 64, 0)
        ), route);
    }

    @Test
    void routesStepUpAndSafeDrop() {
        TestVoxelWorld world = new TestVoxelWorld(0, 4, 61, 68, 0, 0);
        world.support(0, 63, 0);
        world.support(1, 64, 0); // step up to feet y65
        world.support(2, 64, 0);
        world.support(3, 61, 0); // safe drop to feet y62
        world.support(4, 61, 0);

        List<VoxelCell> route = VoxelAStar.route(world, new VoxelCell(0, 64, 0), new VoxelCell(4, 62, 0));

        assertEquals(List.of(
            new VoxelCell(0, 64, 0),
            new VoxelCell(1, 65, 0),
            new VoxelCell(2, 65, 0),
            new VoxelCell(3, 62, 0),
            new VoxelCell(4, 62, 0)
        ), route);
    }

    @Test
    void heightChangesDoNotMakeTheLongFlatRouteCheaper() {
        TestVoxelWorld world = new TestVoxelWorld(0, 4, -1, 4, 0, 1);
        world.floor(0, 4, 1, 1, -1); // Six moves around the hill.
        for (int x = 0; x < 4; x++) {
            world.support(x, x - 1, 0);
        }
        world.support(4, -1, 0);
        var start = new VoxelCell(0, 0, 0);
        var goal = new VoxelCell(4, 0, 0);

        // Three steps up and one drop also advance four columns.
        assertEquals(4, VoxelAStar.route(world, start, goal).size() - 1);
        assertEquals(4, ConstructiveVoxelAStar.route(world, start, goal, new AgentBuildCapability(0)).totalCost());
    }

    @Test
    void lowCeilingBlocksBothStepUpAndReverseDrop() {
        TestVoxelWorld world = new TestVoxelWorld(0, 1, 63, 66, 0, 0);
        world.support(0, 63, 0);
        world.support(1, 64, 0);
        VoxelCell low = new VoxelCell(0, 64, 0);
        VoxelCell high = new VoxelCell(1, 65, 0);
        var east = new VoxelCell(1, 0, 0);
        assertEquals(new VoxelAStar.Move(high, 1, ""), VoxelAStar.resolveTraversalMove(world, low, east));
        assertEquals(List.of(low, high), VoxelAStar.route(world, low, high));
        assertEquals(List.of(high, low), VoxelAStar.route(world, high, low));

        world.support(0, 66, 0); // Both endpoints still fit, but the moving head clips this block.
        assertEquals(new VoxelAStar.Move(null, 0, "insufficient_clearance"),
            VoxelAStar.resolveTraversalMove(world, low, east));
        assertTrue(VoxelAStar.route(world, high, low).isEmpty());
        assertTrue(VoxelAStar.route(world, low, high).isEmpty());
    }

    @Test
    void dropCannotCrossAHazardAboveTheLanding() {
        TestVoxelWorld world = new TestVoxelWorld(0, 1, 61, 66, 0, 0);
        world.support(0, 64, 0);
        world.support(1, 61, 0);
        world.hazard(1, 64, 0); // Below the departing feet and above the landing head.

        assertTrue(VoxelAStar.route(world, new VoxelCell(0, 65, 0), new VoxelCell(1, 62, 0)).isEmpty());
    }

    @Test
    void refusesUnsafeDropBeyondThreeBlocks() {
        TestVoxelWorld world = new TestVoxelWorld(0, 1, 58, 66, 0, 0);
        world.support(0, 63, 0);
        world.support(1, 58, 0);

        Nav3DRouteDiagnostic diagnostic =
            VoxelAStar.diagnose(world, new VoxelCell(0, 64, 0), new VoxelCell(1, 59, 0));

        assertFalse(diagnostic.routeFound());
        assertEquals("open_exhausted", diagnostic.failureReason());
        assertTrue(diagnostic.rejectionCount("no_traversable_destination") > 0);
    }

    @Test
    void routesAroundHazardWithoutEnteringIt() {
        TestVoxelWorld world = new TestVoxelWorld(0, 4, 63, 66, 0, 2);
        world.floor(0, 4, 0, 2, 63);
        world.hazard(2, 63, 1);

        List<VoxelCell> route = VoxelAStar.route(world, new VoxelCell(0, 64, 1), new VoxelCell(4, 64, 1));

        assertFalse(route.isEmpty());
        assertFalse(route.contains(new VoxelCell(2, 64, 1)), "route must avoid the lava/hazard column");
        for (VoxelCell cell : route) {
            assertTrue(world.isStandable(cell.x(), cell.y(), cell.z()), cell.toString());
        }
    }

    @Test
    void reportsBlockedStartAndGoal() {
        TestVoxelWorld world = new TestVoxelWorld(0, 2, 63, 66, 0, 0);
        world.support(0, 63, 0);

        assertEquals(
            "goal_blocked",
            VoxelAStar.diagnose(world, new VoxelCell(0, 64, 0), new VoxelCell(2, 64, 0)).failureReason()
        );
        assertEquals(
            "start_blocked",
            VoxelAStar.diagnose(world, new VoxelCell(2, 64, 0), new VoxelCell(0, 64, 0)).failureReason()
        );
    }

    static final class TestVoxelWorld implements VoxelPerception {
        private final int minX;
        private final int maxX;
        private final int minY;
        private final int maxY;
        private final int minZ;
        private final int maxZ;
        final Set<VoxelCell> solid = new HashSet<>();
        private final Set<VoxelCell> hazards = new HashSet<>();

        TestVoxelWorld(int minX, int maxX, int minY, int maxY, int minZ, int maxZ) {
            this.minX = minX;
            this.maxX = maxX;
            this.minY = minY;
            this.maxY = maxY;
            this.minZ = minZ;
            this.maxZ = maxZ;
        }

        void floor(int minX, int maxX, int minZ, int maxZ, int y) {
            for (int x = minX; x <= maxX; x++) {
                for (int z = minZ; z <= maxZ; z++) {
                    support(x, y, z);
                }
            }
        }

        void support(int x, int y, int z) {
            solid.add(new VoxelCell(x, y, z));
        }

        void hazard(int x, int y, int z) {
            hazards.add(new VoxelCell(x, y, z));
        }

        @Override
        public int minX() {
            return minX;
        }

        @Override
        public int maxX() {
            return maxX;
        }

        @Override
        public int minY() {
            return minY;
        }

        @Override
        public int maxY() {
            return maxY;
        }

        @Override
        public int minZ() {
            return minZ;
        }

        @Override
        public int maxZ() {
            return maxZ;
        }

        @Override
        public boolean isSolid(int x, int y, int z) {
            assertTrue(inBounds(x, y, z), "out-of-bounds solid query");
            return solid.contains(new VoxelCell(x, y, z));
        }

        @Override
        public boolean isHazard(int x, int y, int z) {
            assertTrue(inBounds(x, y, z), "out-of-bounds hazard query");
            return hazards.contains(new VoxelCell(x, y, z));
        }
    }
}
