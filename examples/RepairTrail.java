// SPDX-License-Identifier: AGPL-3.0-only
import io.github.vasilisdragon.voxel.LocalEgressPerception;
import io.github.vasilisdragon.voxel.TrailRepairPlanner;
import io.github.vasilisdragon.voxel.VoxelCell;
import java.util.ArrayList;
import java.util.List;

public class RepairTrail {
    public static void main(String[] args) {
        var world = new Walkway();
        var route = List.of(feet(0), feet(1), feet(2), feet(3));
        int blocked = 1; // The floor under the second waypoint is missing.
        var detour = TrailRepairPlanner.rejoin(world, route, blocked);
        if (!detour.found()) throw new AssertionError(detour.failureReason());

        // Both endpoints are already included. Keep everything outside them.
        var repaired = new ArrayList<>(route.subList(0, blocked - 1));
        repaired.addAll(detour.connector());
        repaired.addAll(route.subList(detour.rejoinIndex() + 1, route.size()));
        System.out.println("Rejoin at index " + detour.rejoinIndex() + " via " + repaired);
        if (detour.rejoinIndex() != 2 || repaired.size() != 6 || repaired.contains(feet(1))) {
            throw new AssertionError("Expected a detour via the side walkway");
        }
    }

    private static VoxelCell feet(int x) {
        return new VoxelCell(x, 0, 0);
    }

    private static final class Walkway implements LocalEgressPerception {
        public int minX() { return 0; }
        public int maxX() { return 3; }
        public int minY() { return -1; }
        public int maxY() { return 2; }
        public int minZ() { return 0; }
        public int maxZ() { return 1; }
        public boolean isSolid(int x, int y, int z) { return y == -1 && !(x == 1 && z == 0); }
        public boolean isWater(int x, int y, int z) { return false; }
        public boolean isLava(int x, int y, int z) { return false; }
        public boolean isHazard(int x, int y, int z) { return false; }
    }
}
