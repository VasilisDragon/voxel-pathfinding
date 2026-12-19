// SPDX-License-Identifier: AGPL-3.0-only
import io.github.vasilisdragon.voxel.LocalEgressPerception;
import io.github.vasilisdragon.voxel.LocalEgressPlanner;
import io.github.vasilisdragon.voxel.VoxelCell;
import java.util.Set;

public class FindShore {
    public static void main(String[] args) {
        // Looking along X:  island | swimmer | water | bank | dry land
        //                     -1        0        1       2        3
        var feet = new VoxelCell(0, 0, 0);
        var result = LocalEgressPlanner.plan(new Pond(), feet, 0.0, false, true, null, Set.of());
        if (!result.found()) {
            throw new AssertionError(result.failureReason());
        }
        var plan = result.plan();
        System.out.println("Swim to shore " + plan.path());
        // The nearer dry square has no exit. The bank has a walkable neighbor.
        if (plan.mode() != LocalEgressPlanner.Mode.SWIM || !plan.anchor().equals(new VoxelCell(2, 0, 0))) {
            throw new AssertionError("Expected the connected bank");
        }
    }

    private static final class Pond implements LocalEgressPerception {
        public int minX() { return -1; }
        public int maxX() { return 3; }
        public int minY() { return -1; }
        public int maxY() { return 2; }
        public int minZ() { return 0; }
        public int maxZ() { return 0; }
        public boolean isSolid(int x, int y, int z) { return y == -1; }
        public boolean isWater(int x, int y, int z) { return y == 0 && (x == 0 || x == 1); }
        public boolean isLava(int x, int y, int z) { return false; }
        public boolean isHazard(int x, int y, int z) { return isWater(x, y, z); }
    }
}
