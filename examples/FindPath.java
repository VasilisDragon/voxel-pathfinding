// SPDX-License-Identifier: AGPL-3.0-only
import io.github.vasilisdragon.voxel.VoxelAStar;
import io.github.vasilisdragon.voxel.VoxelCell;
import io.github.vasilisdragon.voxel.VoxelPerception;
import java.util.List;

public class FindPath {
    public static void main(String[] args) {
        var start = new VoxelCell(0, 1, 0);
        var goal = new VoxelCell(1, 0, 0);

        var direct = VoxelAStar.route(new Room(false), start, goal);
        var room = new Room(true);
        VoxelAStar.Move east = VoxelAStar.resolveTraversalMove(room, start, new VoxelCell(1, 0, 0));
        var detour = VoxelAStar.route(room, start, goal);
        System.out.println("Open ledge    " + direct);
        System.out.println("Direct move   " + east.reason());
        System.out.println("With overhang " + detour);

        // The goal still has room to stand. Entering it from the ledge would
        // hit the ceiling, so the only safe approach is from the back row.
        if (east.destination() != null || !east.reason().equals("insufficient_clearance")
            || !direct.equals(List.of(start, goal))
            || !detour.equals(List.of(start, new VoxelCell(0, 0, 1), new VoxelCell(1, 0, 1), goal))) {
            throw new AssertionError("Expected a one-move drop and a three-move detour");
        }
    }

    // Two rows of two columns. Y increases upward and each route cell
    // represents the traveler's feet. The floor occupies y = -1.
    private record Room(boolean overhang) implements VoxelPerception {
        public int minX() { return 0; }
        public int maxX() { return 1; }
        public int minY() { return -1; }
        public int maxY() { return 3; }
        public int minZ() { return 0; }
        public int maxZ() { return 1; }

        @Override
        public boolean isSolid(int x, int y, int z) {
            return y == -1
                || (x == 0 && y == 0 && z == 0)              // ledge
                || (overhang && x == 1 && y == 2 && z == 0); // ceiling over the goal
        }

        @Override
        public boolean isHazard(int x, int y, int z) {
            return false;
        }
    }
}
