// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

/**
 * A finite block grid with inclusive bounds. Keep the grid stable during a search.
 *
 * <p>A standable voxel is the player's feet position: solid support at {@code y - 1}, clear feet/head at
 * {@code y}/{@code y + 1}, and no hazard in the support/body column.
 */
public interface VoxelPerception {
    int minX();

    int maxX();

    int minY();

    int maxY();

    int minZ();

    int maxZ();

    boolean isSolid(int x, int y, int z);

    boolean isHazard(int x, int y, int z);

    default boolean inBounds(int x, int y, int z) {
        return x >= minX() && x <= maxX()
            && y >= minY() && y <= maxY()
            && z >= minZ() && z <= maxZ();
    }

    default boolean isStandable(int x, int y, int z) {
        if (y <= minY() || y >= maxY() || !inBounds(x, y, z)
            || !inBounds(x, y - 1, z) || !inBounds(x, y + 1, z)) {
            return false;
        }
        return isSolid(x, y - 1, z) && !isSolid(x, y, z) && !isSolid(x, y + 1, z)
            && !isHazard(x, y - 1, z) && !isHazard(x, y, z) && !isHazard(x, y + 1, z);
    }
}
