// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

/**
 * A voxel grid that distinguishes swimmable water from lava. Keep liquid
 * cells hazardous for ordinary land traversal via {@link #isHazard}.
 */
public interface LocalEgressPerception extends VoxelPerception {
    boolean isWater(int x, int y, int z);

    boolean isLava(int x, int y, int z);

    /**
     * Whether a support cell has a canonical full-block top surface.
     *
     * <p>Full voxel grids can use the default. Override this for partial-height
     * supports whose standing height falls between integer feet positions.</p>
     */
    default boolean isFullHeightSupport(int x, int y, int z) {
        return isSolid(x, y, z);
    }
}
