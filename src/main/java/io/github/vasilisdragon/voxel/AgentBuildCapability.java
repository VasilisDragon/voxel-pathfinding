// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

/** Build resources available to constructive navigation. */
public record AgentBuildCapability(int blockBudget) {
    public static final int MAX_BLOCK_BUDGET = 16;

    public AgentBuildCapability {
        if (blockBudget < 0) {
            throw new IllegalArgumentException("blockBudget must be non-negative");
        }
        if (blockBudget > MAX_BLOCK_BUDGET) {
            throw new IllegalArgumentException("blockBudget exceeds " + MAX_BLOCK_BUDGET);
        }
    }
}
