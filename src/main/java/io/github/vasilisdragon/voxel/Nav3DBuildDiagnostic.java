// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import java.util.LinkedHashMap;
import java.util.Map;

/** Search result plus bounded diagnostic counters for constructive 3-D voxel routes. */
public record Nav3DBuildDiagnostic(
    ConstructiveVoxelAStar.BuildPlan plan,
    String failureReason,
    int expandedNodes,
    Map<String, Integer> rejectionCounts
) {
    public Nav3DBuildDiagnostic {
        plan = plan == null ? ConstructiveVoxelAStar.BuildPlan.empty() : plan;
        failureReason = failureReason == null ? "" : failureReason;
        rejectionCounts = rejectionCounts == null ? Map.of() : Map.copyOf(new LinkedHashMap<>(rejectionCounts));
    }

    public boolean routeFound() {
        return !plan.route().isEmpty();
    }

    public int routeLength() {
        return plan.route().size();
    }

    public int blocksUsed() {
        return plan.blocksUsed();
    }

    public int rejectionCount(String reason) {
        return rejectionCounts.getOrDefault(reason, 0);
    }
}
