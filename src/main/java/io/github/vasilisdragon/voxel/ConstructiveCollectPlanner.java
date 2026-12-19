// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Chooses a constructively reachable 3-D pickup cell for a dropped item. */
public final class ConstructiveCollectPlanner {
    private ConstructiveCollectPlanner() {
    }

    public record TargetPlan(VoxelCell cell, ConstructiveVoxelAStar.BuildPlan buildPlan, String reason) {
        public TargetPlan {
            buildPlan = buildPlan == null ? ConstructiveVoxelAStar.BuildPlan.empty() : buildPlan;
            reason = reason == null ? "" : reason;
        }

        public List<VoxelCell> route() {
            return buildPlan.route();
        }

        public int blocksUsed() {
            return buildPlan.blocksUsed();
        }
    }

    public static TargetPlan chooseTarget(
        VoxelPerception perception,
        VoxelCell start,
        double targetX,
        double targetY,
        double targetZ,
        AgentBuildCapability capability
    ) {
        if (perception == null || start == null || capability == null
            || !Double.isFinite(targetX) || !Double.isFinite(targetY) || !Double.isFinite(targetZ)) {
            return new TargetPlan(null, ConstructiveVoxelAStar.BuildPlan.empty(), "invalid_request");
        }
        List<Candidate> candidates = new ArrayList<>();
        for (VoxelCell cell : CollectTarget3DPlanner.pickupCells(perception, targetX, targetY, targetZ)) {
            Nav3DBuildDiagnostic diagnostic = ConstructiveVoxelAStar.diagnose(perception, start, cell, capability);
            if (diagnostic.routeFound()) {
                candidates.add(new Candidate(
                    cell, diagnostic.plan(), CollectTarget3DPlanner.pickupDistanceSquared(cell, targetX, targetY, targetZ)
                ));
            }
        }
        if (candidates.isEmpty()) {
            return new TargetPlan(null, ConstructiveVoxelAStar.BuildPlan.empty(), "no_constructive_path");
        }
        candidates.sort(Comparator
            .comparingInt((Candidate candidate) -> candidate.plan().totalCost())
            .thenComparingInt((Candidate candidate) -> candidate.plan().blocksUsed())
            .thenComparingDouble(Candidate::pickupDistanceSquared)
            .thenComparingInt((Candidate candidate) -> candidate.cell().y())
            .thenComparingInt((Candidate candidate) -> candidate.cell().z())
            .thenComparingInt((Candidate candidate) -> candidate.cell().x()));
        Candidate best = candidates.getFirst();
        return new TargetPlan(best.cell(), best.plan(), "reachable_pickup_cell");
    }

    private record Candidate(VoxelCell cell, ConstructiveVoxelAStar.BuildPlan plan, double pickupDistanceSquared) {
    }
}
