// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Chooses a reachable standable 3-D cell within pickup range of a dropped item. */
public final class CollectTarget3DPlanner {
    public static final double PICKUP_HORIZONTAL_RANGE = 1.5D;
    public static final double PICKUP_VERTICAL_RANGE = 1.5D;

    private CollectTarget3DPlanner() {
    }

    public record TargetPlan(VoxelCell cell, List<VoxelCell> route, String reason) {
        public TargetPlan {
            route = route == null ? List.of() : List.copyOf(route);
            reason = reason == null ? "" : reason;
        }
    }

    public static TargetPlan chooseTarget(
        VoxelPerception perception,
        VoxelCell start,
        double targetX,
        double targetY,
        double targetZ
    ) {
        if (perception == null || start == null || !Double.isFinite(targetX) || !Double.isFinite(targetY) || !Double.isFinite(targetZ)) {
            return new TargetPlan(null, List.of(), "invalid_request");
        }
        List<Candidate> candidates = new ArrayList<>();
        for (VoxelCell cell : pickupCells(perception, targetX, targetY, targetZ)) {
            if (!perception.isStandable(cell.x(), cell.y(), cell.z())) {
                continue;
            }
            Nav3DRouteDiagnostic diagnostic = VoxelAStar.diagnose(perception, start, cell);
            if (diagnostic.routeFound()) {
                candidates.add(new Candidate(cell, diagnostic.route(), pickupDistanceSquared(cell, targetX, targetY, targetZ)));
            }
        }
        if (candidates.isEmpty()) {
            return new TargetPlan(null, List.of(), "no_reachable_pickup_cell");
        }
        candidates.sort(Comparator
            .comparingDouble(Candidate::pickupDistanceSquared)
            .thenComparingInt((Candidate candidate) -> candidate.route().size())
            .thenComparingInt((Candidate candidate) -> candidate.cell().y())
            .thenComparingInt((Candidate candidate) -> candidate.cell().z())
            .thenComparingInt((Candidate candidate) -> candidate.cell().x()));
        Candidate best = candidates.getFirst();
        return new TargetPlan(best.cell(), best.route(), "reachable_pickup_cell");
    }

    public static boolean withinPickupRange(VoxelCell cell, double targetX, double targetY, double targetZ) {
        double dx = (cell.x() + 0.5D) - targetX;
        double dz = (cell.z() + 0.5D) - targetZ;
        double horizontal = Math.hypot(dx, dz);
        return horizontal <= PICKUP_HORIZONTAL_RANGE && Math.abs(cell.y() - targetY) <= PICKUP_VERTICAL_RANGE;
    }

    // Only examine the box around the item. Long counters can advance past Integer.MAX_VALUE.
    static List<VoxelCell> pickupCells(VoxelPerception world, double tx, double ty, double tz) {
        long minX = Math.max(world.minX(), (long) Math.ceil(tx - 0.5 - PICKUP_HORIZONTAL_RANGE));
        long maxX = Math.min(world.maxX(), (long) Math.floor(tx - 0.5 + PICKUP_HORIZONTAL_RANGE));
        long minY = Math.max(world.minY(), (long) Math.ceil(ty - PICKUP_VERTICAL_RANGE));
        long maxY = Math.min(world.maxY(), (long) Math.floor(ty + PICKUP_VERTICAL_RANGE));
        long minZ = Math.max(world.minZ(), (long) Math.ceil(tz - 0.5 - PICKUP_HORIZONTAL_RANGE));
        long maxZ = Math.min(world.maxZ(), (long) Math.floor(tz - 0.5 + PICKUP_HORIZONTAL_RANGE));
        List<VoxelCell> cells = new ArrayList<>();
        for (long x = minX; x <= maxX; x++) {
            for (long y = minY; y <= maxY; y++) {
                for (long z = minZ; z <= maxZ; z++) {
                    var cell = new VoxelCell((int) x, (int) y, (int) z);
                    if (withinPickupRange(cell, tx, ty, tz)) {
                        cells.add(cell);
                    }
                }
            }
        }
        return cells;
    }

    static double pickupDistanceSquared(VoxelCell cell, double targetX, double targetY, double targetZ) {
        double dx = (cell.x() + 0.5D) - targetX;
        double dy = cell.y() - targetY;
        double dz = (cell.z() + 0.5D) - targetZ;
        return dx * dx + dy * dy + dz * dz;
    }

    private record Candidate(VoxelCell cell, List<VoxelCell> route, double pickupDistanceSquared) {
    }
}
