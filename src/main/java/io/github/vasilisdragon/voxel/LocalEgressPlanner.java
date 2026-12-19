// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Finds a nearby place to resume land navigation when the current feet cell is
 * unsuitable for ordinary A*. The caller supplies a stable grid and executes
 * the chosen recovery, including checking arrival against the live world.
 */
public final class LocalEgressPlanner {
    public static final int MAX_EXAMINED_CELLS = 512;
    public static final int DRY_HORIZONTAL_RADIUS = 3;
    public static final int WATER_HORIZONTAL_RADIUS = 6;
    public static final int WATER_VERTICAL_RADIUS = 2;

    public enum Mode {
        NORMALIZED("normalized"),
        SETTLE("settle"),
        STEP("step"),
        SAFE_DROP("safe_drop"),
        SWIM("swim");

        private final String eventName;

        Mode(String eventName) {
            this.eventName = eventName;
        }

        public String eventName() {
            return eventName;
        }
    }

    /**
     * The anchor is the proposed start of the next land route. A swim path
     * includes the original feet cell, a dry path starts at the first waypoint,
     * and a SETTLE plan has no waypoints. Distance is horizontal displacement.
     */
    public record Plan(
        VoxelCell canonicalStart,
        VoxelCell anchor,
        Mode mode,
        List<VoxelCell> path,
        double distance,
        int verticalDelta,
        int examinedCells,
        String reason
    ) {
        public Plan {
            path = path == null ? List.of() : List.copyOf(path);
            reason = reason == null ? "" : reason;
        }
    }

    public record Result(Plan plan, VoxelCell canonicalStart, int examinedCells, String failureReason) {
        public boolean found() {
            return plan != null;
        }

        public boolean recoveryRequired() {
            return found();
        }
    }

    private record SearchNode(VoxelCell cell, List<VoxelCell> path) {
    }

    private record Candidate(VoxelCell anchor, List<VoxelCell> path, Mode mode) {
    }

    private static final VoxelCell[] CARDINALS = {
        new VoxelCell(1, 0, 0),
        new VoxelCell(-1, 0, 0),
        new VoxelCell(0, 0, 1),
        new VoxelCell(0, 0, -1)
    };

    private LocalEgressPlanner() {
    }

    /**
     * Uses the default search budget. An already standable dry start returns
     * no plan and the reason {@code already_standable}. A downstream target
     * breaks ties between equally short paths and may be null.
     */
    public static Result plan(
        LocalEgressPerception perception,
        VoxelCell rawStart,
        double precisePlayerY,
        boolean grounded,
        boolean touchingWater,
        VoxelCell downstreamTarget,
        Set<VoxelCell> excludedAnchors
    ) {
        return plan(
            perception,
            rawStart,
            precisePlayerY,
            grounded,
            touchingWater,
            downstreamTarget,
            excludedAnchors,
            MAX_EXAMINED_CELLS
        );
    }

    /**
     * Clamps the budget to 1–512 candidate checks. At the cap a water search
     * can return the best dry shore already admitted. A dry search that runs
     * out of budget returns {@code examined_budget}.
     */
    public static Result plan(
        LocalEgressPerception perception,
        VoxelCell rawStart,
        double precisePlayerY,
        boolean grounded,
        boolean touchingWater,
        VoxelCell downstreamTarget,
        Set<VoxelCell> excludedAnchors,
        int maxExaminedCells
    ) {
        if (perception == null || rawStart == null || !Double.isFinite(precisePlayerY)
            || !perception.inBounds(rawStart.x(), rawStart.y(), rawStart.z())
            || rawStart.y() >= perception.maxY()) {
            return new Result(null, rawStart, 0, "invalid_request");
        }
        int budget = Math.max(1, Math.min(MAX_EXAMINED_CELLS, maxExaminedCells));
        Set<VoxelCell> excluded = excludedAnchors == null ? Set.of() : excludedAnchors;
        // A solid support under shallow water is not a recovered dry origin. Treating it as
        // already standable hands control back while the survival reflex is still wading.
        if (!touchingWater && perception.isStandable(rawStart.x(), rawStart.y(), rawStart.z())) {
            return new Result(null, rawStart, 1, "already_standable");
        }

        int examined = 1;
        List<Candidate> normalized = new ArrayList<>();
        for (int dy = 1; dy >= -VoxelAStar.MAX_SAFE_DROP && examined < budget; dy--) {
            if (dy == 0) {
                continue;
            }
            examined++;
            VoxelCell candidate = offset(rawStart, 0, dy, 0);
            if (candidate != null && Math.abs(precisePlayerY - candidate.y()) <= 0.25D
                && safeDryAnchor(perception, candidate, excluded)) {
                normalized.add(new Candidate(candidate, List.of(candidate), Mode.NORMALIZED));
            }
        }
        Candidate bestNormalized = best(normalized, rawStart, downstreamTarget);
        if (bestNormalized != null) {
            return success(rawStart, bestNormalized, examined, "same_column_support");
        }

        if (!grounded && !touchingWater) {
            Plan settle = new Plan(
                rawStart,
                rawStart,
                Mode.SETTLE,
                List.of(),
                0.0D,
                0,
                examined,
                "airborne_wait"
            );
            return new Result(settle, rawStart, examined, "");
        }

        return touchingWater
            ? waterPlan(perception, rawStart, downstreamTarget, excluded, budget, examined)
            : dryPlan(perception, rawStart, downstreamTarget, excluded, budget, examined);
    }

    private static Result dryPlan(
        LocalEgressPerception perception,
        VoxelCell rawStart,
        VoxelCell downstreamTarget,
        Set<VoxelCell> excluded,
        int budget,
        int examined
    ) {
        ArrayDeque<SearchNode> queue = new ArrayDeque<>();
        Set<VoxelCell> visited = new HashSet<>();
        List<Candidate> candidates = new ArrayList<>();
        for (VoxelCell delta : CARDINALS) {
            for (int dy = 1; dy >= -VoxelAStar.MAX_SAFE_DROP; dy--) {
                VoxelCell root = offset(rawStart, delta.x(), dy, delta.z());
                if (root == null || !visited.add(root)) {
                    continue;
                }
                if (++examined > budget) {
                    return exhausted(rawStart, budget);
                }
                if (!safeDryAnchor(perception, root, excluded)
                    || !transitionClear(perception, rawStart, root, false)) {
                    continue;
                }
                List<VoxelCell> path = List.of(root);
                queue.addLast(new SearchNode(root, path));
                candidates.add(new Candidate(
                    root,
                    path,
                    root.y() < rawStart.y() ? Mode.SAFE_DROP : Mode.STEP
                ));
            }
        }
        while (!queue.isEmpty() && examined < budget) {
            SearchNode node = queue.removeFirst();
            for (VoxelCell delta : CARDINALS) {
                if (++examined > budget) {
                    return exhausted(rawStart, budget);
                }
                VoxelAStar.Move move = VoxelAStar.resolveTraversalMove(perception, node.cell(), delta);
                VoxelCell next = move.destination();
                if (next == null || !withinHorizontal(rawStart, next, DRY_HORIZONTAL_RADIUS) || !visited.add(next)) {
                    continue;
                }
                List<VoxelCell> path = append(node.path(), next);
                queue.addLast(new SearchNode(next, path));
                if (safeDryAnchor(perception, next, excluded)) {
                    candidates.add(new Candidate(
                        next,
                        path,
                        next.y() < rawStart.y() ? Mode.SAFE_DROP : Mode.STEP
                    ));
                }
            }
        }
        if (!queue.isEmpty() && examined >= budget) {
            return exhausted(rawStart, budget);
        }
        Candidate selected = best(candidates, rawStart, downstreamTarget);
        return selected == null
            ? new Result(null, rawStart, examined, "no_safe_anchor")
            : success(rawStart, selected, examined, "dry_anchor");
    }

    private static Result waterPlan(
        LocalEgressPerception perception,
        VoxelCell rawStart,
        VoxelCell downstreamTarget,
        Set<VoxelCell> excluded,
        int budget,
        int examined
    ) {
        ArrayDeque<SearchNode> queue = new ArrayDeque<>();
        Set<VoxelCell> visited = new HashSet<>();
        List<Candidate> candidates = new ArrayList<>();
        queue.add(new SearchNode(rawStart, List.of(rawStart)));
        visited.add(rawStart);
        while (!queue.isEmpty() && examined < budget) {
            SearchNode node = queue.removeFirst();
            for (VoxelCell delta : CARDINALS) {
                for (int dy = -1; dy <= 1; dy++) {
                    VoxelCell next = offset(node.cell(), delta.x(), dy, delta.z());
                    if (next == null || !withinHorizontal(rawStart, next, WATER_HORIZONTAL_RADIUS)
                        || Math.abs(next.y() - rawStart.y()) > WATER_VERTICAL_RADIUS
                        || !visited.add(next)) {
                        continue;
                    }
                    examined++;
                    if (examined > budget) {
                        return boundedWaterResult(candidates, rawStart, downstreamTarget, budget);
                    }
                    boolean shore = safeDryAnchor(perception, next, excluded);
                    if (!shore && (!waterBodyCell(perception, next) || adjacentLava(perception, next))) {
                        continue;
                    }
                    if (!transitionClear(perception, node.cell(), next, true)) {
                        // Another approach to the same cell can have different headroom.
                        visited.remove(next);
                        continue;
                    }
                    if (shore) {
                        candidates.add(new Candidate(next, append(node.path(), next), Mode.SWIM));
                        continue;
                    }
                    queue.addLast(new SearchNode(next, append(node.path(), next)));
                }
            }
        }
        if (!queue.isEmpty() && examined >= budget) {
            return boundedWaterResult(candidates, rawStart, downstreamTarget, budget);
        }
        Candidate selected = best(candidates, rawStart, downstreamTarget);
        return selected == null
            ? new Result(null, rawStart, examined, "water_without_dry_exit")
            : success(rawStart, selected, examined, "connected_dry_shore");
    }

    private static Result boundedWaterResult(
        List<Candidate> candidates,
        VoxelCell rawStart,
        VoxelCell downstreamTarget,
        int budget
    ) {
        // The cap bounds further search, not the validity of paths already admitted.
        // Rank only examined candidates using the same comparator as a complete search.
        Candidate selected = best(candidates, rawStart, downstreamTarget);
        return selected == null
            ? exhausted(rawStart, budget)
            : success(rawStart, selected, budget, "connected_dry_shore_bounded");
    }

    // Ordinary A* checks clearance from standable cells. Recovery also starts
    // from water or unstable support, where that precondition does not hold.
    private static boolean transitionClear(
        LocalEgressPerception perception, VoxelCell from, VoxelCell to, boolean swimming
    ) {
        if (to.y() > from.y()) {
            return bodyClear(perception, from.x(), to.y() + 1, from.z(), swimming);
        }
        // The landing check covered the destination feet and head. During a
        // drop the rest of the column up to the previous head must be clear.
        for (int y = from.y() + 1; y > to.y() + 1; y--) {
            if (!bodyClear(perception, to.x(), y, to.z(), swimming)) {
                return false;
            }
        }
        return true;
    }

    private static boolean bodyClear(LocalEgressPerception perception, int x, int y, int z, boolean swimming) {
        return perception.inBounds(x, y, z) && !perception.isSolid(x, y, z)
            && !perception.isLava(x, y, z)
            && (!perception.isHazard(x, y, z) || (swimming && perception.isWater(x, y, z)));
    }

    private static boolean waterBodyCell(LocalEgressPerception perception, VoxelCell cell) {
        if (cell.y() >= perception.maxY()
            || !bodyClear(perception, cell.x(), cell.y(), cell.z(), true)
            || !bodyClear(perception, cell.x(), cell.y() + 1, cell.z(), true)) {
            return false;
        }
        return perception.isWater(cell.x(), cell.y(), cell.z())
            || (cell.y() > perception.minY() && perception.isWater(cell.x(), cell.y() - 1, cell.z()))
            || perception.isWater(cell.x(), cell.y() + 1, cell.z());
    }

    private static boolean safeDryAnchor(
        LocalEgressPerception perception,
        VoxelCell anchor,
        Set<VoxelCell> excluded
    ) {
        return anchor != null
            && !excluded.contains(anchor)
            && perception.isStandable(anchor.x(), anchor.y(), anchor.z())
            && !perception.isWater(anchor.x(), anchor.y(), anchor.z())
            && !perception.isWater(anchor.x(), anchor.y() + 1, anchor.z())
            && !perception.isLava(anchor.x(), anchor.y() - 1, anchor.z())
            && !perception.isLava(anchor.x(), anchor.y(), anchor.z())
            && !perception.isLava(anchor.x(), anchor.y() + 1, anchor.z())
            && !adjacentLava(perception, anchor)
            && hasSafeEgress(perception, anchor);
    }

    private static boolean hasSafeEgress(LocalEgressPerception perception, VoxelCell anchor) {
        for (VoxelCell delta : CARDINALS) {
            if (VoxelAStar.resolveTraversalMove(perception, anchor, delta).destination() != null) {
                return true;
            }
        }
        return false;
    }

    private static boolean adjacentLava(LocalEgressPerception perception, VoxelCell cell) {
        for (VoxelCell delta : CARDINALS) {
            for (int dy = -1; dy <= 1; dy++) {
                VoxelCell next = offset(cell, delta.x(), dy, delta.z());
                if (next != null && perception.inBounds(next.x(), next.y(), next.z())
                    && perception.isLava(next.x(), next.y(), next.z())) {
                    return true;
                }
            }
        }
        return false;
    }

    private static Candidate best(List<Candidate> candidates, VoxelCell rawStart, VoxelCell downstreamTarget) {
        return candidates.stream().min(
            Comparator.comparingInt((Candidate candidate) -> candidate.mode() == Mode.NORMALIZED ? 0 : 1)
                .thenComparingInt(candidate -> candidate.path().size())
                .thenComparingDouble(candidate -> downstreamDistanceSquared(candidate.anchor(), downstreamTarget))
                .thenComparingInt(candidate -> Math.abs(candidate.anchor().y() - rawStart.y()))
                .thenComparingInt(candidate -> candidate.anchor().y())
                .thenComparingInt(candidate -> candidate.anchor().z())
                .thenComparingInt(candidate -> candidate.anchor().x())
        ).orElse(null);
    }

    private static Result success(VoxelCell rawStart, Candidate candidate, int examined, String reason) {
        VoxelCell anchor = candidate.anchor();
        double distance = Math.hypot(anchor.x() - rawStart.x(), anchor.z() - rawStart.z());
        Plan plan = new Plan(
            anchor,
            anchor,
            candidate.mode(),
            candidate.path(),
            distance,
            anchor.y() - rawStart.y(),
            examined,
            reason
        );
        return new Result(plan, anchor, examined, "");
    }

    private static Result exhausted(VoxelCell rawStart, int budget) {
        return new Result(null, rawStart, budget, "examined_budget");
    }

    // An edge coordinate must not wrap around to the opposite side of the grid.
    private static VoxelCell offset(VoxelCell cell, int dx, int dy, int dz) {
        long x = (long) cell.x() + dx;
        long y = (long) cell.y() + dy;
        long z = (long) cell.z() + dz;
        return x == (int) x && y == (int) y && z == (int) z
            ? new VoxelCell((int) x, (int) y, (int) z) : null;
    }

    private static boolean withinHorizontal(VoxelCell origin, VoxelCell cell, int radius) {
        return Math.abs(cell.x() - origin.x()) <= radius && Math.abs(cell.z() - origin.z()) <= radius;
    }

    private static double downstreamDistanceSquared(VoxelCell cell, VoxelCell downstreamTarget) {
        if (downstreamTarget == null) {
            return 0.0D;
        }
        double dx = (double) cell.x() - downstreamTarget.x();
        double dz = (double) cell.z() - downstreamTarget.z();
        return dx * dx + dz * dz;
    }

    private static List<VoxelCell> append(List<VoxelCell> path, VoxelCell next) {
        List<VoxelCell> copy = new ArrayList<>(path.size() + 1);
        copy.addAll(path);
        copy.add(next);
        return List.copyOf(copy);
    }
}
