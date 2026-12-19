// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.PriorityQueue;
import java.util.Set;

public final class ExploreFrontierPlanner {
    public static final int MAX_EXPANDED_CELLS = 2_048;
    public static final double MIN_PROGRESS_BLOCKS = 2.0D;
    private static final VoxelCell[] NEIGHBORS = {
        new VoxelCell(1, 0, 0),
        new VoxelCell(-1, 0, 0),
        new VoxelCell(0, 0, 1),
        new VoxelCell(0, 0, -1)
    };

    private ExploreFrontierPlanner() {
    }

    public static Result plan(VoxelPerception perception, VoxelCell start, double targetX, double targetZ) {
        return plan(perception, start, targetX, targetZ, MAX_EXPANDED_CELLS, Set.of());
    }

    public static Result plan(
        VoxelPerception perception,
        VoxelCell start,
        double targetX,
        double targetZ,
        Set<DirectedTransition> excludedTransitions
    ) {
        return plan(
            perception,
            start,
            targetX,
            targetZ,
            MAX_EXPANDED_CELLS,
            excludedTransitions
        );
    }

    public static Result plan(
        VoxelPerception perception,
        VoxelCell start,
        double targetX,
        double targetZ,
        int maxExpandedCells
    ) {
        return plan(perception, start, targetX, targetZ, maxExpandedCells, Set.of());
    }

    public static Result plan(
        VoxelPerception perception,
        VoxelCell start,
        double targetX,
        double targetZ,
        int maxExpandedCells,
        Set<DirectedTransition> excludedTransitions
    ) {
        double startDistance = horizontalDistance(start, targetX, targetZ);
        if (perception == null || start == null || !Double.isFinite(targetX) || !Double.isFinite(targetZ)) {
            return new Result(null, "invalid_request", 0, startDistance);
        }
        if (!perception.isStandable(start.x(), start.y(), start.z())) {
            return new Result(null, "start_unstandable", 0, startDistance);
        }

        Set<DirectedTransition> exclusions = excludedTransitions == null
            ? Set.of()
            : Set.copyOf(excludedTransitions);
        int budget = Math.max(1, Math.min(MAX_EXPANDED_CELLS, maxExpandedCells));
        PriorityQueue<Node> open = new PriorityQueue<>(
            Comparator.comparingDouble((Node node) -> horizontalDistance(node.cell(), targetX, targetZ))
                .thenComparingInt(Node::cost)
                .thenComparingInt(node -> Math.abs(node.cell().y() - start.y()))
                .thenComparingInt(node -> node.cell().y())
                .thenComparingInt(node -> node.cell().z())
                .thenComparingInt(node -> node.cell().x())
        );
        Map<VoxelCell, VoxelCell> cameFrom = new HashMap<>();
        Map<VoxelCell, Integer> bestCost = new HashMap<>();
        Set<VoxelCell> closed = new HashSet<>();
        List<Candidate> candidates = new ArrayList<>();
        bestCost.put(start, 0);
        open.add(new Node(start, 0));

        while (!open.isEmpty() && closed.size() < budget) {
            Node node = open.poll();
            VoxelCell cell = node.cell();
            if (!closed.add(cell)) {
                continue;
            }
            double remainingDistance = horizontalDistance(cell, targetX, targetZ);
            if (!cell.equals(start) && startDistance - remainingDistance >= MIN_PROGRESS_BLOCKS) {
                candidates.add(new Candidate(
                    cell,
                    node.cost(),
                    Math.abs(cell.y() - start.y()),
                    remainingDistance
                ));
            }
            for (VoxelCell delta : NEIGHBORS) {
                VoxelAStar.Move move = VoxelAStar.resolveTraversalMove(perception, cell, delta);
                VoxelCell next = move.destination();
                if (next == null || closed.contains(next)) {
                    continue;
                }
                if (exclusions.contains(new DirectedTransition(cell, next))) {
                    continue;
                }
                int cost = node.cost() + move.cost();
                if (cost >= bestCost.getOrDefault(next, Integer.MAX_VALUE)) {
                    continue;
                }
                bestCost.put(next, cost);
                cameFrom.put(next, cell);
                open.add(new Node(next, cost));
            }
        }

        if (candidates.isEmpty()) {
            String reason = open.isEmpty() ? "no_progress_frontier" : "expanded_budget";
            return new Result(null, reason, closed.size(), startDistance);
        }
        Candidate chosen = candidates.stream().min(
            Comparator.comparingDouble(Candidate::remainingDistance)
                .thenComparingInt(Candidate::routeCost)
                .thenComparingInt(Candidate::verticalDisplacement)
                .thenComparingInt(candidate -> candidate.cell().y())
                .thenComparingInt(candidate -> candidate.cell().z())
                .thenComparingInt(candidate -> candidate.cell().x())
        ).orElseThrow();
        List<VoxelCell> route = reconstruct(cameFrom, start, chosen.cell());
        Plan plan = new Plan(
            chosen.cell(),
            route,
            "reachable_frontier",
            closed.size(),
            startDistance,
            chosen.remainingDistance()
        );
        return new Result(plan, "", closed.size(), startDistance);
    }

    private static double horizontalDistance(VoxelCell cell, double targetX, double targetZ) {
        if (cell == null || !Double.isFinite(targetX) || !Double.isFinite(targetZ)) {
            return Double.POSITIVE_INFINITY;
        }
        return Math.hypot((cell.x() + 0.5D) - targetX, (cell.z() + 0.5D) - targetZ);
    }

    private static List<VoxelCell> reconstruct(
        Map<VoxelCell, VoxelCell> cameFrom,
        VoxelCell start,
        VoxelCell frontier
    ) {
        ArrayDeque<VoxelCell> reversed = new ArrayDeque<>();
        VoxelCell cursor = frontier;
        reversed.addFirst(cursor);
        while (!cursor.equals(start)) {
            cursor = cameFrom.get(cursor);
            if (cursor == null) {
                return List.of();
            }
            reversed.addFirst(cursor);
        }
        return List.copyOf(reversed);
    }

    public record Plan(
        VoxelCell frontier,
        List<VoxelCell> route,
        String reason,
        int expandedNodes,
        double startDistance,
        double remainingDistance
    ) {
        public Plan {
            route = List.copyOf(route);
        }

        public double netProgress() {
            return startDistance - remainingDistance;
        }

        public int verticalDelta() {
            return route.isEmpty() ? 0 : frontier.y() - route.getFirst().y();
        }
    }

    public record Result(Plan plan, String failureReason, int expandedNodes, double startDistance) {
        public boolean found() {
            return plan != null && !plan.route().isEmpty();
        }
    }

    public record DirectedTransition(VoxelCell from, VoxelCell to) {
        public DirectedTransition {
            Objects.requireNonNull(from, "from");
            Objects.requireNonNull(to, "to");
        }
    }

    private record Node(VoxelCell cell, int cost) {
    }

    private record Candidate(
        VoxelCell cell,
        int routeCost,
        int verticalDisplacement,
        double remainingDistance
    ) {
    }
}
