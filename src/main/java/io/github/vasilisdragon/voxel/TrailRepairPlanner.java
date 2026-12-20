// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import java.util.ArrayDeque;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;
import java.util.function.Predicate;

/**
 * Bounded repairs to a recorded walking trail. A connector includes both endpoints.
 * Keep the input grid and trail stable during the search. The caller verifies and
 * applies the repair and owns any route revisions or deadlines.
 */
public final class TrailRepairPlanner {
    public static final int MAX_HORIZONTAL_MANHATTAN = 4;
    public static final int MAX_VERTICAL_DIFFERENCE = 2;
    public static final int MAX_REJOIN_INDICES = 8;
    public static final int MAX_EXPANDED_CELLS = 128;
    public static final int MAX_CONNECTOR_CELLS = 8;

    private static final VoxelCell[] DIRECTIONS = {
        new VoxelCell(0, 0, -1), new VoxelCell(1, 0, 0),
        new VoxelCell(0, 0, 1), new VoxelCell(-1, 0, 0)
    };

    private TrailRepairPlanner() {}

    /** The rejoin index is zero-based, or -1 for gap fills and failures. */
    public record Result(List<VoxelCell> connector, int rejoinIndex, int skippedCells,
                         String failureReason, int expandedCells) {
        public Result {
            connector = List.copyOf(connector);
        }

        public boolean found() {
            return !connector.isEmpty();
        }

        public VoxelCell rejoinWaypoint() {
            return rejoinIndex < 0 ? null : connector.getLast();
        }
    }

    /** Connect the last observation to the current feet without crossing the recorded trail. */
    public static Result fillGap(LocalEgressPerception world, VoxelCell start, VoxelCell goal,
                                 List<VoxelCell> trail) {
        return fillGap(world, start, goal, trail, MAX_EXPANDED_CELLS);
    }

    public static Result fillGap(LocalEgressPerception world, VoxelCell start, VoxelCell goal,
                                 List<VoxelCell> trail, int maxExpandedCells) {
        if (!inGrid(world, start) || !inGrid(world, goal) || !nearby(start, goal)) {
            return failure("gap_out_of_bounds", 0);
        }
        if (!safeCell(world, start)) return failure("start_blocked", 0);
        if (!safeCell(world, goal)) return failure("goal_blocked", 0);
        Set<VoxelCell> excluded = trail == null ? new HashSet<>() : new HashSet<>(trail);
        excluded.remove(start);
        if (excluded.contains(goal)) return failure("existing_route_intersection", 0);
        return search(world, start, excluded, Map.of(goal, -1), -1, maxExpandedCells, null);
    }

    /** Bypass a waypoint, preferring the earliest reachable rejoin ahead of it. */
    public static Result rejoin(LocalEgressPerception world, List<VoxelCell> route, int blockedIndex) {
        return rejoin(world, route, blockedIndex, null, MAX_EXPANDED_CELLS);
    }

    /**
     * The optional predicate can veto any support, feet or head block along the detour.
     * The default only checks known neighbors for lava. Veto boundary blocks to require
     * a complete ring of neighboring columns.
     */
    public static Result rejoin(LocalEgressPerception world, List<VoxelCell> route, int blockedIndex,
                                Predicate<VoxelCell> protectedBlock) {
        return rejoin(world, route, blockedIndex, protectedBlock, MAX_EXPANDED_CELLS);
    }

    public static Result rejoin(LocalEgressPerception world, List<VoxelCell> route, int blockedIndex,
                                Predicate<VoxelCell> protectedBlock, int maxExpandedCells) {
        if (world == null || route == null || blockedIndex <= 0 || blockedIndex >= route.size()) {
            return failure("no_forward_rejoin", 0);
        }
        VoxelCell start = route.get(blockedIndex - 1);
        if (!safeCell(world, start, protectedBlock)) return failure("start_blocked", 0);

        // A later occurrence of a blocked or already traversed cell is still off limits.
        Set<VoxelCell> excluded = new HashSet<>(route.subList(0, blockedIndex + 1));
        Map<VoxelCell, Integer> goals = new HashMap<>();
        int count = Math.min(route.size() - 1 - blockedIndex, MAX_REJOIN_INDICES);
        for (int offset = 1; offset <= count; offset++) {
            int index = blockedIndex + offset;
            VoxelCell goal = route.get(index);
            if (goal != null && !excluded.contains(goal) && nearby(start, goal)
                && safeCell(world, goal, protectedBlock)) {
                goals.putIfAbsent(goal, index);
            }
        }
        if (goals.isEmpty()) return failure("no_forward_rejoin", 0);
        // Rejoin cells terminate a connector. It cannot pass through them to reach another goal.
        excluded.addAll(route.subList(blockedIndex + 1, route.size()));
        excluded.remove(start);
        excluded.removeAll(goals.keySet());
        return search(world, start, excluded, goals, blockedIndex, maxExpandedCells, protectedBlock);
    }

    private static Result search(LocalEgressPerception world, VoxelCell start, Set<VoxelCell> excluded,
                                 Map<VoxelCell, Integer> goals, int blockedIndex, int maxExpandedCells,
                                 Predicate<VoxelCell> protectedBlock) {
        int budget = Math.min(MAX_EXPANDED_CELLS, maxExpandedCells);
        int earliest = goals.values().stream().min(Integer::compareTo).orElseThrow();
        PriorityQueue<Node> open = new PriorityQueue<>(Comparator.comparingLong(Node::estimate)
            .thenComparingInt(Node::steps)
            .thenComparingInt(n -> n.cell().y())
            .thenComparingInt(n -> n.cell().z())
            .thenComparingInt(n -> n.cell().x()));
        Map<VoxelCell, Integer> costs = new HashMap<>();
        costs.put(start, 0);
        open.add(new Node(start, null, 0, estimate(start, goals.keySet())));
        int expanded = 0;
        boolean intersected = false;
        boolean tooLong = false;
        Node best = null;

        while (!open.isEmpty()) {
            Node node = open.remove();
            VoxelCell cell = node.cell();
            if (node.steps() != costs.get(cell)) continue;
            if (expanded >= budget) return failure("expanded_budget", expanded);
            expanded++;
            Integer index = goals.get(cell);
            if (index != null) {
                // The first pop of each goal is its shortest path. A later waypoint
                // cannot win until every earlier candidate has been ruled out.
                if (best == null || index < goals.get(best.cell())) best = node;
                if (index == earliest) break;
                continue;
            }
            for (VoxelCell direction : DIRECTIONS) {
                VoxelCell next = VoxelAStar.resolveTraversalMove(world, cell, direction).destination();
                if (!safeCell(world, next, protectedBlock)) continue;
                if (excluded.contains(next)) {
                    if (blockedIndex == -1 || !cell.equals(start)) intersected = true;
                    continue;
                }
                int steps = node.steps() + 1;
                if (steps >= costs.getOrDefault(next, Integer.MAX_VALUE) || !canReturn(world, cell, next)) {
                    continue;
                }
                if (steps >= MAX_CONNECTOR_CELLS) {
                    tooLong = true;
                    continue;
                }
                costs.put(next, steps);
                open.add(new Node(next, node, steps, steps + estimate(next, goals.keySet())));
            }
        }
        if (best != null) {
            int index = goals.get(best.cell());
            ArrayDeque<VoxelCell> cells = new ArrayDeque<>();
            for (Node n = best; n != null; n = n.parent()) cells.addFirst(n.cell());
            return new Result(List.copyOf(cells), index, index - blockedIndex, "", expanded);
        }
        if (intersected) {
            return failure(blockedIndex == -1 ? "existing_route_intersection" : "trail_intersection", expanded);
        }
        return failure(tooLong ? "route_cell_limit" : "no_safe_connector", expanded);
    }

    /** Check a dry, standable column and its known cardinal neighbors for lava. */
    public static boolean safeCell(LocalEgressPerception world, VoxelCell cell) {
        return safeCell(world, cell, null);
    }

    private static boolean safeCell(LocalEgressPerception world, VoxelCell cell, Predicate<VoxelCell> blocked) {
        if (!inGrid(world, cell) || !world.isStandable(cell.x(), cell.y(), cell.z())) return false;
        for (int dy = -1; dy <= 1; dy++) {
            int y = cell.y() + dy;
            if (world.isWater(cell.x(), y, cell.z()) || world.isLava(cell.x(), y, cell.z())
                || (blocked != null && blocked.test(new VoxelCell(cell.x(), y, cell.z())))) return false;
            for (VoxelCell d : DIRECTIONS) {
                long x = (long) cell.x() + d.x();
                long z = (long) cell.z() + d.z();
                if ((int) x == x && (int) z == z && world.inBounds((int) x, y, (int) z)
                    && world.isLava((int) x, y, (int) z)) return false;
            }
        }
        return true;
    }

    /** Check movement geometry in both directions. Check terrain policy separately with safeCell. */
    public static boolean reversibleStep(VoxelPerception world, VoxelCell from, VoxelCell to) {
        if (world == null || from == null || to == null || horizontal(from, to) != 1) return false;
        VoxelCell delta = new VoxelCell(to.x() - from.x(), 0, to.z() - from.z());
        return to.equals(VoxelAStar.resolveTraversalMove(world, from, delta).destination())
            && canReturn(world, from, to);
    }

    private static boolean canReturn(VoxelPerception world, VoxelCell from, VoxelCell to) {
        if (Math.abs((long) to.y() - from.y()) > 1) return false;
        VoxelCell reverse = new VoxelCell(from.x() - to.x(), 0, from.z() - to.z());
        return from.equals(VoxelAStar.resolveTraversalMove(world, to, reverse).destination());
    }

    private static boolean inGrid(VoxelPerception world, VoxelCell cell) {
        return world != null && cell != null && cell.y() > world.minY() && cell.y() < world.maxY()
            && world.inBounds(cell.x(), cell.y() - 1, cell.z())
            && world.inBounds(cell.x(), cell.y(), cell.z())
            && world.inBounds(cell.x(), cell.y() + 1, cell.z());
    }

    private static boolean nearby(VoxelCell start, VoxelCell goal) {
        return horizontal(start, goal) <= MAX_HORIZONTAL_MANHATTAN
            && Math.abs((long) start.y() - goal.y()) <= MAX_VERTICAL_DIFFERENCE;
    }

    private static long horizontal(VoxelCell a, VoxelCell b) {
        return Math.abs((long) a.x() - b.x()) + Math.abs((long) a.z() - b.z());
    }

    private static long estimate(VoxelCell cell, Set<VoxelCell> goals) {
        long min = Long.MAX_VALUE;
        for (VoxelCell goal : goals) {
            // A single edge can change both horizontal position and elevation.
            min = Math.min(min, Math.max(horizontal(cell, goal), Math.abs((long) cell.y() - goal.y())));
        }
        return min;
    }

    private static Result failure(String reason, int expanded) {
        return new Result(List.of(), -1, 0, reason, expanded);
    }

    private record Node(VoxelCell cell, Node parent, int steps, long estimate) {}
}
