// SPDX-License-Identifier: AGPL-3.0-only
package io.github.vasilisdragon.voxel;

import com.google.gson.Gson;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * A captured, replayable 3-D voxel perception plus the A* outcome.
 *
 * <p>Stores only what {@link VoxelAStar} can observe: solid/hazard answers over a bounded voxel box.
 * Replaying those answers reproduces the route result because A* is pure over {@link VoxelPerception}.
 */
final class Nav3DRecording {
    int minX;
    int maxX;
    int minY;
    int maxY;
    int minZ;
    int maxZ;
    int startX;
    int startY;
    int startZ;
    int goalX;
    int goalY;
    int goalZ;
    Double targetX;
    Double targetY;
    Double targetZ;
    Set<String> solid = new LinkedHashSet<>();
    Set<String> hazard = new LinkedHashSet<>();
    boolean liveRouteFound;
    int liveRouteLength;
    String liveFailureReason = "";

    static String cellKey(int x, int y, int z) {
        return x + "," + y + "," + z;
    }

    VoxelCell start() {
        return new VoxelCell(startX, startY, startZ);
    }

    VoxelCell goal() {
        return new VoxelCell(goalX, goalY, goalZ);
    }

    VoxelPerception toPerception() {
        return new Replayed(this);
    }

    CollectTarget3DPlanner.TargetPlan reproduceCollectTarget() {
        if (targetX == null || targetY == null || targetZ == null) {
            return new CollectTarget3DPlanner.TargetPlan(null, List.of(), "missing_collect_target");
        }
        return CollectTarget3DPlanner.chooseTarget(toPerception(), start(), targetX, targetY, targetZ);
    }

    boolean reproducesLiveCollectOutcome() {
        CollectTarget3DPlanner.TargetPlan plan = reproduceCollectTarget();
        return (plan.cell() != null) == liveRouteFound
            && plan.route().size() == liveRouteLength
            && plan.reason().equals(liveFailureReason);
    }

    String summary() {
        int cells = (maxX - minX + 1) * (maxY - minY + 1) * (maxZ - minZ + 1);
        return "bounds=[" + minX + "," + maxX + "]x[" + minY + "," + maxY + "]x[" + minZ + "," + maxZ + "]"
            + " cells=" + cells + " solid=" + solid.size() + " hazard=" + hazard.size()
            + " start=" + start() + " goal=" + goal()
            + " liveRouteFound=" + liveRouteFound + " liveReason=" + liveFailureReason;
    }

    static Nav3DRecording fromJson(String json) {
        return new Gson().fromJson(json, Nav3DRecording.class);
    }

    private static final class Replayed implements VoxelPerception {
        private final Nav3DRecording recording;

        Replayed(Nav3DRecording recording) {
            this.recording = recording;
        }

        @Override
        public int minX() {
            return recording.minX;
        }

        @Override
        public int maxX() {
            return recording.maxX;
        }

        @Override
        public int minY() {
            return recording.minY;
        }

        @Override
        public int maxY() {
            return recording.maxY;
        }

        @Override
        public int minZ() {
            return recording.minZ;
        }

        @Override
        public int maxZ() {
            return recording.maxZ;
        }

        @Override
        public boolean isSolid(int x, int y, int z) {
            return !inBounds(x, y, z) || recording.solid.contains(cellKey(x, y, z));
        }

        @Override
        public boolean isHazard(int x, int y, int z) {
            return !inBounds(x, y, z) || recording.hazard.contains(cellKey(x, y, z));
        }
    }
}
