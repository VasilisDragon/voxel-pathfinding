# Voxel pathfinding

A Java 21 library for finding routes across ledges, stairs, pits and overhangs.
Give it a bounded grid of solid and hazardous cells. It returns a route, or a
sequence of moves and block placements if you allow building. The JAR has no
runtime dependencies beyond Java.

I built this planner for [Cairn](https://github.com/VasilisDragon/cairn). After
seeing other people experiment with the project, I wanted to make it easy to
try the navigation ideas without setting up a Minecraft client.

## Try the overhang example

Download the [library JAR](https://github.com/VasilisDragon/voxel-pathfinding/releases/download/v0.4.0/voxel-pathfinding-0.4.0.jar)
and [FindPath.java](https://raw.githubusercontent.com/VasilisDragon/voxel-pathfinding/v0.4.0/examples/FindPath.java)
into the same directory. With JDK 21, run

```sh
java -cp voxel-pathfinding-0.4.0.jar FindPath.java
```

The first room has a one-move drop. In the second, a single ceiling block
leaves enough space to stand at the goal but clips your head as you enter.
The planner takes three moves around the back. [The example](examples/FindPath.java)
defines both rooms in a few lines and checks the paths.

## Find a shore with a way out

The nearest dry square can leave you stranded. In [FindShore.java](https://raw.githubusercontent.com/VasilisDragon/voxel-pathfinding/v0.4.0/examples/FindShore.java)
the planner skips a one-cell island and chooses a farther bank with room to walk onward.
Save the example beside the JAR and run

```sh
java -cp voxel-pathfinding-0.4.0.jar FindShore.java
```

Implement [LocalEgressPerception](src/main/java/io/github/vasilisdragon/voxel/LocalEgressPerception.java)
to distinguish water from lava. Mark both liquids as hazardous for land traversal.
Pass the current feet cell, precise Y, grounded and water flags, an optional
downstream target and any previously rejected exits.

```java
var result = LocalEgressPlanner.plan(world, feet, y, grounded, touchingWater, target, Set.of());
```

Check `result.found()` first. The reason `already_standable` means land routing
can start immediately. A `SETTLE` plan means wait and sample again. Other plans
give a proposed exit in `anchor()` and waypoints in `path()`. The search examines
at most 512 cells. A swim can return a verified candidate found before the limit.
The caller controls movement and confirms a stable landing before resuming.

## Repair a trail you need to walk back

A missing floor block can break a recorded return route. A one-way drop
might get you past the gap and leave you stranded on the way back.
[RepairTrail.java](https://raw.githubusercontent.com/VasilisDragon/voxel-pathfinding/v0.4.0/examples/RepairTrail.java)
takes a side walkway and rejoins at index 2. Save it beside the JAR and run

```sh
java -cp voxel-pathfinding-0.4.0.jar RepairTrail.java
```

Use [TrailRepairPlanner](src/main/java/io/github/vasilisdragon/voxel/TrailRepairPlanner.java)
with the same `LocalEgressPerception` grid as the shore example.

```java
var gap = TrailRepairPlanner.fillGap(world, lastRecorded, feet, trail);
var detour = TrailRepairPlanner.rejoin(world, route, blockedIndex, protectedBlocks::contains);
```

* **Missed observations.** A gap fill avoids every recorded trail cell
  except the starting cell. Append the connector after dropping its first cell.
* **Blocked waypoint.** Supply the zero-based index of the blockage. The
  search starts one cell earlier and considers the next eight waypoints.
  It prefers the earliest reachable rejoin, then the shortest walk to it.
  Repeated cells in the prefix or at the blockage stay off limits.
  Replace the section from `blockedIndex - 1` through `rejoinIndex()`
  inclusive with `connector()`. The example shows this splice.
* **Terrain.** Both searches require dry footing and check each step in
  both directions. They reject lava in the standing column or its known
  cardinal neighbors. The optional rejoin predicate can veto support, feet
  or head blocks. To require visible neighbors on a rectangular mining
  grid, veto the boundary with `c -> c.x() == world.minX() || c.x() == world.maxX()
  || c.z() == world.minZ() || c.z() == world.maxZ()`.

Endpoints must be within four horizontal Manhattan steps and two levels.
The search expands at most 128 cells and returns at most eight cells,
including both endpoints. Pass a final integer to lower the expansion
limit. Zero or less allows no search. For a rejoin without protected blocks,
pass `null` before the limit.
If `found()` is false, inspect `failureReason()` and `expandedCells()`.
Budget exhaustion returns no partial path. Confirm the route is still
current before applying the result. The planner never changes your trail.

## Use your own world

Implement [VoxelPerception](src/main/java/io/github/vasilisdragon/voxel/VoxelPerception.java)
with six inclusive integer bounds and two queries, `isSolid(x, y, z)` and
`isHazard(x, y, z)`. Keep the grid stable for the duration of each call.
Y increases upward. A `VoxelCell` marks the feet, with clear space for the
head one cell above and solid support one cell below. All three cells must
be in bounds and free of hazards.

```java
import io.github.vasilisdragon.voxel.*;

class Routes {
    static void find(VoxelPerception world, VoxelCell start, VoxelCell goal) {
        var result = VoxelAStar.diagnose(world, start, goal);
        if (result.routeFound()) {
            System.out.println(result.route());
        } else {
            System.out.println(result.failureReason());
            System.out.println(result.rejectionCounts());
        }
    }
}
```

* **Walking.** `VoxelAStar.route(world, start, goal)` returns both endpoints
  or an empty list on failure. Each move advances one column along X or Z
  and can climb one cell or drop up to three. The search checks headroom
  during the move. The horizontal Manhattan estimate counts a forward step
  and its height change as one move.
* **Checking one move.** Use `VoxelAStar.resolveTraversalMove(world, start, new VoxelCell(1, 0, 0))`
  to check the next column to the east without planning a whole route.
  Supply a unit direction along X or Z with zero Y. The planner selects the
  landing height. Check `move.destination()` before moving. A null destination
  means the move failed, and `move.reason()` explains why. You can use this
  to recheck the next step after a terrain change.
* **Building.** `ConstructiveVoxelAStar.route(world, start, goal, new AgentBuildCapability(2))`
  allows up to two placements. Budgets range from 0 to 16. Inspect
  `steps()` for the order of moves and placements. A walk, step or drop
  costs 1. A bridge or pillar costs 2 and spends one block. The input grid
  stays unchanged.
* **Pickup.** `CollectTarget3DPlanner.chooseTarget(world, start, x, y, z)`
  prefers the nearest reachable cell to an item. `ConstructiveCollectPlanner`
  takes a build capability as its last argument and prioritizes route cost.
  Each returns a null `cell()` and a reason if no target was found.
* **Exploration.** `ExploreFrontierPlanner.plan(world, start, x, z)` looks
  for at least two blocks of horizontal progress toward a target, even one
  outside the grid. The default search expands at most 2,048 cells.

Use a local window of known terrain. The walking and building searches may
explore the whole window. The building search keeps one history per position
and remaining block count, so it can miss alternatives that depend on earlier
placements. Treat its plans as candidates. Your application handles execution,
physics and changes to the world.

## Build and test

```sh
git clone https://github.com/VasilisDragon/voxel-pathfinding.git
cd voxel-pathfinding
./gradlew clean build
```

On Windows use `.\gradlew.bat`. The wrapper downloads Gradle on first use.
The build runs all three examples against the finished JAR, checks generated worlds
against breadth-first search and Dijkstra, and replays two recorded Cairn
voxel snapshots offline. JUnit and Gson are test dependencies only.

For a second Gradle project on the same machine, run
`./gradlew publishToMavenLocal` here first. Then add the following to the
other project's `build.gradle`.

```groovy
repositories { mavenLocal() }
dependencies { implementation 'io.github.vasilisdragon:voxel-pathfinding:0.4.0' }
```

## Origin and license

Extracted and adapted from [Cairn's Fabric client](https://github.com/VasilisDragon/cairn/tree/c7dea4fcea2e0fe3f811f5de9004a343b96c4271/fabric-client)
by VasilisDragon. This edition includes the [clearance fix](https://github.com/VasilisDragon/cairn/commit/bbf4c5e5a742c0fbd3874ed0e9f01ef06447473d),
a standalone API, a revised search estimate and a bounded pickup search.
The repair search combines [Cairn’s mining and surface return planners](https://github.com/VasilisDragon/cairn/tree/c58fb6cb310c2563a85c78222e1730f72c07e2c4/fabric-client/src/main/java/com/mcbot/fabricclient).
Released under [AGPL-3.0-only](LICENSE).
