# Simulation

`TrajectoryEnvelopeCoordinatorSimulation`
(`coordination_oru/simulation2D/trajectory_envelope_coordinator_simulation.py`)
is the coordinator wired to simulated robots: each dispatched mission gets a
`TrajectoryEnvelopeTrackerRK4`, and time is the wall clock.

## Lifecycle

```python
tec = TrajectoryEnvelopeCoordinatorSimulation(
    CONTROL_PERIOD=20,          # ms between coordination cycles (paper's T)
    MAX_VELOCITY=10.0,          # defaults for robots that don't set their own
    MAX_ACCELERATION=1.0,
)
tec.setupSolver()

tec.setFootprint(1, *coords)            # else a default AGV-ish footprint
tec.setRobotMaxVelocity(1, 0.5)         # optional per-robot kinodynamics
tec.placeRobot(1, Pose(x, y, theta))    # robot exists, parked

await tec.startInference()              # coordination loop starts
tec.addMissions(Mission(1, path))       # dispatched next cycle (if robot idle)
...
await tec.stopInference()
```

`addMissions` returns `False` if any target robot is not idle — dispatching
is explicitly the caller's job (see `examples/dynamic_missions.py` for a
dynamic dispatcher). Consecutive missions for one robot in a single call are
concatenated into one envelope with a stopping point between them.

## The RK4 tracker

`TrajectoryEnvelopeTrackerRK4` integrates a trapezoidal velocity profile
along the path (RK4, faithful numeric port of the Java tracker) and honours
critical points exactly: it decelerates so velocity reaches zero *at* the
critical point index, and resumes when the coordinator lifts or advances it.
This is what makes simulated coordination kinodynamically honest — a robot
that cannot brake in time is never asked to (see
[forward models](../theory/ordering-and-deadlocks.md#forward-models-eqs-710)).

Sharp turns: `addMissions` inserts brief internal stopping points where path
heading jumps by more than 90° (`useInternalCPs`), matching the Java
simulator's behaviour.

## asyncio, not threads

The whole stack runs on one event loop: the coordination loop, every tracker,
stopping-point timers, and the web viewer are `asyncio.Task`s. Consequences:

- Call coordinator methods from the same loop (the examples' `on_goal`
  callback shows the pattern; CPU-heavy planning goes to
  `asyncio.to_thread`).
- No data races by construction — shared state is guarded by one
  `asyncio.Lock` at the coordination-cycle boundary.

## Everything is observable

The examples' progress printer, the viewers, and the tests all read the same
public state: `tec.trackers`, `getRobotReport()`, `tec.allCriticalSections`,
`getCurrentDependencies()`, `isDeadlocked()`. Nothing needs hooks into the
core.

## Metrics

The coordinator keeps a few counters per robot, read at any time:

| Call | Value |
|---|---|
| `getRobotStoppageTime(id)` | seconds the robot has stood still at critical points |
| `getRobotStops(id)` | how many times it has resumed from such a stop |
| `getElapsedTrackingTime(id)` | seconds it has spent driving |
| `getTotalStoppageTime()` | the stoppage time summed over all robots |

They run over all of a robot's missions: when a mission ends its tracker is
discarded, but its numbers stay in the totals. A tracker reports its own
share through `getStoppageTime()`, `getStops()` and
`getElapsedTrackingTime()`; the RK4 tracker measures them, the parking
tracker reports zeros.

Deadlocks and replanning are counted on the coordinator:

| Call or attribute | Value |
|---|---|
| `getDeadlocksCounter()` | distinct deadlocks: one per cycle entering `deadlockedCycles`, however long it stays |
| `replanningTrialsCounter`, `successfulReplanningTrialsCounter` | replans attempted and succeeded |
| `getReplanningTime()` | seconds of wall time spent inside `rePlanPath` |

`nonliveStatesDetected` and the deadlocked callback repeat every control
period while a cycle lasts, so neither counts deadlocks.

## Uncontrollable agents

`addUncontrollableRobots(*ids)` marks agents the fleet cannot plan for:
pedestrians, manually driven vehicles. No critical section is computed
between two uncontrollable agents, so they are never coordinated with each
other (and may overlap); each of them is still coordinated with every
controllable robot. `removeUncontrollableRobots(*ids)`,
`resetUncontrollableRobots()` and `isUncontrollable(id)` complete the set.
Who yields at a shared critical section is still up to the comparators,
which can ask `isUncontrollable`.

## Replayed pedestrians

`TrajectoryEnvelopeCoordinatorSimulationWithPedestrians` runs robots among
recorded pedestrians. A track file has one sample per line,
`x y theta u v timestamp` (pose, velocity in m/s, time in seconds):

```python
tec = TrajectoryEnvelopeCoordinatorSimulationWithPedestrians(MAX_VELOCITY=1.0, MAX_ACCELERATION=1.0)
...
tec.addPedestrian(7, PedestrianTrajectory("person7.txt"), pedestrian_footprint)
tec.dispatchPedestrians()   # the pedestrians' clock starts now
tec.addMissions(Mission(robot_id, robot_path))
```

`addPedestrian` makes the id an uncontrollable agent with the
`PedestrianForwardModel` (it can always stop) and hands its missions to
`TrajectoryEnvelopeTrackerPedestrian`. `dispatchPedestrians` places each
pedestrian at its first pose when its track's start time comes and sends
it off; the mission starts within about a control period of that.

The tracker replays the track on the pedestrian's own clock: tracking time
minus the time it has stood still. The pose is interpolated between the
two samples around that clock. A pedestrian is coordinated like a robot:
at a critical section the comparators decide who goes first, and a
pedestrian that has to yield stands at its critical point, then walks on
from where it stopped. Its standing time and stops are read with
`getRobotStoppageTime(id)` and `getRobotStops(id)`.

## Paths from files

`coordination_oru.util.paths.load_path(file)` reads one pose per line,
`x y theta [steering]`, separated by whitespace or commas.
`resample_path(path, min_distance)` thins a dense path to a minimum
spacing (Java's `Missions.setMinPathDistance`); since critical sections,
critical points and the ordering heuristics all count path indices, the
spacing sets how much path one index stands for.
