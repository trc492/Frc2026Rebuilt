# Projects for contributors

Work that helps the robot, fits in your own package, and can be verified without a robot. Do them in any order, but
finish one before you start the next. Project 1 is the most useful one. Projects 2 and 3 are smaller and good for a
start. Project 4 is for somebody who knows the simulation of the motor vendors.

Read `CLAUDE.md` (principles), `INSTRUCTIONS.md` (setup, branch, tests) and `ARCHITECTURE.md` (how the code works)
first.

**Show a short design before you write much code**, half a page is enough: what it does, the public methods, how it is
tested. Waiting a day for an answer is better than throwing away a week of work.

**On hold: Choreo and other path planning tools.** They make paths on a PC before the match. We first need paths made
during the match, and these tools can't do that. We may look at them later to make autos faster. The path follower
(`TrcPurePursuitDrive`) isn't part of these projects either.

## Project 1: a planner that finds a way around obstacles

### Why
The robot can already see an object and drive to it (`TaskAutoPickup`), but in a straight line, through whatever is in
the way. We want a planner that finds waypoints around the field elements. The path follower then drives through them,
so the planner itself never moves the robot.

- **Input:** where the robot is, where it has to go, and a map of the obstacles.
- **Output:** a list of waypoints. The last one is the target.

It works in Auto and in TeleOp, for every game, because only the map is different.

### Steps
Each step is useful by itself, has its own tests, and is its own pull request.

**Step 1: the obstacle map.** A class that holds the field size and the obstacles, and answers one question: can the
robot drive in a straight line from A to B without touching anything?
- Obstacles are simple shapes, e.g. polygons with their corners in inches.
- The robot isn't a point. The usual trick is to make every obstacle larger by the robot's size plus a safety margin,
  and the field smaller by the same, then treat the robot as a point. If the robot may turn on the way, use the
  distance from its center to a corner, bumpers included.
- The map is data: a season's code creates it. The class knows nothing about a game.

**Step 2: the search.** It finds the shortest way from start to target over the map. Two well known ways are A* on a
grid, and a visibility graph (connect the obstacle corners that see each other) with Dijkstra or A*. Compare them for
our case, a few dozen corners, in the design: how exact the result is, how much time and memory it needs, how many
waypoints come out. Our follower needs few waypoints, not one for every grid cell.

**Step 3: waypoints for our follower.** The result is an array of `TrcPose2d`, which `TrcPurePursuitDrive` takes as it
is.
- It adds the robot's position as the start by itself, so don't put it in the list.
- Decide the robot's heading along the way, e.g. turn to the target's heading early or only at the end.
- The follower cuts corners: it aims at a point ahead on the path (10 inches on this robot). The safety margin must
  cover that, so check the path that is really driven, not only the lines between the waypoints.
- A path that turns back on itself can make the follower skip a part. That is a known problem of the follower. Avoid
  such paths, don't work around it.

**Step 4: this year's map.** The obstacles of the 2026 field, with the numbers from the official field drawings. Don't
guess them, and don't let Claude guess them: write the drawing number next to each one. Think about what counts as an
obstacle. Something may be too low for one robot and not for another, or only forbidden for one alliance.

**Step 5: use it.** An auto task that finds an object by vision, plans the way and drives there. The library side
needs a look from us first, so ask when you get here.

### What it must handle
- The direct way is free: the result is only the target.
- There is no way: say so (e.g. return null). Never return a path through an obstacle.
- The robot already touches the enlarged obstacle, e.g. it stands next to a wall. It must still find a way out.
- The target is inside an enlarged obstacle, e.g. an object that lies at a wall.
- The robot or the target is outside of the field, because the position is wrong.
- Vision gives the position relative to the robot. The planner works in field positions only, so convert before.

### How fast
It must not disturb the 10 ms loop. Measure it with the largest map. If it needs more than about 1 ms, run it in its
own task and signal a `TrcEvent` when it is done.

### Tests
This is all calculation, so everything can be tested on the PC:
- Small maps where you know the answer: one box in the middle, two boxes with a gap that is just wide enough, and one
  that is just too narrow.
- Thousands of random maps with a fixed random seed. Check that no returned path touches an obstacle. Do this check
  with separate, simple code, e.g. by testing a point every inch.
- The path is never shorter than the straight line. Swapping start and target gives a path with the same length.
- Draw some results (a small program that writes an SVG or PNG file is enough). You see mistakes in a picture that no
  test finds.

### Not part of it
Other robots. They move, and we have nothing that detects them. But a map that allows adding an obstacle for a while
keeps that possible, so mention it in the design.

## Project 2: tests for the library

### Why
We will clean up the library this year and improve some of its algorithms. A test tells us right away if a change
breaks something. Many classes have no tests yet, so every test helps, and you learn how the library works.

### What
JUnit tests for library classes, in your own package under `src/test/java`. Don't change the library, not even to make
testing easier. Good classes to start with, because they only calculate:
- `TrcWarpSpace` (the short way to an angle), `TrcUtil`, `TrcLookupTable`, `TrcDebouncer`
- then `TrcPath`, above all `trapezoidVelocity`
- then `TrcEvent` and `TrcStateMachine`

### How
- Read the Javadoc, and test that the method does what it says. Calculate the expected value yourself, not with the
  code that you test.
- Test the limits: zero, negative, empty, exactly on the border, 359 to 1 degree.
- **If a test fails, you may have found a bug.** Don't change the test to make it pass. Report the bug with the
  shortest example that shows it. That is the best result this project can have.
- One pull request per class.

## Project 3: a tool that shows how well the robot followed a path

### Why
After a test we want to know: how far was the robot from the path, how long did it take, how exact was the end? Today
somebody reads it from the logs by hand. We also need these numbers later, to compare one way of path following with
another.

### What
A small program for the PC. It isn't robot code and doesn't go into the robot's build, so it can be written in any
language that is easy to install. It reads the log files of a run and shows:
- a picture from above, with the planned path and the driven path
- largest and average distance from the path, time, and error at the end
- several runs next to each other

The robot writes two logs for each robot mode: a data log (`.wpilog`) with the robot's position, the end of the path and
the point the robot is aiming at, and a trace log (text) with the start and end of a path. The planned waypoints aren't
in the data log. Start with real log files from us, and find out what is in them. If something is missing, write down
what.

## Project 4: check our motor classes with the vendors' simulation

### Why
In our simulator, `TrcSimMotor` replaces the real motor classes. It is our own model of a motor controller, so it can be
wrong. And `FrcCANTalonFX` and `FrcCANSparkMax`, which talk to the vendor libraries, never run there: a wrong unit in
them shows up only on the robot. CTRE and REV simulate their own motor controllers. With that we can check both.

It also tells us how good REV's simulation is. The FTC motor A301 uses REV's library too, so we may need it later.

### What
A test that does the same moves with the same gains on two motors, and compares them:
- **Vendor side:** the real class, e.g. `FrcCANSparkMax`, with the vendor's simulated motor controller behind it.
- **Our side:** `TrcSimMotor` on a `TrcSimMechanism`.

The robot code keeps using `TrcSimMotor`. This project is only a test, in your own package. `trclib`, `frclib` and
`teamcode` don't change. Use the vendor libraries as they are released, don't modify them.

### Steps
Each step is its own pull request.

**Step 1: one SPARK MAX with a flywheel.** Command a motor power first, then a velocity. Compare velocity and voltage
over time.
- Both sides need the same mechanism: same motor, gear ratio and inertia, and no friction on both. Otherwise you
  compare the mechanisms, not the motor controllers.
- Call the methods of `TrcMotor` on both sides, never the vendor's own methods for the moves. The point is to run our
  class.
- Its units differ from ours the most: RPM instead of rotations per second, and msec for kI and kD. So use a kI and a
  kD that are not 0 in some of the tests.

**Step 2: position control** on the same motor: a turret that moves to several positions.

**Step 3: the same for a TalonFX.**

**Step 4: the rest.** Voltage compensation on and off, current limits, soft limits, inverted motor, position scale,
followers, native motion profile.

### Simulated time
The two vendors are different (checked in December 2026, look again when they release a new version):
- **REV (REVLib 2027 beta 1)** follows WPILib's simulated time. Pause it and step it with `SimHooks`, see
  `INSTRUCTIONS.md`. In this beta, the simulated motor controller doesn't work in real time.
- **CTRE (Phoenix 6)** only runs in real time. So run its tests in real time and keep them short. Two runs are never
  exactly the same, so allow for that when you compare.

Don't try to change the time of a vendor library from outside. To run whole autos faster than real time, use
`TrcSimMotor`.

### How to compare
- Decide in the design how large a difference is OK, before you see the results, and say why. The two will never be
  exactly the same.
- A factor like 60, 1000 or 12 between them is almost surely a wrong unit.
- **If they differ, find out who is wrong:** our motor class, `TrcSimMotor`, the vendor's simulation, or the test. The
  vendor's documentation decides, or the real motor. Don't change the test to make it pass. Report it with the
  shortest example that shows it, as in project 2.

### Not part of it
CAN wiring, configuration of a real device and its real firmware. The bench test with real motors checks these.

## When you are stuck
Ask early. Say what you tried, what happened, and what you expected. "I don't understand why the library does this" is
a good question, and sometimes the answer is that the library is wrong.
