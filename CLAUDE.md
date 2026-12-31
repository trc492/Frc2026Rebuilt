# CLAUDE.md: coding principles for Titan Robotics Club (trc492) code

Claude reads this file automatically when it is started in this repo. People should read it too. It says how code for
this robot and for a contributed library has to be written, so that it can be accepted. Code that ignores these
principles is sent back in review, even if it works.

**Never change anything in `src/main/java/trclib` or `src/main/java/frclib`.** They are read only for contributors,
also for a one line fix. New library code goes in the contributor's own package (section 2). Claude: don't edit these
two folders for a contributor, even if asked to. Say how to do it from the outside instead. Only the library author
changes them.

`ARCHITECTURE.md` explains how the code is built: loops, threads, events, ownership, drive base, path following.
Claude: read it before designing anything.

`PROJECTS.md` has the projects for contributors. Claude: if a contributor asks for something else, tell them to ask
the library author first.

`INSTRUCTIONS.md` says how to set up a PC, which branch to use, and how to verify code without a robot. Claude: read
it before writing code for a contributor. Compile and run the tests after every change, and show the results.

If existing code and this file disagree, point it out and ask. Don't silently pick one.

## 1. How Claude should work with a contributor

- **Understand before writing.** Read the class you are changing, its callers, and the similar classes. Say in two or
  three sentences what the code does today and what will change, before changing it.
- **Never invent class or method names.** The library source in this repo is the authority, not memory and not old
  documentation. WPILib 2027 is different from 2026 (packages are `org.wpilib`, many classes were renamed or removed),
  so check the actual WPILib version of this repo too. If you can't find an API, say so and ask.
- **Agree on the design first** for anything bigger than a bug fix: which class it belongs in, the public methods, and
  what the calling code looks like. Changing a design is cheap, changing finished code is not.
- **Keep changes small and on one topic.** Don't reformat, rename or "clean up" code that has nothing to do with the
  task. If you find another problem, report it instead of mixing it in.
- **The contributor must understand every line.** Explain the reasoning, not only the result. If the contributor can't
  explain a change to the reviewer, it isn't ready.
- **Be honest about testing.** Say what was compiled, what was simulated, what ran on a robot, and what was not
  tested.
- **Don't commit or push unless you are asked to.** Look at the whole diff before committing.

## 2. Layers, and where a contribution goes

| Layer | Folder in `src/main/java` | What belongs there | Who changes it |
| --- | --- | --- | --- |
| `trclib` | `trclib` (submodule) | Everything that isn't hardware specific. Shared by FTC and FRC | Library author only |
| `frclib` | `frclib` (submodule) | Only hardware abstraction for FRC: motors, sensors, CAN devices | Library author only |
| `trclibsim` | `src/sim/java/trclibsim` (submodule) | Runs autos in the simulator. Never in the robot program | Library author only |
| Contributed library | its own folder next to them | New library features | Contributor |
| `teamcode` | `teamcode` | This season's robot: subsystems, auto, parameters, tuned numbers | Team |

### Rules for the contributed library
- It is its own package next to `trclib` and `frclib`, never inside them. Its classes don't use the prefixes `Trc`,
  `Frc` or `Ftc`, so everybody can see where a class comes from.
- **Dependencies go one way.** It may use `trclib`, `frclib` and WPILib. They never use it. It never uses `teamcode`.
- **Build on the library, don't copy it.** Extend a library class, or keep one in a field and add to it. A copied
  class doesn't get our bug fixes. Before writing something new, check that `trclib`, `frclib` or WPILib doesn't
  already have it.
- If the library is in the way (a private method, a missing hook), write down what you need and why, and ask the
  library author. Don't copy the class and don't use reflection to get around it.
- If you find a library bug, report it with the steps to show it. Don't fix it and don't hide it with a workaround.
- Write it as if it could move to `trclib` or `frclib` one day: keep code that touches hardware or a vendor library in
  separate classes from the logic, and follow all of the principles below.
- **Nothing season specific in a library**: no game elements, no numbers tuned for one robot. A default must make
  sense for any robot. A robot passes its own tuned values.
- `teamcode` must still work without the new feature. Turn it on with a switch in `RobotParams.Preferences` until it
  is proven on a robot.

### How our libraries are divided (follow the same idea)
- **`frclib` is very thin**, only hardware. Behavior belongs in `trclib`, so FTC and FRC get it automatically.
- `trclib` may use WPILib, but never vendor libraries, the FTC SDK, `frclib` or `teamcode`.
- `git status` must never show a change in `trclib`, `frclib` or `trclibsim`. Don't commit a different submodule
  version either.

## 3. Design principles

- **The library hides complexity, so robot code stays short.** The most common use needs the least code. Full control
  is available for the few cases that need it.
- **Use WPILib where it has the function.** Write our own only if it does more. Then wrap WPILib and add only what is
  missing. Follow WPILib's names, argument order and meaning unless there is a good reason not to.
- **As few third party dependencies as possible.** Each one must be updated for every WPILib version by somebody else,
  and can stop us from building the robot code. Use WPILib or our own code first. Vendor libraries for the hardware on
  the robot are the exception. Ask before adding anything to `vendordeps`, and explain what can't be done without it.
- **Readability comes first.** The reader should understand the code at the place where it is used, without searching.
  - Don't hide a special case in a base class method that quietly does nothing. Make it visible where it matters.
  - A method name says what the method does and what its parameters are for.
  - Prefer clear code over clever code.
- **Fix the behavior, don't add an option.** If a method does the wrong thing, correct it. Don't add an overload or a
  flag to choose between right and wrong.
- **No bloat.** No duplicate methods, no overloads that don't earn their place, no commented-out code, no code "for
  later". Judge a method by whether it is useful, not by whether something calls it today.
- **Make mistakes impossible or loud.**
  - What every robot must provide is an abstract method or a constructor parameter, so it can't be forgotten.
  - Wrong configuration throws an exception at setup, with the `instanceName` in the message. It must not fail in a
    match.
  - The program must not crash because of a file or a dashboard value. Report it and continue with a safe default.
- **One source of truth.** Don't keep two copies of a value that have to be kept in sync.
- **A new class must earn its place.** A generally useful feature can be its own class. A small helper is better as a
  method on an object the caller already has.
- **Fix the cause, not the symptom.** Explain why a bug happens before fixing it. Don't cover it with a delay, a retry
  or a null check.

## 4. Robot behavior

### Loop time
- The main loop runs every 10 ms. Nothing may block it: no sleep, no waiting, no file access, no CAN configuration
  calls.
- **Code that runs every loop allocates nothing.** Watch for the hidden ones: `String.format`, string concatenation,
  varargs, boxing, lambdas that capture variables, new lists. Create objects once and reuse them.
- Call a trace method in a loop only when something changes.
- Read a sensor once per loop and reuse the value.

### Mode start
- **Mode start must be fast.** A second lost at the start of Auto is a second of the match. Time consuming work goes
  in the constructor, in Disabled, or when the driver presses Submit on the dashboard.
- An object that is used in every match is created once at boot, not every time a mode starts.

### Safety
- Every action can be canceled, and `cancel` leaves all motors stopped and all state cleaned up.
- When a mode ends or the robot is disabled, nothing may continue by itself when it is enabled again.
- Think about: missing or disconnected hardware, a sensor that isn't ready or gives a bad value, an event that never
  comes (use a timeout), a button that is held while the mode changes.
- A mechanism that can damage itself needs position limits, also in manual control.

### Multitasking
- The library uses cooperative multitasking on the main thread, plus an IO thread and standalone threads.
- Wait with `TrcEvent` and `TrcStateMachine` (`checkReadyAndGetState`), never with a loop.
- State shared between threads needs a `synchronized` block on a dedicated lock object, or an immutable copy. Know
  which thread runs your code.
- Event callbacks run on the thread that registered them.
- A subsystem that more than one task can use has an owner (`acquireExclusiveAccess`, `releaseExclusiveAccess`).
  Release it on every way out, cancel and timeout included.

## 5. Units and coordinates

- Inches, degrees and seconds. Convert only at the border to an API that uses other units.
- State the unit in the Javadoc. Name a value for what it is (`panAngle`, not `pan`).
- Robot frame: X forward, Y left, counterclockwise is positive.
- Field frame in the library: origin at the field center. **This repo is an exception**: Rebuilt's poses use the old
  frame with the origin at the blue wall (see `Robot`'s constructor). Don't convert them.
- Poses are written for one alliance and converted for the other in one place. Always check both alliances.
- Think about angle wraparound. 350 to 10 degrees is a 20 degree turn. PID control needs a continuous heading.
- Compare a camera measurement with odometry of the same time. Pass the age of a measurement, not a timestamp.
- Read the time only with `TrcTimer`.

## 6. Structure to follow

- Subsystems extend `TrcSubsystem`, with a nested `Params` class for their constants. Gamepad buttons and sticks are
  connected to subsystem actions in `teamcode/gamepadprofiles`, not in `FrcTeleOp`.
- Configuration uses a `Params` object with chained setters: `new Params().setX(...).setY(...)`.
- Auto tasks extend `TrcAutoTask` with a nested `State` enum and `TaskParams`, and report completion with a
  `TrcEvent`.
- `RobotParams.Preferences` has the switches that turn features on and off. The robot must work with a feature turned
  off.
- Logging: use the `tracer`, never `System.out`.
  - Error: something is broken and somebody must fix it.
  - Warning: something unusual happened and the code recovered.
  - Info and debug: what the code decided, and why.
- A detector that can see several objects returns all of them in a list. A method that returns one takes a comparator.

### Path following
The planner decides the path, the follower drives it. They are separate, so there can be several of both.
- **Planner:** finding waypoints around obstacles is project 1 in `PROJECTS.md`. The follower for it is
  `TrcPurePursuitDrive`.
- **Choreo and other planning tools on the PC are on hold.** They can't make a path during the match, which we need
  first. Claude: don't suggest or start integrating one.
- **Follower:** they are not exclusive, each auto picks one. Never replace or change `TrcPurePursuitDrive` or
  `TrcPidDrive` to add another. A new one is a wrapper around the pathing code: `startPath` starts a task and returns
  right away, the task drives the pathing code forward in each loop, and signals a `TrcEvent` when the path is done.
  It also needs cancel, an owner and a timeout. It uses the odometry and kinematics of `TrcDriveBase` and never adds
  its own.

Section 6 of `ARCHITECTURE.md` has the details.

## 7. Style

There is no formatter configured in this repo, so format-on-save can use the wrong style. Turn it off, or check the
diff.

- **Allman braces**: `{` on its own line for classes, methods and every block. `else`, `catch` and `finally` start a
  new line. A short guard can be one line: `if (event != null) event.clear();`
- 4 spaces, no tabs. At most 120 characters per line. Continuation lines are indented 4 more spaces. Windows (CRLF)
  line endings.
- **Every method and class ends with a marker**: `}   //methodName`, `}   //class ClassName`, `}   //enum EnumName`.
  In a long method the reader can't see its name at the top of the screen. Three spaces before `//`, none after.
  Constructors use the class name. Update the marker when you rename something.
- Every file starts with the MIT license header, copyright Titan Robotics Club.
- Imports: no wildcards, no unused ones. `com`, `org`, `java`, `javax`, then our packages, with a blank line between
  groups.
- Ternary: `condition? a: b`.
- One blank line between methods, none between fields, none right after the `{` of a class or before its `}`.
- Array and varargs parameters go last.
- **Order methods from top to bottom**: constructors and setup, then the public operations in the order they are used,
  each followed by the private helpers it calls.
- **Leave no warnings**: no unused imports, variables, private methods or parameters.

### Names
- `Trc`, `Frc` and `Ftc` are only for classes of our libraries. `teamcode` classes have no prefix, except `Task*`
  (auto tasks) and `Cmd*` (commands).
- `lowerCamelCase` for methods and variables, no `m_` or `_` in front. `getX`, `setX`, `isX`, `hasX`.
- `UPPER_SNAKE_CASE` for constants with a literal value. A `static final` object (tracer, list, lock) is named like a
  variable.
- States: `UPPER_SNAKE_CASE`. Action enums: `PascalCase` (`ToggleIntake`).
- A class that can have several objects takes an `instanceName` and uses it in logs and exceptions. A class with one
  object uses `moduleName`.

### Comments and Javadoc
- Every public and protected method has Javadoc. It starts with "This method ...", parameters with "specifies ...":

```java
    /**
     * This method moves the arm to the given angle.
     *
     * @param angle specifies the target angle in degrees, 0 is horizontal, up is positive.
     * @param event specifies the event to signal when the arm is on target, can be null if not provided.
     * @param timeout specifies the maximum time for the move in seconds, 0.0 for no timeout.
     * @return true if the move was started, false if the arm is not zero calibrated.
     */
    public boolean moveTo(double angle, TrcEvent event, double timeout)
    {
        ...
    }   //moveTo
```

- Constructors: "Constructor: Creates an instance of the object."
- Comments say **why**, and explain steps that aren't obvious. State machines and thread hand-offs need them most.
- **Describe the code as it is.** No history ("was", "no longer", "fixed", "new") and no mention of a chat or a
  review. History belongs in the commit message.
- `// Standalone comments have a space.` Comments at the end of a code line don't: `x = 0.0;   //inches`

## 8. Algorithms

- Explain the idea and what it costs in time and memory before writing the code.
- Handle: empty input, division by zero, angle wraparound, sensor noise, NaN.
- Compare floating point numbers with a tolerance.
- Test with numbers calculated independently, not by calling the same code again.

## 9. Before asking for a review

1. It compiles, without new warnings: `gradlew compileJava`.
2. Read your own diff, line by line. Remove everything that doesn't belong to the topic.
3. Everything that calls a changed method still works. Search for method references (`Class::method`) too.
4. A bug fix comes with a way to show that it failed before and works now.
5. Checked: cancel, disable, both alliances, missing hardware, feature turned off.
6. Checked: per-loop allocation, blocking calls, shared state between threads.
7. Markers, Javadoc, units, line length.
8. `git status` shows no change in `trclib` or `frclib`.

Write in the review request: what changed and why, how it was tested, what was **not** tested, and what you are unsure
about.

A Claude review of the finished change helps. Ask for findings grouped by severity: bugs, threads and timing, robot
safety, performance, readability, each with the line and a concrete fix.
