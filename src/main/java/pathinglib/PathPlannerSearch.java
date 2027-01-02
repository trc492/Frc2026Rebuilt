/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package pathinglib;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;

import io.avaje.json.mapper.JsonMapper;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfileSample;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Filesystem;
import org.wpilib.util.Pair;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcField;
import trclib.robotcore.TrcPeriodicThread;
import trclib.timer.TrcTimer;

/**
 * This class finds a way around the obstacles of the field with PathPlanner. It is the only class that uses
 * PathPlanner, and it only uses its search and its timing: PathPlanner never drives the robot.
 * <p>
 * The obstacles are the ones of PathPlanner's own map, deploy/pathplanner/navgrid.json. Edit it with the PathPlanner
 * app. It must leave room for the size of the robot, because PathPlanner only looks at the center of the robot.
 */
public class PathPlannerSearch implements RoutePlanner
{
    /**
     * This class describes a robot with four swerve modules and one drive motor in each. All of it must be set.
     */
    public static class Params
    {
        private double mass = 0.0, robotLength = 0.0, robotWidth = 0.0;
        private double wheelBaseLength = 0.0, wheelBaseWidth = 0.0, wheelDiameter = 0.0, wheelFriction = 0.0;
        private DCMotor driveMotor = null;
        private double gearRatio = 0.0, statorCurrentLimit = 0.0;
        private double maxVelocity = 0.0, maxAcceleration = 0.0, maxTurnVelocity = 0.0, maxTurnAcceleration = 0.0;

        /**
         * This method sets the size and the weight of the robot.
         *
         * @param mass specifies the mass in kg, with battery and bumpers.
         * @param length specifies the length in inches, with bumpers.
         * @param width specifies the width in inches, with bumpers.
         * @return this object for chaining.
         */
        public Params setRobot(double mass, double length, double width)
        {
            this.mass = mass;
            this.robotLength = length;
            this.robotWidth = width;
            return this;
        }   //setRobot

        /**
         * This method sets the wheels.
         *
         * @param wheelBaseLength specifies the distance between the front and back wheels in inches.
         * @param wheelBaseWidth specifies the distance between the left and right wheels in inches.
         * @param wheelDiameter specifies the diameter of a wheel in inches.
         * @param wheelFriction specifies the coefficient of friction on the carpet.
         * @return this object for chaining.
         */
        public Params setWheels(
            double wheelBaseLength, double wheelBaseWidth, double wheelDiameter, double wheelFriction)
        {
            this.wheelBaseLength = wheelBaseLength;
            this.wheelBaseWidth = wheelBaseWidth;
            this.wheelDiameter = wheelDiameter;
            this.wheelFriction = wheelFriction;
            return this;
        }   //setWheels

        /**
         * This method sets the drive motor of a wheel.
         *
         * @param driveMotor specifies the motor without gears, e.g. DCMotor.getKrakenX60Foc(1).
         * @param gearRatio specifies the turns of the motor for one turn of the wheel.
         * @param statorCurrentLimit specifies the stator current limit in amps.
         * @return this object for chaining.
         */
        public Params setDriveMotor(DCMotor driveMotor, double gearRatio, double statorCurrentLimit)
        {
            this.driveMotor = driveMotor;
            this.gearRatio = gearRatio;
            this.statorCurrentLimit = statorCurrentLimit;
            return this;
        }   //setDriveMotor

        /**
         * This method sets how fast the routes may be.
         *
         * @param maxVelocity specifies the highest velocity in inches per second.
         * @param maxAcceleration specifies the highest acceleration in inches per second squared.
         * @param maxTurnVelocity specifies the highest turn rate in degrees per second.
         * @param maxTurnAcceleration specifies the highest turn acceleration in degrees per second squared.
         * @return this object for chaining.
         */
        public Params setLimits(
            double maxVelocity, double maxAcceleration, double maxTurnVelocity, double maxTurnAcceleration)
        {
            this.maxVelocity = maxVelocity;
            this.maxAcceleration = maxAcceleration;
            this.maxTurnVelocity = maxTurnVelocity;
            this.maxTurnAcceleration = maxTurnAcceleration;
            return this;
        }   //setLimits

        /**
         * This method checks that everything was set.
         *
         * @return true if it was, false if something is missing or not positive.
         */
        private boolean isComplete()
        {
            return mass > 0.0 && robotLength > 0.0 && robotWidth > 0.0 && wheelBaseLength > 0.0 &&
                   wheelBaseWidth > 0.0 && wheelDiameter > 0.0 && wheelFriction > 0.0 && driveMotor != null &&
                   gearRatio > 0.0 && statorCurrentLimit > 0.0 && maxVelocity > 0.0 && maxAcceleration > 0.0 &&
                   maxTurnVelocity > 0.0 && maxTurnAcceleration > 0.0;
        }   //isComplete

        /**
         * This method creates the description of the robot for PathPlanner.
         *
         * @return robot configuration.
         */
        private RobotConfig createRobotConfig()
        {
            double x = UnitConversions.inchesToMeters(wheelBaseLength/2.0);
            double y = UnitConversions.inchesToMeters(wheelBaseWidth/2.0);
            // Of a plate with the size of the robot and evenly spread mass.
            double inertia = mass/12.0*(
                Math.pow(UnitConversions.inchesToMeters(robotLength), 2.0) +
                Math.pow(UnitConversions.inchesToMeters(robotWidth), 2.0));
            double wheelRadius = UnitConversions.inchesToMeters(wheelDiameter/2.0);
            DCMotor motor = driveMotor.withReduction(gearRatio);

            return new RobotConfig(
                mass, inertia,
                // Not the real max velocity of the robot: PathPlanner calculates the friction from this velocity and a
                // full battery, which would leave nothing for acceleration. setLimits limits the routes.
                new ModuleConfig(
                    wheelRadius, motor.freeSpeed*wheelRadius, wheelFriction, motor, statorCurrentLimit, 1),
                new Translation2d(x, y), new Translation2d(x, -y), new Translation2d(-x, y),
                new Translation2d(-x, -y));
        }   //createRobotConfig

        /**
         * This method creates the limits of the routes for PathPlanner.
         *
         * @return limits.
         */
        private PathConstraints createConstraints()
        {
            return new PathConstraints(
                UnitConversions.inchesToMeters(maxVelocity), UnitConversions.inchesToMeters(maxAcceleration),
                Math.toRadians(maxTurnVelocity), Math.toRadians(maxTurnAcceleration));
        }   //createConstraints

    }   //class Params

    private static final long THREAD_INTERVAL = 10;             // in msec
    // Real time, also in a simulation that is faster: PathPlanner searches on a thread of its own.
    private static final long MAX_SEARCH_NANOS = 500_000_000L;
    // PathPlanner publishes its first route quickly, then replaces it with shorter ones.
    private static final long IMPROVE_NANOS = 30_000_000L;
    // PathPlanner can't plan a turn in place, and a start and target in the same cell of its map.
    private static final double SHORT_DISTANCE = 0.3;           // in meters
    private static final double SAMPLE_PERIOD = 0.02;           // in seconds
    private static final double MIN_TIME_STEP = 1.0e-4;         // in seconds
    private static final double POSITION_TOLERANCE = 1.0e-3;    // in meters
    // How far a route may cut the corner of a blocked area. The map has some room for it.
    private static final double MAX_CORNER_CUT = 0.1;           // in meters
    // How many corners are avoided before a search gives up.
    private static final int MAX_BLOCKED_CORNERS = 3;

    /**
     * This class contains what one search must find, in the units and the field frame of PathPlanner.
     */
    private record Request(Pose2d fieldOrigin, Pose2d start, Translation2d startVelocity, Pose2d target)
    {
    }   //record Request

    /**
     * This record contains the origin of our field frame.
     *
     * @param field specifies the field it belongs to.
     * @param origin specifies the origin as the field returned it.
     * @param pathPlannerPose specifies the same origin in the frame of PathPlanner in meters.
     */
    private record FieldOrigin(Field field, Pose3d origin, Pose2d pathPlannerPose)
    {
    }   //record FieldOrigin

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final String instanceName;
    private final RobotConfig robotConfig;
    private final PathConstraints constraints;
    private final boolean[][] blocked;
    private final double cellSize;
    private final LocalADStar pathfinder;
    private final TrcDataLog.DoubleEntry durationEntry;
    private volatile FieldOrigin lastOrigin = null;
    // Guarded by the lock of this object.
    private Request request = null;
    private Status status = Status.NO_ROUTE;
    private HolonomicTrajectory route = null;

    /**
     * Constructor: Creates an instance of the object. It reads a file, so create it when the robot program starts.
     *
     * @param instanceName specifies the instance name.
     * @param params specifies the robot and the limits of the routes.
     * @throws IOException if the map is missing or damaged. PathPlanner would plan as if the field were empty.
     * @throws IllegalArgumentException if a parameter is missing, or the robot is too weak to drive.
     */
    public PathPlannerSearch(String instanceName, Params params) throws IOException
    {
        if (!params.isComplete())
        {
            throw new IllegalArgumentException(instanceName + ": all parameters must be set and positive.");
        }

        this.instanceName = instanceName;
        this.robotConfig = params.createRobotConfig();
        this.constraints = params.createConstraints();
        durationEntry = new TrcDataLog.DoubleEntry(instanceName + "/duration", "s");

        // PathPlanner takes the motor current at the highest motor speed for friction. If the current limit leaves
        // nothing for acceleration, its routes would take no time at all.
        ModuleConfig wheels = robotConfig.moduleConfig;
        if (wheels.driveMotor.getTorque(wheels.driveCurrentLimit) <= wheels.torqueLoss)
        {
            throw new IllegalArgumentException(
                instanceName + ": the stator current limit is too low to drive.");
        }

        Path mapFile = Filesystem.getDeployDirectory().toPath().resolve("pathplanner").resolve("navgrid.json");
        try
        {
            Map<String, Object> map = JsonMapper.builder().build().fromJsonObject(Files.readString(mapFile));
            List<?> rows = (List<?>) map.get("grid");
            Map<?, ?> fieldSize = (Map<?, ?>) map.get("field_size");

            // PathPlanner ignores the whole map if one of these is missing.
            if (!(fieldSize.get("x") instanceof Number) || !(fieldSize.get("y") instanceof Number))
            {
                throw new IOException(instanceName + ": " + mapFile + " has no field size.");
            }
            cellSize = ((Number) map.get("nodeSizeMeters")).doubleValue();
            blocked = new boolean[rows.size()][];
            for (int y = 0; y < blocked.length; y++)
            {
                List<?> row = (List<?>) rows.get(y);
                blocked[y] = new boolean[row.size()];
                for (int x = 0; x < blocked[y].length; x++) blocked[y][x] = (Boolean) row.get(x);
            }
        }
        catch (RuntimeException e)
        {
            // The parser and the casts report bad content with several unchecked exceptions.
            throw new IOException(instanceName + ": " + mapFile + " is not a map of PathPlanner.", e);
        }

        pathfinder = new LocalADStar();
        warmUp();
        TrcPeriodicThread<Object> searchThread = new TrcPeriodicThread<>(instanceName, this::searchTask, null);
        searchThread.setProcessingInterval(THREAD_INTERVAL);
        searchThread.setTaskEnabled(true);
    }   //PathPlannerSearch

    /**
     * This method creates an instance of the object for a robot that must also work without the map of the field.
     *
     * @param instanceName specifies the instance name.
     * @param params specifies the robot and the limits of the routes.
     * @return created object, null if the map can't be read. Then PathingMgr only drives planned trajectories.
     */
    public static PathPlannerSearch createOrNull(String instanceName, Params params)
    {
        PathPlannerSearch search = null;

        try
        {
            search = new PathPlannerSearch(instanceName, params);
        }
        catch (IOException e)
        {
            TrcDbgTrace.globalTraceErr(instanceName, "Finding a way is turned off: " + e.getMessage());
        }

        return search;
    }   //createOrNull

    /**
     * This method searches between the first and the last free place of the map and drops the result. The first search
     * of a program takes much longer than all others, so it must not happen in a match.
     */
    private void warmUp()
    {
        Pose2d first = null, last = null;

        for (int y = 0; y < blocked.length; y++)
        {
            for (int x = 0; x < blocked[y].length; x++)
            {
                if (!blocked[y][x])
                {
                    last = new Pose2d((x + 0.5)*cellSize, (y + 0.5)*cellSize, Rotation2d.ZERO);
                    if (first == null) first = last;
                }
            }
        }
        if (first != null) tryFindRoute(new Request(Pose2d.ZERO, first, Translation2d.ZERO, last));
    }   //warmUp

    /**
     * This method starts a search and returns right away. It replaces a search that is still running.
     *
     * @param startPose specifies the field pose where the route starts in inches and degrees.
     * @param startVelocity specifies the X and Y velocity there in field directions in inches per second. Its angle is
     *        not used.
     * @param targetPose specifies the field pose where the robot must stop in inches and degrees.
     */
    @Override
    public synchronized void startSearch(TrcPose2d startPose, TrcPose2d startVelocity, TrcPose2d targetPose)
    {
        Pose2d fieldOrigin = getFieldOrigin();
        Pose2d start = toPathPlannerFrame(fieldOrigin, startPose), target = toPathPlannerFrame(fieldOrigin, targetPose);
        Translation2d velocity = new Translation2d(
            UnitConversions.inchesToMeters(startVelocity.x), UnitConversions.inchesToMeters(startVelocity.y));

        route = null;
        if (isCellBlocked(target.getX(), target.getY()))
        {
            request = null;
            status = Status.INVALID_TARGET;
        }
        else
        {
            request = new Request(fieldOrigin, start, velocity.rotateBy(fieldOrigin.getRotation()), target);
            status = Status.SEARCHING;
        }
    }   //startSearch

    /**
     * This method returns the state of the search.
     *
     * @return state of the search that was started last.
     */
    @Override
    public synchronized Status getStatus()
    {
        return status;
    }   //getStatus

    /**
     * This method returns the route that was found.
     *
     * @return route with field poses in the units of WPILib, null if the status is not FOUND.
     */
    @Override
    public synchronized HolonomicTrajectory getRoute()
    {
        return route;
    }   //getRoute

    /**
     * This method checks if the center of the robot must not be at a place. Like in a route, it may cut a corner a bit.
     *
     * @param x specifies the field X position in inches.
     * @param y specifies the field Y position in inches.
     * @return true if it must not, false if the place is free.
     */
    @Override
    public boolean isBlocked(double x, double y)
    {
        Pose2d fieldOrigin = getFieldOrigin();
        Translation2d place = new Translation2d(UnitConversions.inchesToMeters(x), UnitConversions.inchesToMeters(y))
            .rotateBy(fieldOrigin.getRotation()).plus(fieldOrigin.getTranslation());

        return isDeepInside(place.getX(), place.getY());
    }   //isBlocked

    /**
     * This method returns our field origin in the frame of PathPlanner, which measures from the right corner of the
     * blue alliance wall.
     *
     * @return origin in meters.
     */
    private Pose2d getFieldOrigin()
    {
        Field field = TrcField.getField();
        Pose3d origin = field.getOrigin();
        FieldOrigin current = lastOrigin;

        // The search for a way back into a trajectory asks thousands of times, and the conversion is slow.
        if (current == null || current.field != field || current.origin != origin)
        {
            current = new FieldOrigin(
                field, origin,
                origin.toPose2d().relativeTo(
                    new Pose2d(field.getFieldLength()/2.0, field.getFieldWidth()/2.0, Rotation2d.PI)));
            lastOrigin = current;
        }

        return current.pathPlannerPose;
    }   //getFieldOrigin

    /**
     * This method converts a field pose to the field frame of PathPlanner.
     *
     * @param fieldOrigin specifies the origin of our field frame in the one of PathPlanner.
     * @param pose specifies the field pose in inches and degrees.
     * @return pose in meters from the right corner of the blue alliance wall.
     */
    private static Pose2d toPathPlannerFrame(Pose2d fieldOrigin, TrcPose2d pose)
    {
        Pose2d fieldPose = pose.toPose2d();
        return fieldOrigin.transformBy(new Transform2d(fieldPose.getTranslation(), fieldPose.getRotation()));
    }   //toPathPlannerFrame

    /**
     * This method checks if the center of the robot must not be at a place. Outside of the map counts as blocked.
     *
     * @param x specifies the X position in meters in the frame of PathPlanner.
     * @param y specifies the Y position in meters in the frame of PathPlanner.
     * @return true if it is blocked, false if it is free. An invalid position (NaN) is blocked.
     */
    private boolean isCellBlocked(double x, double y)
    {
        // A NaN would become cell 0.
        if (!Double.isFinite(x) || !Double.isFinite(y)) return true;

        int column = (int) Math.floor(x/cellSize), row = (int) Math.floor(y/cellSize);
        return row < 0 || row >= blocked.length || column < 0 || column >= blocked[row].length || blocked[row][column];
    }   //isCellBlocked

    /**
     * This method runs on the search thread. It works on one request until it is done, which can take longer than the
     * interval of the thread.
     *
     * @param context specifies the context of the thread (not used).
     */
    private void searchTask(Object context)
    {
        Request currRequest;
        HolonomicTrajectory newRoute;
        Status newStatus = Status.NO_ROUTE;

        synchronized (this)
        {
            currRequest = request;
        }
        if (currRequest == null) return;

        double startTime = TrcTimer.getCurrentTime();
        newRoute = tryFindRoute(currRequest);
        durationEntry.append(TrcTimer.getCurrentTime() - startTime);
        if (newRoute != null) newStatus = Status.FOUND;

        synchronized (this)
        {
            // Another search may have replaced this one.
            if (request == currRequest)
            {
                request = null;
                route = newRoute;
                status = newStatus;
            }
        }
    }   //searchTask

    /**
     * This method finds a route. A problem in PathPlanner must not end the search thread or the robot program.
     *
     * @param currRequest specifies what to find.
     * @return route in our field frame, null if there is none.
     */
    private HolonomicTrajectory tryFindRoute(Request currRequest)
    {
        try
        {
            return findRoute(currRequest);
        }
        catch (RuntimeException | LinkageError e)
        {
            // PathPlanner isn't made for our version of WPILib, so a class can be missing.
            tracer.traceErr(instanceName, "PathPlanner failed: " + e);
            return null;
        }
    }   //tryFindRoute

    /**
     * This method finds a route. It blocks until it is found.
     *
     * @param currRequest specifies what to find.
     * @return route in our field frame, null if there is none.
     */
    private HolonomicTrajectory findRoute(Request currRequest)
    {
        List<HolonomicSample> samples;

        if (currRequest.start.getTranslation().getDistance(currRequest.target.getTranslation()) < SHORT_DISTANCE)
        {
            samples = createShortRoute(currRequest.start, currRequest.target);
        }
        else
        {
            List<Pair<Translation2d, Translation2d>> corners = new ArrayList<>();
            Translation2d size = new Translation2d(cellSize, cellSize);

            samples = searchRoute(currRequest);
            Translation2d corner = samples != null? findObstacle(samples): null;
            try
            {
                while (corner != null && corners.size() < MAX_BLOCKED_CORNERS)
                {
                    // Block the place where the route cuts the corner, so that PathPlanner goes around it.
                    corners.add(Pair.of(corner.minus(size), corner.plus(size)));
                    pathfinder.setDynamicObstacles(corners, currRequest.start.getTranslation());
                    samples = searchRoute(currRequest);
                    corner = samples != null? findObstacle(samples): null;
                }
            }
            finally
            {
                // Also if PathPlanner fails, or the corners would be blocked for all searches after this one.
                if (!corners.isEmpty()) pathfinder.setDynamicObstacles(List.of(), currRequest.start.getTranslation());
            }
            if (corner != null) samples = null;
            if (samples == null && isCellBlocked(currRequest.start.getX(), currRequest.start.getY()))
            {
                // The robot is so close to an obstacle that PathPlanner wants to drive through it.
                return findRouteFromFreePlace(currRequest);
            }
            if (samples == null) return null;
        }

        return new HolonomicTrajectory(
            samples.stream().map(sample -> sample.relativeTo(currRequest.fieldOrigin)).toList());
    }   //findRoute

    /**
     * This method finds a route for a robot that is in a blocked area: straight to the closest free place, stop, and
     * from there to the target.
     *
     * @param currRequest specifies what to find.
     * @return route in our field frame, null if there is none.
     */
    private HolonomicTrajectory findRouteFromFreePlace(Request currRequest)
    {
        Pose2d start = currRequest.start, freePlace = null;
        double minDistance = Double.POSITIVE_INFINITY;

        for (int y = 0; y < blocked.length; y++)
        {
            for (int x = 0; x < blocked[y].length; x++)
            {
                Pose2d place = new Pose2d((x + 0.5)*cellSize, (y + 0.5)*cellSize, start.getRotation());
                double distance = place.getTranslation().getDistance(start.getTranslation());

                if (!blocked[y][x] && distance < minDistance)
                {
                    minDistance = distance;
                    freePlace = place;
                }
            }
        }
        if (freePlace == null) return null;

        // The free place is not blocked, so this doesn't come here again.
        HolonomicTrajectory rest = findRoute(
            new Request(currRequest.fieldOrigin, freePlace, Translation2d.ZERO, currRequest.target));
        if (rest == null) return null;

        List<HolonomicSample> samples = new ArrayList<>();
        for (HolonomicSample sample: createShortRoute(start, freePlace))
        {
            samples.add(sample.relativeTo(currRequest.fieldOrigin));
        }
        double startTime = samples.remove(samples.size() - 1).time;
        for (HolonomicSample sample: rest.getSamples())
        {
            samples.add(
                new HolonomicSample(startTime + sample.time, sample.pose, sample.velocity, sample.acceleration));
        }

        return new HolonomicTrajectory(samples);
    }   //findRouteFromFreePlace

    /**
     * This method lets PathPlanner search and waits for the result. PathPlanner improves its path several times, and
     * the last one that stays away from the obstacles is used.
     *
     * @param currRequest specifies what to find.
     * @return samples of the route, null if there is none in time. If all of them go through an obstacle, the last one.
     */
    private List<HolonomicSample> searchRoute(Request currRequest)
    {
        GoalEndState endState = new GoalEndState(0.0, currRequest.target.getRotation());
        List<HolonomicSample> route = null;
        boolean found = false;
        boolean improving = false;
        long endTime = System.nanoTime() + MAX_SEARCH_NANOS;

        // PathPlanner ignores a start in the same cell as the last one, and would keep the old start position. So give
        // it another one first.
        pathfinder.setStartPosition(currRequest.target.getTranslation());
        pathfinder.setStartPosition(currRequest.start.getTranslation());
        pathfinder.setGoalPosition(currRequest.target.getTranslation());
        while (System.nanoTime() - endTime < 0)
        {
            if (pathfinder.isNewPathAvailable())
            {
                PathPlannerPath newPath = pathfinder.getCurrentPath(constraints, endState);
                // It can still be the result of the search before.
                if (newPath != null && isPathOf(currRequest, newPath))
                {
                    List<HolonomicSample> samples = createSamples(currRequest, newPath);

                    boolean isFree = samples != null && findObstacle(samples) == null;

                    if (isFree || !found) route = samples;
                    found |= isFree;
                    if (!improving) endTime = Math.min(endTime, System.nanoTime() + IMPROVE_NANOS);
                    improving = true;
                }
            }

            try
            {
                Thread.sleep(1);
            }
            catch (InterruptedException e)
            {
                // The thread is told to end.
                Thread.currentThread().interrupt();
                return null;
            }
        }

        return route;
    }   //searchRoute

    /**
     * This method checks if a path belongs to a request.
     *
     * @param currRequest specifies the request.
     * @param path specifies the path of PathPlanner.
     * @return true if it starts and ends where the request says, false otherwise.
     */
    private static boolean isPathOf(Request currRequest, PathPlannerPath path)
    {
        List<Waypoint> waypoints = path.getWaypoints();

        return waypoints.get(0).anchor().getDistance(currRequest.start.getTranslation()) < POSITION_TOLERANCE &&
               waypoints.get(waypoints.size() - 1).anchor().getDistance(currRequest.target.getTranslation()) <
               POSITION_TOLERANCE;
    }   //isPathOf

    /**
     * This method calculates the timing of a path with PathPlanner.
     *
     * @param currRequest specifies the start of the path.
     * @param path specifies the path of PathPlanner.
     * @return samples, null if the path can't be driven.
     */
    private List<HolonomicSample> createSamples(Request currRequest, PathPlannerPath path)
    {
        // PathPlanner thinks that a robot can change its direction at once. So give it only the velocity that the
        // robot has in the direction of the route.
        Waypoint first = path.getWaypoints().get(0);
        Translation2d direction = first.nextControl().minus(first.anchor());
        direction = direction.div(direction.getNorm());
        Translation2d velocity = direction.times(Math.max(currRequest.startVelocity.dot(direction), 0.0));
        Rotation2d heading = currRequest.start.getRotation();

        return toSamples(
            path.generateTrajectory(
                new ChassisVelocities(velocity.getX(), velocity.getY(), 0.0).toRobotRelative(heading), heading,
                robotConfig).getStates());
    }   //createSamples

    /**
     * This method converts the states of PathPlanner, which have no accelerations.
     *
     * @param states specifies the states.
     * @return samples, null if the trajectory can't be driven.
     */
    private static List<HolonomicSample> toSamples(List<PathPlannerTrajectoryState> states)
    {
        List<PathPlannerTrajectoryState> newStates = new ArrayList<>(states.size());
        List<HolonomicSample> samples = new ArrayList<>(states.size());

        for (PathPlannerTrajectoryState state: states)
        {
            if (!Double.isFinite(state.timeSeconds)) return null;
            // PathPlanner repeats a time where the robot doesn't move.
            if (newStates.isEmpty() ||
                state.timeSeconds - newStates.get(newStates.size() - 1).timeSeconds > MIN_TIME_STEP)
            {
                newStates.add(state);
            }
        }
        if (newStates.size() < 2) return null;

        for (int i = 0; i < newStates.size(); i++)
        {
            PathPlannerTrajectoryState state = newStates.get(i);
            ChassisVelocities velocity = new ChassisVelocities(state.fieldSpeeds.vx, state.fieldSpeeds.vy, 0.0);
            ChassisAccelerations acceleration = new ChassisAccelerations();

            if (i + 1 < newStates.size())
            {
                PathPlannerTrajectoryState next = newStates.get(i + 1);
                double dt = next.timeSeconds - state.timeSeconds;

                // The times of PathPlanner are for a robot that speeds up in a straight line to the next state.
                Translation2d acceleration2d =
                    new Translation2d((next.linearVelocity - state.linearVelocity)/dt, state.heading);

                acceleration.ax = acceleration2d.getX();
                acceleration.ay = acceleration2d.getY();
                // The turn rate of PathPlanner doesn't match its headings if the robot turns a lot on a short way.
                velocity.omega = next.pose.getRotation().minus(state.pose.getRotation()).getRadians()/dt;
            }
            samples.add(new HolonomicSample(state.timeSeconds, state.pose, velocity, acceleration));
        }

        return samples;
    }   //toSamples

    /**
     * This method checks a route with the map. If there is no way to the target, PathPlanner returns a straight line
     * through the obstacles. It also rounds the corners of a good route, sometimes too much.
     *
     * @param samples specifies the route in the frame of PathPlanner.
     * @return first place that is in an obstacle in the frame of PathPlanner, null if there is none.
     */
    Translation2d findObstacle(List<HolonomicSample> samples)
    {
        boolean wasFree = false;

        for (HolonomicSample sample: samples)
        {
            boolean isInside = isDeepInside(sample.pose.getX(), sample.pose.getY());

            // A robot that touches an obstacle starts in a blocked cell and may drive out of it.
            if (isInside && wasFree) return sample.pose.getTranslation();
            if (!isInside) wasFree = true;
        }

        return null;
    }   //findObstacle

    /**
     * This method checks if a place is in an obstacle and no free place is near.
     *
     * @param x specifies the X position in the frame of PathPlanner in meters.
     * @param y specifies the Y position in the frame of PathPlanner in meters.
     * @return true if it is, false otherwise.
     */
    private boolean isDeepInside(double x, double y)
    {
        boolean isInside = true;

        for (int i = -1; i <= 1 && isInside; i++)
        {
            for (int j = -1; j <= 1 && isInside; j++)
            {
                isInside = isCellBlocked(x + i*MAX_CORNER_CUT, y + j*MAX_CORNER_CUT);
            }
        }

        return isInside;
    }   //isDeepInside

    /**
     * This method creates a straight route from standing still, for a short distance or a turn in place.
     *
     * @param start specifies the start in the frame of PathPlanner.
     * @param target specifies the target in the frame of PathPlanner.
     * @return samples of the route.
     */
    private List<HolonomicSample> createShortRoute(Pose2d start, Pose2d target)
    {
        Translation2d movement = target.getTranslation().minus(start.getTranslation());
        double turn = target.getRotation().minus(start.getRotation()).getRadians();
        // The profile goes from 0 to 1, so that the movement and the turn end together. The slower one decides.
        double distance = Math.max(movement.getNorm(), POSITION_TOLERANCE);
        double angle = Math.max(Math.abs(turn), POSITION_TOLERANCE);
        TrapezoidProfile profile = TrapezoidProfile.generate(
            new TrapezoidProfile.Constraints(
                Math.min(constraints.maxVelocityMPS()/distance, constraints.maxAngularVelocityRadPerSec()/angle),
                Math.min(
                    constraints.maxAccelerationMPSSq()/distance,
                    constraints.maxAngularAccelerationRadPerSecSq()/angle)),
            new TrapezoidProfile.State(0.0, 0.0), new TrapezoidProfile.State(1.0, 0.0));
        int steps = (int) Math.ceil(profile.duration()/SAMPLE_PERIOD);
        double dt = profile.duration()/steps;
        List<HolonomicSample> samples = new ArrayList<>(steps + 1);

        for (int i = 0; i <= steps; i++)
        {
            TrapezoidProfileSample state = profile.sampleAt(i*dt);
            double acceleration = i < steps? (profile.sampleAt((i + 1)*dt).velocity - state.velocity)/dt: 0.0;

            samples.add(
                new HolonomicSample(
                    i*dt,
                    new Pose2d(
                        start.getTranslation().plus(movement.times(state.position)),
                        start.getRotation().plus(Rotation2d.fromRadians(turn*state.position))),
                    new ChassisVelocities(
                        movement.getX()*state.velocity, movement.getY()*state.velocity, turn*state.velocity),
                    new ChassisAccelerations(
                        movement.getX()*acceleration, movement.getY()*acceleration, turn*acceleration)));
        }

        return samples;
    }   //createShortRoute

}   //class PathPlannerSearch
