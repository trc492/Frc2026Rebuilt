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
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfileSample;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Filesystem;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcField;
import trclib.robotcore.TrcPeriodicThread;

/**
 * This class finds a way around the obstacles of the field with PathPlanner. It is the only class that uses
 * PathPlanner, and it only uses its search and its timing: PathPlanner never drives the robot.
 * <p>
 * The obstacles are the ones of PathPlanner's own map, deploy/pathplanner/navgrid.json. Edit it with the PathPlanner
 * app. It must leave room for the size of the robot, because PathPlanner only looks at the center of the robot.
 */
public class PathPlannerSearch implements RoutePlanner
{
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
    // A robot that is slower in a wrong direction gets back to its route in a few inches.
    private static final double MAX_SIDE_VELOCITY = 1.5;        // in meters per second

    /**
     * This class contains what one search must find, in the units and the field frame of PathPlanner.
     */
    private record Request(Pose2d fieldOrigin, Pose2d start, Translation2d startVelocity, Pose2d target)
    {
    }   //record Request

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final String instanceName;
    private final RobotConfig robotConfig;
    private final PathConstraints constraints;
    private final boolean[][] blocked;
    private final double cellSize;
    private final LocalADStar pathfinder;
    // Guarded by the lock of this object.
    private Request request = null;
    private Status status = Status.NO_ROUTE;
    private HolonomicTrajectory route = null;

    /**
     * Constructor: Creates an instance of the object. It reads a file, so create it when the robot program starts.
     *
     * @param instanceName specifies the instance name.
     * @param robotConfig specifies the mass, wheels and motors of the robot for PathPlanner.
     * @param constraints specifies the highest velocities and accelerations of a route for PathPlanner.
     * @throws IOException if the map is missing or damaged. PathPlanner would plan as if the field were empty.
     * @throws IllegalArgumentException if PathPlanner thinks that the robot is too weak to drive.
     */
    public PathPlannerSearch(String instanceName, RobotConfig robotConfig, PathConstraints constraints)
        throws IOException
    {
        this.instanceName = instanceName;
        this.robotConfig = robotConfig;
        this.constraints = constraints;

        // PathPlanner takes the motor current at the max drive velocity for friction. If the current limit leaves
        // nothing for acceleration, its routes would take no time at all.
        ModuleConfig wheels = robotConfig.moduleConfig;
        if (wheels.driveMotor.getTorque(wheels.driveCurrentLimit) <= wheels.torqueLoss)
        {
            throw new IllegalArgumentException(
                instanceName + ": the drive current limit is too low for the max drive velocity.");
        }

        Path mapFile = Filesystem.getDeployDirectory().toPath().resolve("pathplanner").resolve("navgrid.json");
        try
        {
            Map<String, Object> map = JsonMapper.builder().build().fromJsonObject(Files.readString(mapFile));
            List<?> rows = (List<?>) map.get("grid");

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
        if (first != null) findRoute(new Request(Pose2d.ZERO, first, Translation2d.ZERO, last));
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
        Field field = TrcField.getField();
        // PathPlanner measures from the right corner of the blue alliance wall. This is our origin seen from there.
        Pose2d fieldOrigin = field.getOrigin().toPose2d().relativeTo(
            new Pose2d(field.getFieldLength()/2.0, field.getFieldWidth()/2.0, Rotation2d.PI));
        Pose2d start = toPathPlannerFrame(fieldOrigin, startPose), target = toPathPlannerFrame(fieldOrigin, targetPose);
        Translation2d velocity = new Translation2d(
            UnitConversions.inchesToMeters(startVelocity.x), UnitConversions.inchesToMeters(startVelocity.y));

        route = null;
        if (isBlocked(target.getX(), target.getY(), 0))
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
     * @param depth specifies how many cells the place must be inside the blocked area, 0 for any blocked cell.
     * @return true if it is blocked, false if it is free. An invalid position (NaN) is blocked.
     */
    private boolean isBlocked(double x, double y, int depth)
    {
        if (!Double.isFinite(x) || !Double.isFinite(y)) return true;

        int column = (int) Math.floor(x/cellSize), row = (int) Math.floor(y/cellSize);
        for (int i = row - depth; i <= row + depth; i++)
        {
            for (int j = column - depth; j <= column + depth; j++)
            {
                if (i >= 0 && i < blocked.length && j >= 0 && j < blocked[i].length && !blocked[i][j]) return false;
            }
        }

        return true;
    }   //isBlocked

    /**
     * This method runs on the search thread. It works on one request until it is done, which can take longer than the
     * interval of the thread.
     *
     * @param context specifies the context of the thread (not used).
     */
    private void searchTask(Object context)
    {
        Request currRequest;
        HolonomicTrajectory newRoute = null;
        Status newStatus = Status.NO_ROUTE;

        synchronized (this)
        {
            currRequest = request;
        }
        if (currRequest == null) return;

        try
        {
            newRoute = findRoute(currRequest);
            if (newRoute != null)
            {
                newStatus = getSideVelocity(currRequest, newRoute) <= MAX_SIDE_VELOCITY? Status.FOUND: Status.TOO_FAST;
            }
        }
        catch (RuntimeException e)
        {
            // An error in PathPlanner must not end this thread.
            tracer.traceErr(instanceName, "PathPlanner failed: " + e);
        }

        synchronized (this)
        {
            // Another search may have replaced this one.
            if (request == currRequest)
            {
                request = null;
                route = newStatus == Status.FOUND? newRoute: null;
                status = newStatus;
            }
        }
    }   //searchTask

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
            PathPlannerPath path = searchPath(currRequest);
            if (path == null) return null;

            // PathPlanner thinks that a robot can change its direction at once. So give it only the velocity that the
            // robot has in the direction of the route.
            Waypoint first = path.getWaypoints().get(0);
            Translation2d direction = first.nextControl().minus(first.anchor());
            direction = direction.div(direction.getNorm());
            Translation2d velocity = direction.times(Math.max(currRequest.startVelocity.dot(direction), 0.0));
            Rotation2d heading = currRequest.start.getRotation();

            samples = toSamples(
                path.generateTrajectory(
                    new ChassisVelocities(velocity.getX(), velocity.getY(), 0.0).toRobotRelative(heading), heading,
                    robotConfig).getStates());
            if (samples == null || crossesObstacle(samples)) return null;
        }

        return new HolonomicTrajectory(
            samples.stream().map(sample -> sample.relativeTo(currRequest.fieldOrigin)).toList());
    }   //findRoute

    /**
     * This method calculates how fast the robot moves in a direction that is not the one of its route.
     *
     * @param currRequest specifies what was searched.
     * @param newRoute specifies the route in our field frame.
     * @return velocity in meters per second.
     */
    private static double getSideVelocity(Request currRequest, HolonomicTrajectory newRoute)
    {
        ChassisVelocities velocity = newRoute.start().velocity;
        Translation2d robotVelocity =
            currRequest.startVelocity.rotateBy(currRequest.fieldOrigin.getRotation().unaryMinus());

        return Math.hypot(robotVelocity.getX() - velocity.vx, robotVelocity.getY() - velocity.vy);
    }   //getSideVelocity

    /**
     * This method lets PathPlanner search and waits for the result.
     *
     * @param currRequest specifies what to find.
     * @return path of PathPlanner, null if it has none in time.
     */
    private PathPlannerPath searchPath(Request currRequest)
    {
        GoalEndState endState = new GoalEndState(0.0, currRequest.target.getRotation());
        PathPlannerPath path = null;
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
                    if (path == null) endTime = Math.min(endTime, System.nanoTime() + IMPROVE_NANOS);
                    path = newPath;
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

        return path;
    }   //searchPath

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
     * through the obstacles. It also rounds the corners of a good route a bit, which may touch a blocked cell.
     *
     * @param samples specifies the route in the frame of PathPlanner.
     * @return true if it goes through an obstacle, false otherwise.
     */
    boolean crossesObstacle(List<HolonomicSample> samples)
    {
        boolean wasFree = false;

        for (HolonomicSample sample: samples)
        {
            Translation2d position = sample.pose.getTranslation();
            boolean isInside = isBlocked(position.getX(), position.getY(), 1);

            // A robot that touches an obstacle starts in a blocked cell and may drive out of it.
            if (isInside && wasFree) return true;
            if (!isInside) wasFree = true;
        }

        return false;
    }   //crossesObstacle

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
