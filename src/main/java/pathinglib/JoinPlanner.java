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

import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.util.UnitConversions;

import java.util.ArrayList;
import java.util.List;

import trclib.pathdrive.TrcPose2d;

/**
 * This class finds the best way of a moving robot back into an interrupted trajectory. It simulates several hundred
 * ways in which the robot steers to a target that moves along the trajectory, and compares their costs. So many are
 * only possible because nothing is created for a way: the trajectory and the ways are in arrays, in inches, degrees
 * and seconds. One object is for one search.
 */
class JoinPlanner
{
    private static final double SAMPLE_PERIOD = 0.02;       // in seconds
    private static final int MAX_SAMPLES = 200;
    private static final double DELAY_STEP = 0.1;           // in seconds
    // The target on the trajectory waits if the robot is this far away. A short distance brings the robot back to where
    // it left, a long one lets it cut the corner.
    private static final double[] MAX_TARGET_DISTANCES = {24.0, 40.0, 70.0, 120.0}; // in inches
    // The target also waits if the robot must turn this much. With the large one the robot turns on the way instead.
    private static final double[] MAX_TARGET_TURNS = {60.0, 150.0};                 // in degrees
    // Ways around a corner first steer in one of several directions for a moment, or brake.
    private static final int AWAY_DIRECTIONS = 8;
    private static final double[] AWAY_TIMES = {0.15, 0.3, 0.45, 0.6};              // in seconds
    private static final double[] AWAY_TARGET_DISTANCES = {24.0, 70.0};             // in inches
    private static final double AWAY_DELAY_STEP = 0.3;      // in seconds
    // Around a corner the trajectory itself often shows the way, so the target can also start before the interruption.
    private static final double MAX_LOOKBACK_TIME = 0.6;    // in seconds
    // A robot that starts at a blocked place may not get deeper into the obstacle.
    private static final double MAX_DEPTH = 60.0;           // in inches
    private static final double DEPTH_STEP = 1.0;           // in inches
    private static final int DEPTH_DIRECTIONS = 16;
    // Of two ways that take about the same time, the one that turns less is easier to drive.
    private static final double TURN_COST = 0.12;           // in seconds per radian
    private static final double MIN_DIRECTION_VELOCITY = 10.0;  // in inches per second
    private static final double MAX_SMALL_ANGLE = 0.1;      // in radians
    // The robot is back if it is this close. TrajectoryDrive corrects the rest.
    private static final double MAX_JOIN_DISTANCE = 1.5;    // in inches
    private static final double MAX_JOIN_TURN = 5.0;        // in degrees
    private static final double MAX_JOIN_VELOCITY = 15.0;   // in inches per second
    private static final double MAX_JOIN_TURN_RATE = 45.0;  // in degrees per second
    // A trajectory that ends while moving is done as soon as the robot gets to its end, at any speed.
    private static final double MAX_END_DISTANCE = 4.0;     // in inches
    private static final double APPROACH_KP = 8.0;          // per second
    // A place of the trajectory is missed if the robot doesn't get this close to it, about half of its size.
    private static final double MAX_MISS_DISTANCE = 12.0;   // in inches
    private static final double MAX_MISS_TURN = 45.0;       // in degrees
    // The map keeps a distance from the obstacles that the trajectory may not keep. This close to the trajectory the
    // robot may drive anyway, but only if it is turned like there. Otherwise a corner could hit the obstacle.
    private static final double MAX_PLANNED_DISTANCE = 2.0; // in inches
    private static final double MAX_PLANNED_TURN = 15.0;    // in degrees
    // How much of the acceleration of a wheel a turn can get while the robot wants to drive faster too. With a small
    // part the robot is faster, with a large one it is better at turning in time.
    private static final double[] TURN_SHARES = {0.15, 0.5};

    /**
     * This interface checks a place in the map.
     */
    @FunctionalInterface
    interface Obstacles
    {
        /**
         * This method checks if the center of the robot must not be at a place.
         *
         * @param x specifies the field X position in inches.
         * @param y specifies the field Y position in inches.
         * @return true if it must not, false if the place is free.
         */
        boolean isBlocked(double x, double y);
    }   //interface Obstacles

    /**
     * This class contains places with the velocity there, one for each sample period.
     */
    private static class Track
    {
        final double[] x, y, heading, xVel, yVel, turnRate;
        int size = 0;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param capacity specifies the highest number of places.
         */
        Track(int capacity)
        {
            x = new double[capacity];
            y = new double[capacity];
            heading = new double[capacity];
            xVel = new double[capacity];
            yVel = new double[capacity];
            turnRate = new double[capacity];
        }   //Track

        /**
         * This method adds a place at the end.
         *
         * @param newX specifies the X position.
         * @param newY specifies the Y position.
         * @param newHeading specifies the heading.
         * @param newXVel specifies the X velocity.
         * @param newYVel specifies the Y velocity.
         * @param newTurnRate specifies the turn rate.
         */
        void add(double newX, double newY, double newHeading, double newXVel, double newYVel, double newTurnRate)
        {
            x[size] = newX;
            y[size] = newY;
            heading[size] = newHeading;
            xVel[size] = newXVel;
            yVel[size] = newYVel;
            turnRate[size] = newTurnRate;
            size++;
        }   //add

        /**
         * This method checks if one of the places is close to another one.
         *
         * @param otherX specifies the X position of the other place.
         * @param otherY specifies the Y position of the other place.
         * @param otherHeading specifies the heading there.
         * @param maxDistance specifies the distance that is close.
         * @param maxTurn specifies how different the heading may be.
         * @return true if one is, false otherwise.
         */
        boolean isNear(double otherX, double otherY, double otherHeading, double maxDistance, double maxTurn)
        {
            for (int i = 0; i < size; i++)
            {
                double dx = x[i] - otherX, dy = y[i] - otherY;
                if (dx*dx + dy*dy <= maxDistance*maxDistance &&
                    Math.abs(wrapAngle(heading[i] - otherHeading)) <= maxTurn)
                {
                    return true;
                }
            }
            return false;
        }   //isNear

        /**
         * This method calculates how much the direction of travel changes from one place to the next.
         *
         * @param index specifies the index of the first place.
         * @return change in radians, 0.0 if the robot almost stands still, because then the direction means nothing.
         */
        double getDirectionChange(int index)
        {
            double x1 = xVel[index], y1 = yVel[index], x2 = xVel[index + 1], y2 = yVel[index + 1];
            double square1 = x1*x1 + y1*y1, square2 = x2*x2 + y2*y2;

            if (Math.min(square1, square2) < MIN_DIRECTION_VELOCITY*MIN_DIRECTION_VELOCITY) return 0.0;

            double cross = Math.abs(x1*y2 - y1*x2), dot = x1*x2 + y1*y2;
            // A small angle is the same as its sine, and atan2 is slow.
            return dot > 0.0 && cross < MAX_SMALL_ANGLE*dot? cross/Math.sqrt(square1*square2): Math.atan2(cross, dot);
        }   //getDirectionChange

    }   //class Track

    private final ResumePoint point;
    private final ResumePoint.JoinLimits limits;
    private final double missedPathCost;
    private final Obstacles obstacles;
    // The whole trajectory, and the part after the interruption with the time between two of its places. It starts a
    // bit earlier.
    private final Track planned, rest;
    private final double restPeriod, lookbackTime;
    // For each place of the rest: the highest planned speed from there on, how much the direction still changes, and
    // the last place that is close enough to not miss this one.
    private final double[] maxSpeed, changeLeft;
    private final int[] lastNear;
    private final double startDepth;
    private final double startX, startY, startHeading, startXVel, startYVel, startTurnRate;
    private Track way = new Track(MAX_SAMPLES), bestWay = new Track(MAX_SAMPLES);
    private double bestCost = Double.POSITIVE_INFINITY;
    private double bestTargetTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param point specifies the trajectory and where it was interrupted.
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param robotVelocity specifies its velocity in field directions, in inches and degrees per second.
     * @param limits specifies what the robot can do.
     * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory.
     * @param obstacles specifies the map.
     */
    JoinPlanner(
        ResumePoint point, TrcPose2d robotPose, TrcPose2d robotVelocity, ResumePoint.JoinLimits limits,
        double missedPathCost, Obstacles obstacles)
    {
        this.point = point;
        this.limits = limits;
        this.missedPathCost = missedPathCost;
        this.obstacles = obstacles;
        startX = robotPose.x;
        startY = robotPose.y;
        startHeading = robotPose.angle;
        startXVel = robotVelocity.x;
        startYVel = robotVelocity.y;
        startTurnRate = robotVelocity.angle;
        startDepth = getStartDepth();

        lookbackTime = Math.min(point.time(), MAX_LOOKBACK_TIME);
        double restDuration = Math.max(point.trajectory().duration() - point.time(), 0.0) + lookbackTime;
        int steps = Math.max((int) Math.ceil(restDuration/SAMPLE_PERIOD), 1);
        restPeriod = restDuration/steps;
        rest = createTrack(point.time() - lookbackTime, restPeriod, steps);
        planned = createTrack(
            0.0, SAMPLE_PERIOD, (int) Math.ceil(point.trajectory().duration()/SAMPLE_PERIOD));

        maxSpeed = new double[rest.size];
        changeLeft = new double[rest.size];
        lastNear = new int[rest.size];
        for (int i = rest.size - 1; i >= 0; i--)
        {
            boolean isLast = i == rest.size - 1;

            maxSpeed[i] = Math.max(Math.hypot(rest.xVel[i], rest.yVel[i]), isLast? 0.0: maxSpeed[i + 1]);
            changeLeft[i] = isLast? 0.0: changeLeft[i + 1] + rest.getDirectionChange(i);
            lastNear[i] = rest.size - 1;
            while (!isPickedUp(i, rest, lastNear[i])) lastNear[i]--;
        }
    }   //JoinPlanner

    /**
     * This method copies a part of the trajectory.
     *
     * @param startTime specifies the time in the trajectory of the first place in seconds.
     * @param period specifies the time between two places in seconds.
     * @param steps specifies the number of places after the first one.
     * @return places of the trajectory. They stay at its end if there are more.
     */
    private Track createTrack(double startTime, double period, int steps)
    {
        Track track = new Track(steps + 1);
        TrajectoryDrive.Setpoint setpoint = new TrajectoryDrive.Setpoint();

        for (int i = 0; i <= steps; i++)
        {
            setpoint.update(
                point.trajectory().getSamples(), Math.min(startTime + i*period, point.trajectory().duration()));
            track.add(
                setpoint.x, setpoint.y, setpoint.heading, setpoint.xVel, setpoint.yVel, setpoint.turnRate);
        }

        return track;
    }   //createTrack

    /**
     * This method looks for the way with the lowest cost: the time until the end of the trajectory, plus the cost of
     * the part of the trajectory that the robot misses, and of the turns.
     *
     * @param lookaheadTime specifies how much later than the interruption the robot may come back in seconds.
     * @return trajectory with the way back and the rest, its time starts at 0. Null if there is no free way.
     */
    ResumePoint findBest(double lookaheadTime)
    {
        for (double targetDistance: MAX_TARGET_DISTANCES)
        {
            for (double targetTurn: MAX_TARGET_TURNS)
            {
                for (double turnShare: TURN_SHARES)
                {
                    for (double delay = 0.0; delay <= lookaheadTime; delay += DELAY_STEP)
                    {
                        tryWay(delay, targetDistance, targetTurn, turnShare, 0.0, 0.0);
                    }
                }
            }
        }
        for (int i = 0; i <= AWAY_DIRECTIONS; i++)
        {
            for (double awayTime: AWAY_TIMES)
            {
                for (double targetDistance: AWAY_TARGET_DISTANCES)
                {
                    for (double delay = -lookbackTime; delay <= lookaheadTime; delay += AWAY_DELAY_STEP)
                    {
                        tryWay(
                            delay, targetDistance, MAX_TARGET_TURNS[0], TURN_SHARES[0], awayTime,
                            i < AWAY_DIRECTIONS? i*2.0*Math.PI/AWAY_DIRECTIONS: Double.NaN);
                    }
                }
            }
        }

        return bestCost < Double.POSITIVE_INFINITY?
            point.append(
                toSamples(bestWay), (bestWay.size - 1)*SAMPLE_PERIOD, point.time() - lookbackTime + bestTargetTime):
            null;
    }   //findBest

    /**
     * This method calculates how deep the robot is in a blocked part of the map.
     *
     * @return about the distance to the closest free place in inches, 0.0 if the robot is at a free place.
     */
    private double getStartDepth()
    {
        double depth = 0.0;

        if (obstacles.isBlocked(startX, startY))
        {
            do
            {
                depth += DEPTH_STEP;
            } while (depth < MAX_DEPTH && !isFreePlaceNear(startX, startY, depth));
        }

        return depth;
    }   //getStartDepth

    /**
     * This method checks if there is a free place at a distance.
     *
     * @param x specifies the X position in inches.
     * @param y specifies the Y position in inches.
     * @param distance specifies the distance in inches.
     * @return true if there is one, false otherwise.
     */
    private boolean isFreePlaceNear(double x, double y, double distance)
    {
        boolean found = false;

        for (int i = 0; i < DEPTH_DIRECTIONS && !found; i++)
        {
            double direction = i*2.0*Math.PI/DEPTH_DIRECTIONS;
            found = !obstacles.isBlocked(x + distance*Math.cos(direction), y + distance*Math.sin(direction));
        }

        return found;
    }   //isFreePlaceNear

    /**
     * This method simulates one way back and keeps it if it is better than the best one.
     *
     * @param delay specifies how much later than the interruption the target starts in seconds, can be negative.
     * @param maxTargetDistance specifies the distance to the robot where the target waits in inches.
     * @param maxTargetTurn specifies the turn of the robot where the target waits in degrees.
     * @param turnShare specifies how much of the acceleration of a wheel a turn can get at least, 0.0 to 1.0.
     * @param awayTime specifies how long the robot steers in another direction first in seconds.
     * @param awayDirection specifies that direction in radians, NaN to brake.
     */
    private void tryWay(
        double delay, double maxTargetDistance, double maxTargetTurn, double turnShare, double awayTime,
        double awayDirection)
    {
        double duration = restPeriod*(rest.size - 1);
        double targetTime = Math.min(lookbackTime + delay, duration);
        double x = startX, y = startY, heading = startHeading;
        double xVel = startXVel, yVel = startYVel, turnRate = startTurnRate;
        // The planned speeds are ones that the robot can drive.
        double maxVelocity = Math.max(maxSpeed[toIndex(targetTime)], Math.hypot(xVel, yVel));
        double awayXVel = Double.isNaN(awayDirection)? 0.0: maxVelocity*Math.cos(awayDirection);
        double awayYVel = Double.isNaN(awayDirection)? 0.0: maxVelocity*Math.sin(awayDirection);
        double changes = 0.0;
        boolean joined = false, wasFree = startDepth == 0.0;

        way.size = 0;
        while (!joined)
        {
            double wayTime = way.size*SAMPLE_PERIOD;
            // The target is never faster than planned, so a way that is too slow already can't get faster again.
            if (way.size == MAX_SAMPLES - 1 || wayTime + duration - targetTime + TURN_COST*changes >= bestCost) return;

            // A robot that touches an obstacle starts at a blocked place and may drive out of it.
            if (!obstacles.isBlocked(x, y))
            {
                wasFree = true;
            }
            else if ((wasFree || !isFreePlaceNear(x, y, startDepth)) &&
                     !planned.isNear(x, y, heading, MAX_PLANNED_DISTANCE, MAX_PLANNED_TURN))
            {
                return;
            }

            boolean atEnd = targetTime >= duration;
            int index = Math.min(toIndex(targetTime), rest.size - 2);
            double fraction = restPeriod > 0.0? targetTime/restPeriod - index: 1.0;
            double plannedXVel = interpolate(rest.xVel, index, fraction);
            double plannedYVel = interpolate(rest.yVel, index, fraction);
            double plannedTurnRate = interpolate(rest.turnRate, index, fraction);
            double dx = interpolate(rest.x, index, fraction) - x, dy = interpolate(rest.y, index, fraction) - y;
            double distance = Math.sqrt(dx*dx + dy*dy);
            double turn = wrapAngle(
                rest.heading[index] + fraction*wrapAngle(rest.heading[index + 1] - rest.heading[index]) - heading);

            // At the end of the trajectory there is nothing left to drive, so the robot must be almost at rest.
            boolean endsMoving = atEnd && Math.hypot(plannedXVel, plannedYVel) > MAX_JOIN_VELOCITY;
            joined =
                endsMoving && distance <= MAX_END_DISTANCE && Math.abs(turn) <= MAX_JOIN_TURN ||
                distance <= MAX_JOIN_DISTANCE && Math.abs(turn) <= MAX_JOIN_TURN &&
                Math.hypot((atEnd? 0.0: plannedXVel) - xVel, (atEnd? 0.0: plannedYVel) - yVel) <=
                    MAX_JOIN_VELOCITY &&
                (atEnd || Math.abs(plannedTurnRate - turnRate) <= MAX_JOIN_TURN_RATE);
            if (!joined)
            {
                boolean away = wayTime < awayTime;
                // Fraction of the planned speed of the target.
                double speed = atEnd && !endsMoving || away?
                    0.0: Math.max(1.0 - Math.max(distance/maxTargetDistance, Math.abs(turn)/maxTargetTurn), 0.0);
                double approach = distance > 0.0? getApproachSpeed(distance, limits.acceleration())/distance: 0.0;
                double newXVel = away? awayXVel: speed*plannedXVel + approach*dx;
                double newYVel = away? awayYVel: speed*plannedYVel + approach*dy;
                double newTurnRate = Math.clamp(
                    speed*plannedTurnRate +
                    Math.copySign(getApproachSpeed(Math.abs(turn), limits.turnAcceleration()), turn),
                    -limits.turnVelocity(), limits.turnVelocity());
                double newSpeed = Math.sqrt(newXVel*newXVel + newYVel*newYVel);
                double scale = maxVelocity/Math.max(newSpeed, maxVelocity);
                // A wheel gets the velocity of the robot and the one of the turn. Reduce both if it is too much.
                double wheelScale = getWheelScale(
                    scale*newSpeed, Math.max(Math.abs(newTurnRate), Math.abs(turnRate)), limits.wheelVelocity());
                double xAccel = (newXVel*scale*wheelScale - xVel)/SAMPLE_PERIOD;
                double yAccel = (newYVel*scale*wheelScale - yVel)/SAMPLE_PERIOD;
                double turnAccel = Math.clamp(
                    (newTurnRate*wheelScale - turnRate)/SAMPLE_PERIOD, -limits.turnAcceleration(),
                    limits.turnAcceleration());
                double driveWheelAccel = Math.sqrt(xAccel*xAccel + yAccel*yAccel);
                double turnWheelAccel = Math.toRadians(Math.abs(turnAccel))*limits.turnRadius();
                // The turn gets its share, and what driving leaves.
                double turnScale = Math.min(
                    Math.max(turnShare*limits.acceleration(), limits.acceleration() - driveWheelAccel)/
                    Math.max(turnWheelAccel, 1.0e-6), 1.0);
                double driveScale = Math.min(
                    (limits.acceleration() - turnScale*turnWheelAccel)/Math.max(driveWheelAccel, 1.0e-6), 1.0);

                way.add(x, y, heading, xVel, yVel, turnRate);
                if (way.size > 1) changes += way.getDirectionChange(way.size - 2);
                newXVel = xVel + xAccel*driveScale*SAMPLE_PERIOD;
                newYVel = yVel + yAccel*driveScale*SAMPLE_PERIOD;
                newTurnRate = turnRate + turnAccel*turnScale*SAMPLE_PERIOD;
                x += (xVel + newXVel)*SAMPLE_PERIOD/2.0;
                y += (yVel + newYVel)*SAMPLE_PERIOD/2.0;
                heading += (turnRate + newTurnRate)*SAMPLE_PERIOD/2.0;
                xVel = newXVel;
                yVel = newYVel;
                turnRate = newTurnRate;
                targetTime = Math.min(targetTime + speed*SAMPLE_PERIOD, duration);
            }
        }

        double cost =
            way.size*SAMPLE_PERIOD + duration - targetTime + TURN_COST*(changes + changeLeft[toIndex(targetTime)]);
        if (cost < bestCost) cost += missedPathCost*getMissedDistance(toIndex(targetTime));
        way.add(x, y, heading, xVel, yVel, turnRate);
        if (cost < bestCost)
        {
            Track oldWay = bestWay;

            bestCost = cost;
            bestTargetTime = targetTime;
            bestWay = way;
            way = oldWay;
        }
    }   //tryWay

    /**
     * This method calculates how much of the trajectory the robot misses on its way back, e.g. game pieces there.
     *
     * @param joinIndex specifies the index of the place where the robot is back.
     * @return length of the missed part in inches.
     */
    private double getMissedDistance(int joinIndex)
    {
        double missed = 0.0;

        for (int i = toIndex(lookbackTime) + 1; i <= joinIndex; i++)
        {
            boolean pickedUp = lastNear[i] >= joinIndex;

            // Every second place of the way is enough, the robot doesn't get far in between.
            for (int j = 0; j < way.size && !pickedUp; j += 2) pickedUp = isPickedUp(i, way, j);
            if (!pickedUp) missed += Math.hypot(rest.x[i] - rest.x[i - 1], rest.y[i] - rest.y[i - 1]);
        }

        return missed;
    }   //getMissedDistance

    /**
     * This method checks if a robot doesn't miss a place of the trajectory.
     *
     * @param index specifies the index of the place in the rest of the trajectory.
     * @param track specifies where the robot drives.
     * @param trackIndex specifies the index of the place where the robot is.
     * @return true if it doesn't miss it, false if it does.
     */
    private boolean isPickedUp(int index, Track track, int trackIndex)
    {
        double dx = track.x[trackIndex] - rest.x[index], dy = track.y[trackIndex] - rest.y[index];

        return dx*dx + dy*dy <= MAX_MISS_DISTANCE*MAX_MISS_DISTANCE &&
               Math.abs(wrapAngle(track.heading[trackIndex] - rest.heading[index])) <= MAX_MISS_TURN;
    }   //isPickedUp

    /**
     * This method converts the way back to the samples of a trajectory.
     *
     * @param track specifies the way back. Its last place is where the rest starts, so it gets no sample.
     * @return samples in the units of WPILib.
     */
    private List<HolonomicSample> toSamples(Track track)
    {
        List<HolonomicSample> samples = new ArrayList<>();

        for (int i = 0; i < track.size - 1; i++)
        {
            ChassisVelocities velocity = new ChassisVelocities(
                UnitConversions.inchesToMeters(track.xVel[i]), UnitConversions.inchesToMeters(track.yVel[i]),
                Math.toRadians(track.turnRate[i]));

            samples.add(
                new HolonomicSample(
                    i*SAMPLE_PERIOD, new TrcPose2d(track.x[i], track.y[i], track.heading[i]).toPose2d(), velocity,
                    new ChassisAccelerations(
                        UnitConversions.inchesToMeters(track.xVel[i + 1] - track.xVel[i])/SAMPLE_PERIOD,
                        UnitConversions.inchesToMeters(track.yVel[i + 1] - track.yVel[i])/SAMPLE_PERIOD,
                        Math.toRadians(track.turnRate[i + 1] - track.turnRate[i])/SAMPLE_PERIOD)));
        }

        return samples;
    }   //toSamples

    /**
     * This method finds the place of the rest for a time.
     *
     * @param time specifies the time since the interruption in seconds.
     * @return index of the last place that is not later.
     */
    private int toIndex(double time)
    {
        return restPeriod > 0.0? Math.min((int) (time/restPeriod + 1.0e-6), rest.size - 1): rest.size - 1;
    }   //toIndex

    /**
     * This method calculates a value between two places.
     *
     * @param values specifies the values of all places.
     * @param index specifies the index of the first one.
     * @param fraction specifies how far it is to the second one, 0.0 to 1.0.
     * @return value in between.
     */
    private static double interpolate(double[] values, int index, double fraction)
    {
        return values[index] + fraction*(values[index + 1] - values[index]);
    }   //interpolate

    /**
     * This method converts a turn to the shortest one with the same result.
     *
     * @param angle specifies the turn in degrees.
     * @return turn from -180 to 180 degrees.
     */
    private static double wrapAngle(double angle)
    {
        return angle - 360.0*Math.rint(angle/360.0);
    }   //wrapAngle

    /**
     * This method calculates how fast the robot may get closer to a target and still stop there.
     *
     * @param distance specifies the distance to the target.
     * @param acceleration specifies the highest acceleration.
     * @return speed, in the unit of the distance per second.
     */
    private static double getApproachSpeed(double distance, double acceleration)
    {
        // Close to the target the speed falls evenly with the distance, or it would never settle.
        return Math.min(APPROACH_KP*distance, Math.sqrt(acceleration*distance));
    }   //getApproachSpeed

    /**
     * This method calculates how much of a movement the wheels can do. It works for velocities and accelerations.
     *
     * @param movement specifies the movement of the robot in inches per second or per second squared.
     * @param turn specifies the turn in degrees per second or per second squared.
     * @param limit specifies what a wheel can do in the unit of the movement.
     * @return fraction of the movement and the turn, 1.0 if the wheels can do all of it.
     */
    private double getWheelScale(double movement, double turn, double limit)
    {
        return limit/Math.max(movement + Math.toRadians(Math.abs(turn))*limits.turnRadius(), limit);
    }   //getWheelScale

}   //class JoinPlanner
