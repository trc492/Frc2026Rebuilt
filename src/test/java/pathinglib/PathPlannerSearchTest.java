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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.fields.Field.OriginPosition;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcField;
import trclib.robotcore.TrcPeriodicThread;

/**
 * This class tests PathPlannerSearch with the map of the 2026 field. The positions of the hubs are the ones of their
 * AprilTags, so they are independent of the map. The tests write positions from the right corner of the blue wall.
 */
public class PathPlannerSearchTest
{
    private static final double FIELD_LENGTH = 651.22, FIELD_WIDTH = 317.69;    // in inches
    private static final double[] HUB_X = {182.11, 469.11};                     // in inches
    private static final double HUB_Y = FIELD_WIDTH/2.0;
    private static final double HUB_HALF_SIZE = 23.76;                          // in inches
    private static final double MAX_VELOCITY = 130.0;                           // in inches per second
    private static final TrcPose2d IN_FRONT_OF_HUB = new TrcPose2d(100.0, HUB_Y, 0.0);
    private static final TrcPose2d BEHIND_HUB = new TrcPose2d(280.0, HUB_Y, 90.0);
    private static PathPlannerSearch search;

    /**
     * This method creates the object, once because it starts threads.
     *
     * @throws IOException if the map can't be read.
     */
    @BeforeAll
    public static void setUpAll() throws IOException
    {
        TrcPeriodicThread.setRobotInitialized(true);
        search = createSearch(5.4);
    }   //setUpAll

    /**
     * This method creates the object to test.
     *
     * @param maxDriveVelocity specifies the max drive velocity for PathPlanner in meters per second.
     * @return created object.
     * @throws IOException if the map can't be read.
     */
    private static PathPlannerSearch createSearch(double maxDriveVelocity) throws IOException
    {
        return new PathPlannerSearch(
            "testSearch",
            new RobotConfig(
                60.0, 7.5,
                new ModuleConfig(
                    0.0493, maxDriveVelocity, 1.0, DCMotor.getKrakenX60Foc(1).withReduction(5.51), 55.0, 1),
                new Translation2d(0.28, 0.28), new Translation2d(0.28, -0.28), new Translation2d(-0.28, 0.28),
                new Translation2d(-0.28, -0.28)),
            new PathConstraints(MAX_VELOCITY*0.0254, MAX_VELOCITY*0.0254, 5.0, 10.0));
    }   //createSearch

    /**
     * This method selects the field frame of the 2026 robot.
     */
    @BeforeEach
    public void setUp()
    {
        TrcField.setField(Fields.FRC_2026_REBUILT_WELDED);
        TrcField.getField().setOrigin(OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
    }   //setUp

    /**
     * This method restores the default field frame, because it is shared by all tests.
     */
    @AfterEach
    public void tearDown()
    {
        TrcField.getField().setOrigin(OriginPosition.FIELD_CENTER);
    }   //tearDown

    /**
     * This method searches and waits for the result.
     *
     * @param start specifies the start pose.
     * @param velocity specifies the start velocity.
     * @param target specifies the target pose.
     * @return result of the search.
     * @throws InterruptedException if the test is stopped.
     */
    private static RoutePlanner.Status find(TrcPose2d start, TrcPose2d velocity, TrcPose2d target)
        throws InterruptedException
    {
        search.startSearch(start, velocity, target);
        for (int i = 0; i < 400 && search.getStatus() == RoutePlanner.Status.SEARCHING; i++) Thread.sleep(5);
        return search.getStatus();
    }   //find

    /**
     * This method searches for a route that must exist, from standing still.
     *
     * @param start specifies the start pose.
     * @param target specifies the target pose.
     * @return route.
     * @throws InterruptedException if the test is stopped.
     */
    private static HolonomicTrajectory findRoute(TrcPose2d start, TrcPose2d target) throws InterruptedException
    {
        assertEquals(RoutePlanner.Status.FOUND, find(start, new TrcPose2d(), target));
        return search.getRoute();
    }   //findRoute

    /**
     * This method checks that a route starts and ends where it must, and that TrajectoryDrive can follow it: no jumps,
     * and at rest at the end.
     *
     * @param route specifies the route.
     * @param start specifies the start pose.
     * @param target specifies the target pose.
     */
    private static void assertGoodRoute(HolonomicTrajectory route, TrcPose2d start, TrcPose2d target)
    {
        List<HolonomicSample> samples = route.getSamples();
        TrajectoryDrive.Setpoint setpoint = new TrajectoryDrive.Setpoint();
        double maxTurnRate = 0.0;

        assertPose(start, route.start().pose);
        assertPose(target, route.end().pose);
        assertEquals(0.0, samples.get(0).time);
        assertEquals(0.0, Math.hypot(route.end().velocity.vx, route.end().velocity.vy), 1.0e-6);
        for (int i = 1; i < samples.size(); i++)
        {
            HolonomicSample sample = samples.get(i);
            TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);

            // Just before the next sample, the setpoint must already be there. PathPlanner leaves out up to an inch
            // where the robot nearly stops in a sharp corner.
            setpoint.update(samples, sample.time - 1.0e-6);
            assertEquals(0.0, setpoint.getPositionError(pose), 1.0, "jump at " + sample.time);
            assertEquals(0.0, setpoint.getHeadingError(pose), 0.1, "heading jump at " + sample.time);
            assertTrue(Math.hypot(setpoint.xVel, setpoint.yVel) < MAX_VELOCITY + 1.0, "too fast at " + sample.time);
            maxTurnRate = Math.max(maxTurnRate, Math.abs(setpoint.turnRate));
        }
        // This is what the drive base can do.
        assertTrue(maxTurnRate < 400.0, "turns too fast: " + maxTurnRate);
    }   //assertGoodRoute

    /**
     * This method compares two poses.
     *
     * @param expected specifies the expected pose in inches and degrees.
     * @param actual specifies the pose in the units of WPILib.
     */
    private static void assertPose(TrcPose2d expected, Pose2d actual)
    {
        TrcPose2d pose = TrcPose2d.fromPose2d(actual);

        assertEquals(0.0, expected.distanceTo(pose), 0.1);
        assertEquals(0.0, Math.IEEEremainder(expected.angle - pose.angle, 360.0), 0.5);
    }   //assertPose

    /**
     * This method calculates how close the center of the robot gets to a hub.
     *
     * @param route specifies the route from the right corner of the blue wall.
     * @return distance in inches.
     */
    private static double getHubDistance(HolonomicTrajectory route)
    {
        double minDistance = Double.POSITIVE_INFINITY;

        for (HolonomicSample sample: route.getSamples())
        {
            TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);
            for (double hubX: HUB_X)
            {
                double dx = Math.max(Math.abs(pose.x - hubX) - HUB_HALF_SIZE, 0.0);
                double dy = Math.max(Math.abs(pose.y - HUB_Y) - HUB_HALF_SIZE, 0.0);
                minDistance = Math.min(minDistance, Math.hypot(dx, dy));
            }
        }

        return minDistance;
    }   //getHubDistance

    /**
     * This test drives from one side of the hub to the other, with the hub exactly in between.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void goesAroundHub() throws InterruptedException
    {
        HolonomicTrajectory route = findRoute(IN_FRONT_OF_HUB, BEHIND_HUB);

        assertGoodRoute(route, IN_FRONT_OF_HUB, BEHIND_HUB);
        // Half of the diagonal of the 34 inch robot, so it can turn while it passes.
        assertTrue(getHubDistance(route) > 24.0, "distance=" + getHubDistance(route));
    }   //goesAroundHub

    /**
     * This test drives from the blue wall past the corner of the hub. The first routes of PathPlanner cut that corner.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void doesNotCutCorner() throws InterruptedException
    {
        TrcPose2d start = new TrcPose2d(35.0, 149.0, 0.0), target = new TrcPose2d(395.0, 115.0, 0.0);
        HolonomicTrajectory route = findRoute(start, target);

        assertGoodRoute(route, start, target);
        assertTrue(getHubDistance(route) > 24.0, "distance=" + getHubDistance(route));
    }   //doesNotCutCorner

    /**
     * This test starts with the robot in front of the divider between the trench and the bump, with the target on the
     * other side of it. It must drive around the divider, whose sides are 50.7 and 62.3 inches from the wall.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void getsAwayFromObstacle() throws InterruptedException
    {
        for (TrcPose2d start: new TrcPose2d[] {
            new TrcPose2d(144.0, 257.0, 0.0), new TrcPose2d(149.0, 281.0, 30.0), new TrcPose2d(221.0, 61.0, 180.0)})
        {
            TrcPose2d target = new TrcPose2d(start.x < HUB_X[0]? 291.0: 100.0, HUB_Y, 90.0);
            HolonomicTrajectory route = findRoute(start, target);

            assertGoodRoute(route, start, target);
            assertTrue(getHubDistance(route) > 24.0, "distance=" + getHubDistance(route));
            for (HolonomicSample sample: route.getSamples())
            {
                TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);
                double wallDistance = Math.min(pose.y, FIELD_WIDTH - pose.y);

                assertFalse(
                    Math.abs(pose.x - HUB_X[0]) < 23.5 && wallDistance > 40.0 && wallDistance < 73.0,
                    "goes through the divider at " + pose);
            }
        }
    }   //getsAwayFromObstacle

    /**
     * This test searches between random free places, always with the same seed.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void randomRoutesMissHubs() throws InterruptedException
    {
        Random random = new Random(1);
        List<TrcPose2d> places = new ArrayList<>();
        double minDistance = Double.POSITIVE_INFINITY;

        for (int i = 0; i < 80; i++)
        {
            TrcPose2d place = new TrcPose2d(
                random.nextDouble()*FIELD_LENGTH, random.nextDouble()*FIELD_WIDTH, random.nextDouble()*360.0);
            if (find(IN_FRONT_OF_HUB, new TrcPose2d(), place) == RoutePlanner.Status.FOUND) places.add(place);
        }
        assertTrue(places.size() > 20, "free places: " + places.size());
        for (int i = 1; i < places.size(); i++)
        {
            HolonomicTrajectory route = findRoute(places.get(i - 1), places.get(i));

            assertGoodRoute(route, places.get(i - 1), places.get(i));
            minDistance = Math.min(minDistance, getHubDistance(route));
        }
        System.out.println("Closest to a hub: " + minDistance + " in");
        assertTrue(minDistance > 24.0, "distance=" + minDistance);
    }   //randomRoutesMissHubs

    /**
     * This test checks that the same places give a route in any field frame. From the field center, X and Y are
     * reversed.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void worksFromFieldCenter() throws InterruptedException
    {
        TrcPose2d start = new TrcPose2d(FIELD_LENGTH/2.0 - IN_FRONT_OF_HUB.x, 0.0, 180.0);
        TrcPose2d target = new TrcPose2d(FIELD_LENGTH/2.0 - BEHIND_HUB.x, 0.0, 270.0);

        TrcField.getField().setOrigin(OriginPosition.FIELD_CENTER);
        HolonomicTrajectory route = findRoute(start, target);
        assertGoodRoute(route, start, target);
        // It must go around: the hub is in the middle of the straight line.
        assertTrue(
            route.getSamples().stream().mapToDouble(sample -> Math.abs(sample.pose.getY())).max().orElseThrow() >
            (HUB_HALF_SIZE + 17.0)*0.0254);
    }   //worksFromFieldCenter

    /**
     * This test checks that a moving robot starts with the velocity that it has, in field directions, and that a
     * route in the other direction starts at rest.
     *
     * @param origin specifies the field frame.
     * @throws InterruptedException if the test is stopped.
     */
    @ParameterizedTest
    @EnumSource(value = OriginPosition.class, names = {"FIELD_CENTER", "BLUE_ALLIANCE_WALL_RIGHT_SIDE"})
    public void startsWithRobotVelocity(OriginPosition origin) throws InterruptedException
    {
        // The middle of the field is free in both frames.
        TrcField.getField().setOrigin(origin);
        Translation2d center = Pose2d.ZERO.relativeTo(
            TrcField.getField().getOrigin().toPose2d()).getTranslation();
        TrcPose2d middle = TrcPose2d.fromPose2d(new Pose2d(center, Rotation2d.fromDegrees(30.0)));

        assertEquals(
            RoutePlanner.Status.FOUND,
            find(middle, new TrcPose2d(60.0, 20.0, 45.0), new TrcPose2d(middle.x + 60.0, middle.y + 20.0, 30.0)));
        ChassisVelocities velocity = search.getRoute().start().velocity;
        assertEquals(60.0, velocity.vx/0.0254, 0.01);
        assertEquals(20.0, velocity.vy/0.0254, 0.01);

        TrcPose2d behind = new TrcPose2d(middle.x - 60.0, middle.y - 20.0, 30.0);
        assertEquals(RoutePlanner.Status.FOUND, find(middle, new TrcPose2d(120.0, 40.0, 0.0), behind));
        velocity = search.getRoute().start().velocity;
        assertEquals(0.0, Math.hypot(velocity.vx, velocity.vy), 1.0e-6);
        for (HolonomicSample sample: search.getRoute().getSamples())
        {
            TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);
            assertFalse(search.isBlocked(pose.x, pose.y));
        }
    }   //startsWithRobotVelocity

    /**
     * This test checks short distances and turns, which PathPlanner can't do itself, also from 350 to 10 degrees.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void drivesShortDistances() throws InterruptedException
    {
        TrcPose2d start = new TrcPose2d(300.0, 100.0, 350.0);

        for (TrcPose2d target: new TrcPose2d[] {
            new TrcPose2d(300.0, 100.0, 10.0), new TrcPose2d(300.0, 100.0, 170.0), new TrcPose2d(303.0, 98.0, 350.0),
            new TrcPose2d(300.0, 100.0, 350.0), new TrcPose2d(310.0, 105.0, 90.0)})
        {
            assertGoodRoute(findRoute(start, target), start, target);
        }
        findRoute(start, new TrcPose2d(300.0, 100.0, 10.0));
        for (HolonomicSample sample: search.getRoute().getSamples())
        {
            // The short way is through 0 degrees.
            assertTrue(Math.abs(sample.pose.getRotation().getDegrees()) < 10.1);
        }
    }   //drivesShortDistances

    /**
     * This test checks targets where the robot can't be.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void rejectsBadTargets() throws InterruptedException
    {
        for (TrcPose2d target: new TrcPose2d[] {
            new TrcPose2d(HUB_X[0], HUB_Y, 0.0), new TrcPose2d(-50.0, 100.0, 0.0), new TrcPose2d(300.0, 900.0, 0.0),
            new TrcPose2d(Double.NaN, 100.0, 0.0), new TrcPose2d(300.0, Double.POSITIVE_INFINITY, 0.0)})
        {
            assertEquals(
                RoutePlanner.Status.INVALID_TARGET, find(IN_FRONT_OF_HUB, new TrcPose2d(), target), "" + target);
        }
    }   //rejectsBadTargets

    /**
     * This test checks that a robot that can't accelerate is reported at setup.
     */
    @Test
    public void rejectsWeakRobot()
    {
        assertThrows(IllegalArgumentException.class, () -> createSearch(4.4));
    }   //rejectsWeakRobot

    /**
     * This test checks what PathPlanner returns if there is no way: a straight line through the obstacle.
     */
    @Test
    public void detectsLineThroughHub()
    {
        List<HolonomicSample> through = new ArrayList<>(), beside = new ArrayList<>();

        for (int i = 0; i <= 100; i++)
        {
            double x = (100.0 + 1.8*i)*0.0254;
            through.add(new HolonomicSample(i*0.02, new Pose2d(x, HUB_Y*0.0254, Rotation2d.ZERO), null, null));
            beside.add(new HolonomicSample(i*0.02, new Pose2d(x, 90.0*0.0254, Rotation2d.ZERO), null, null));
        }
        assertNotNull(search.findObstacle(through));
        assertNull(search.findObstacle(beside));
    }   //detectsLineThroughHub

    /**
     * This test checks that a new search replaces the one before, also if that one is not done.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    public void newSearchReplacesOld() throws InterruptedException
    {
        for (int delay: new int[] {0, 5, 20, 60})
        {
            TrcPose2d target = new TrcPose2d(300.0 + delay, 60.0, 45.0);

            search.startSearch(IN_FRONT_OF_HUB, new TrcPose2d(), BEHIND_HUB);
            Thread.sleep(delay);
            assertGoodRoute(findRoute(IN_FRONT_OF_HUB, target), IN_FRONT_OF_HUB, target);
        }
    }   //newSearchReplacesOld

}   //class PathPlannerSearchTest
