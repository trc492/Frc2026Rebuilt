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
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcField;

/**
 * This class tests how the rest of an interrupted trajectory is created, on a real Choreo trajectory.
 */
public class ResumePointTest
{
    private static final double ACCELERATION = 100.0;       // in inches per second squared
    private HolonomicTrajectory trajectory;
    private ResumePoint resumePoint;

    /**
     * This method starts the WPILib simulation, because ChoreoLib crashes without it.
     */
    @BeforeAll
    public static void setUpAll()
    {
        HAL.initialize();
    }   //setUpAll

    /**
     * This method loads the trajectory and interrupts it after 0.4 s.
     *
     * @throws IOException if the file can't be loaded.
     */
    @BeforeEach
    public void setUp() throws IOException
    {
        TrcField.setField(Fields.FRC_2026_REBUILT_WELDED);
        trajectory = ChoreoPath.load(
                Path.of("src/test/resources/pathinglib/turning_test.traj").toAbsolutePath().toString()).trajectory();
        resumePoint = new ResumePoint(
            trajectory,
            List.of(
                new TrajectoryDrive.Marker("early", 0.2, new TrcEvent("early")),
                new TrajectoryDrive.Marker("middle", 0.7, new TrcEvent("middle")),
                new TrajectoryDrive.Marker("end", trajectory.duration(), new TrcEvent("end"))),
            0.4);
    }   //setUp

    /**
     * This test checks that the robot comes back later than where it left, even if it is at the start again.
     */
    @Test
    public void neverGoesBack()
    {
        TrcPose2d start = TrcPose2d.fromPose2d(trajectory.start().pose);
        TrcPose2d end = TrcPose2d.fromPose2d(trajectory.end().pose);

        assertTrue(resumePoint.findRejoinTime(start, 175.0, 0.5, 0.0) >= 0.4);
        assertEquals(trajectory.duration(), resumePoint.findRejoinTime(end, 175.0, 1000.0, 0.0), 1.0e-9);
        assertEquals(0.4, resumePoint.findRejoinTime(end, 175.0, 0.0, 0.0), 1.0e-9);
    }   //neverGoesBack

    /**
     * This test checks that the robot doesn't leave out most of a path that comes back close to its start.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void doesNotSkipToTheWayBack() throws IOException
    {
        ResumePoint point = new ResumePoint(
            ChoreoPath.load(
                Path.of("src/main/deploy/choreo/DcmpOutpostNeutral.traj").toAbsolutePath().toString()).trajectory(),
            List.of(), 0.44);
        TrcPose2d pose = TrcPose2d.fromPose2d(point.trajectory().sampleAt(0.44).pose);
        pose.x -= 54.0;
        pose.y += 9.0;

        assertTrue(point.findRejoinTime(pose, 175.0, 2.0, 1.0) < 1.0);
    }   //doesNotSkipToTheWayBack

    /**
     * This test checks that the rest starts at rest, has no jumps, stays on the planned way and ends like the plan.
     */
    @Test
    public void restIsSmooth()
    {
        List<HolonomicSample> samples = resumePoint.createRest(0.5, ACCELERATION).getSamples();
        HolonomicSample first = samples.get(0), last = samples.get(samples.size() - 1);
        TrajectoryDrive.Setpoint setpoint = new TrajectoryDrive.Setpoint();

        assertEquals(0.0, first.time);
        assertEquals(0.0, Math.hypot(first.velocity.vx, first.velocity.vy));
        assertEquals(
            0.0, first.pose.getTranslation().getDistance(trajectory.sampleAt(0.5).pose.getTranslation()), 1.0e-9);
        assertEquals(
            0.0, last.pose.getTranslation().getDistance(trajectory.end().pose.getTranslation()), 1.0e-6);
        for (int i = 1; i < samples.size(); i++)
        {
            HolonomicSample sample = samples.get(i);
            TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);

            // This trajectory turns by 150 degrees in 0.7 s, so the heading is a bit off where the ramp ends.
            setpoint.update(samples, sample.time - 1.0e-6);
            assertEquals(0.0, setpoint.getPositionError(pose), 0.25, "jump at " + sample.time);
            assertEquals(0.0, setpoint.getHeadingError(pose), 1.5, "heading jump at " + sample.time);
        }
    }   //restIsSmooth

    /**
     * This test checks that a robot that was pushed away gets back with the velocity that it has: only the small
     * jump that is allowed where it is back, and all markers that are left.
     */
    @Test
    public void joinsWhileMoving()
    {
        TrcPose2d pose = TrcPose2d.fromPose2d(trajectory.sampleAt(0.4).pose);
        TrcPose2d velocity = new TrcPose2d(-50.0, 80.0, -90.0);
        pose.x += 30.0;
        pose.angle += 350.0;
        ResumePoint.JoinLimits limits = new ResumePoint.JoinLimits(175.0, 300.0, 15.0, 270.0, 1000.0);
        ResumePoint joined = resumePoint.join(pose, velocity, limits, 0.5, 1.0, (x, y) -> false);
        List<HolonomicSample> samples = joined.trajectory().getSamples();
        HolonomicSample first = samples.get(0), last = samples.get(samples.size() - 1);
        TrajectoryDrive.Setpoint setpoint = new TrajectoryDrive.Setpoint();

        assertEquals(-50.0, first.velocity.vx/0.0254, 1.0e-6);
        assertEquals(80.0, first.velocity.vy/0.0254, 1.0e-6);
        assertEquals(-90.0, Math.toDegrees(first.velocity.omega), 1.0e-6);
        assertEquals(0.0, TrcPose2d.fromPose2d(first.pose).distanceTo(pose), 1.0e-6);
        assertEquals(
            0.0, last.pose.getTranslation().getDistance(trajectory.end().pose.getTranslation()), 1.0e-6);
        for (int i = 1; i < samples.size(); i++)
        {
            HolonomicSample sample = samples.get(i), previous = samples.get(i - 1);
            TrcPose2d samplePose = TrcPose2d.fromPose2d(sample.pose);

            setpoint.update(samples, sample.time - 1.0e-6);
            assertEquals(0.0, setpoint.getPositionError(samplePose), 1.6, "jump at " + sample.time);
            assertEquals(0.0, setpoint.getHeadingError(samplePose), 5.5, "heading jump at " + sample.time);
            assertEquals(
                0.0,
                Math.hypot(
                    sample.velocity.vx - previous.velocity.vx - previous.acceleration.ax*(sample.time - previous.time),
                    sample.velocity.vy - previous.velocity.vy - previous.acceleration.ay*(sample.time - previous.time)),
                15.5*0.0254, "velocity jump at " + sample.time);
        }
        assertEquals(List.of("middle", "end"), joined.markers().stream().map(TrajectoryDrive.Marker::name).toList());
        assertEquals(joined.trajectory().duration(), joined.markers().get(1).time(), 1.0e-6);
        // The robot is free at first, but can't get to the trajectory.
        assertNull(
            resumePoint.join(
                pose, new TrcPose2d(), limits, 0.5, 1.0, (x, y) -> Math.hypot(x - pose.x, y - pose.y) > 1.0));
    }   //joinsWhileMoving

    /**
     * This test checks many ways back from far away: the wheels can move and turn the robot at the same time as fast as
     * planned, and the turn rate doesn't jump where the robot is back.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void wheelsCanDriveWayBack() throws IOException
    {
        HolonomicTrajectory path = ChoreoPath.load(
            Path.of("src/main/deploy/choreo/DcmpOutpostHub.traj").toAbsolutePath().toString()).trajectory();
        ResumePoint point = new ResumePoint(path, List.of(), 0.4);
        double wheelVelocity = 175.0, acceleration = 300.0, turnRadius = 15.0;
        ResumePoint.JoinLimits limits =
            new ResumePoint.JoinLimits(wheelVelocity, acceleration, turnRadius, 270.0, 1000.0);
        Random random = new Random(1);
        int found = 0;

        for (int i = 0; i < 200; i++)
        {
            TrcPose2d pose = TrcPose2d.fromPose2d(path.sampleAt(0.4).pose);
            pose.x += random.nextDouble()*400.0 - 200.0;
            pose.y += random.nextDouble()*200.0 - 100.0;
            pose.angle += random.nextDouble()*360.0;
            ResumePoint joined = point.join(
                pose, new TrcPose2d(), limits, 0.5, 1.0,
                (x, y) -> false);

            if (joined != null)
            {
                List<HolonomicSample> samples = joined.trajectory().getSamples();

                found++;
                // The rest is planned and comes last.
                int wayEnd = samples.size() - 1;
                for (int j = path.getSamples().size() - 1;
                     j > 0 && samples.get(wayEnd).pose.equals(path.getSamples().get(j).pose); j--) wayEnd--;
                for (HolonomicSample sample: samples.subList(0, wayEnd))
                {
                    double turnVelocity = Math.abs(sample.velocity.omega)*turnRadius;
                    double turnAcceleration = Math.abs(sample.acceleration.alpha)*turnRadius;

                    // It can be a bit too fast for a moment while the robot changes its direction.
                    assertTrue(
                        Math.hypot(sample.velocity.vx, sample.velocity.vy)/0.0254 + turnVelocity <=
                        wheelVelocity + 10.0, "too fast at " + sample.time);
                    assertTrue(
                        Math.hypot(sample.acceleration.ax, sample.acceleration.ay)/0.0254 + turnAcceleration <=
                        acceleration + 1.0e-6, "too much acceleration at " + sample.time);
                }
                // At the last sample the robot stops, so it may get there with any turn rate.
                for (int j = 1; j < samples.size() - 1; j++)
                {
                    HolonomicSample sample = samples.get(j), previous = samples.get(j - 1);
                    double plannedOmega =
                        previous.velocity.omega + previous.acceleration.alpha*(sample.time - previous.time);

                    assertEquals(
                        0.0, Math.toDegrees(sample.velocity.omega - plannedOmega), 46.0,
                        "turn rate jump at " + sample.time);
                }
            }
        }
        assertTrue(found > 100, "only " + found + " ways");
    }   //wheelsCanDriveWayBack

    /**
     * This test checks that a robot that is pushed back 30 inches is faster if it may miss a part of the trajectory.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void isFasterIfItMayMissSomething() throws IOException
    {
        HolonomicTrajectory path = ChoreoPath.load(
            Path.of("src/main/deploy/choreo/DcmpOutpostNeutral.traj").toAbsolutePath().toString()).trajectory();
        ResumePoint point = new ResumePoint(path, List.of(), 1.8);
        ResumePoint.JoinLimits limits = new ResumePoint.JoinLimits(175.0, 300.0, 15.0, 270.0, 1000.0);
        TrcPose2d pose = TrcPose2d.fromPose2d(path.sampleAt(1.8).pose);
        pose.x -= 30.0;
        double carefulTime = point.join(
            pose, new TrcPose2d(), limits, 0.5, 1.0, (x, y) -> false).trajectory().duration();
        double fastTime = point.join(
            pose, new TrcPose2d(), limits, 0.5, 0.0, (x, y) -> false).trajectory().duration();

        assertTrue(fastTime < carefulTime - 0.1, fastTime + " is not faster than " + carefulTime);
    }   //isFasterIfItMayMissSomething

    /**
     * This test checks that the robot starts to stop at the speed that it has, and stays on the planned way.
     */
    @Test
    public void stopsOnPlannedWay()
    {
        HolonomicTrajectory stop = resumePoint.createStop(ACCELERATION);
        HolonomicSample planned = trajectory.sampleAt(0.4);

        assertEquals(planned.velocity.vx, stop.start().velocity.vx, 1.0e-9);
        assertEquals(planned.velocity.vy, stop.start().velocity.vy, 1.0e-9);
        assertEquals(0.0, Math.hypot(stop.end().velocity.vx, stop.end().velocity.vy), 1.0e-9);
        for (HolonomicSample sample: stop.getSamples())
        {
            double distance = Double.POSITIVE_INFINITY;
            for (double time = 0.0; time < trajectory.duration(); time += 0.001)
            {
                distance = Math.min(
                    distance,
                    trajectory.sampleAt(time).pose.getTranslation().getDistance(sample.pose.getTranslation()));
            }
            assertEquals(0.0, distance, 0.005);
        }
    }   //stopsOnPlannedWay

    /**
     * This test checks that the markers that are left come at the same places as planned.
     */
    @Test
    public void markersStayInPlace()
    {
        HolonomicTrajectory rest = resumePoint.createRest(0.5, ACCELERATION);
        List<TrajectoryDrive.Marker> markers = resumePoint.createRestMarkers(0.5, ACCELERATION);

        assertEquals(List.of("middle", "end"), markers.stream().map(TrajectoryDrive.Marker::name).toList());
        assertEquals(
            0.0,
            rest.sampleAt(markers.get(0).time()).pose.getTranslation().getDistance(
                trajectory.sampleAt(0.7).pose.getTranslation()), 0.005);
        assertEquals(rest.duration(), markers.get(1).time(), 1.0e-6);
    }   //markersStayInPlace

    /**
     * This test checks a path that runs through a blocked part of the map, because the map keeps more distance than the
     * path. The robot may only be there where the path is, and turned like there, or a corner could hit the obstacle.
     */
    @Test
    public void staysCloseToThePathInBlockedPlaces()
    {
        ResumePoint.JoinLimits limits = new ResumePoint.JoinLimits(175.0, 300.0, 15.0, 270.0, 1000.0);
        ChassisVelocities velocity = new ChassisVelocities(80.0*0.0254, 0.0, 0.0);
        List<HolonomicSample> path = new ArrayList<>();
        Random random = new Random(1);
        int found = 0;

        // 240 inches along X, heading 0.
        for (int i = 0; i <= 150; i++)
        {
            path.add(
                new HolonomicSample(
                    0.02*i, new TrcPose2d(1.6*i, 0.0, 0.0).toPose2d(), velocity, new ChassisAccelerations()));
        }
        ResumePoint point = new ResumePoint(new HolonomicTrajectory(path), List.of(), 0.2);

        for (int i = 0; i < 200; i++)
        {
            TrcPose2d start = new TrcPose2d(
                random.nextDouble()*60.0, random.nextDouble()*60.0 - 30.0, random.nextDouble()*180.0 - 90.0);
            ResumePoint joined = point.join(
                start, new TrcPose2d(80.0, 0.0, 0.0), limits, 2.0, 0.01, (x, y) -> x > 70.0 && Math.abs(y) < 50.0);

            if (joined != null)
            {
                found++;
                for (HolonomicSample sample: joined.trajectory().getSamples())
                {
                    TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);

                    assertTrue(
                        pose.x <= 70.0 || Math.abs(pose.y) <= 2.5 && Math.abs(pose.angle) <= 15.5,
                        "blocked place from " + start + ": " + pose);
                }
            }
        }
        assertTrue(found > 50, "found " + found);
    }   //staysCloseToThePathInBlockedPlaces

}   //class ResumePointTest
