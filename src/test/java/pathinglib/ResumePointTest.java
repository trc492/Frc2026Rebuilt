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
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;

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

        assertTrue(resumePoint.findRejoinTime(start, 0.0) >= 0.4);
        assertEquals(trajectory.duration(), resumePoint.findRejoinTime(end, 0.5), 1.0e-9);
    }   //neverGoesBack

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

}   //class ResumePointTest
