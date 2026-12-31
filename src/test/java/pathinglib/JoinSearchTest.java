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

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.io.IOException;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcPeriodicThread;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * This class tests that the way back is calculated on another thread.
 */
public class JoinSearchTest
{
    private static final ResumePoint.JoinLimits limits = new ResumePoint.JoinLimits(175.0, 300.0, 15.0, 270.0, 1000.0);
    private static final long MAX_WAIT_NANOS = 10_000_000_000L;

    // What the obstacle check does. The search threads read it.
    private volatile CountDownLatch blocker = new CountDownLatch(0);
    private volatile boolean fails = false;
    private CountDownLatch checking = null;
    private HolonomicTrajectory trajectory = null;
    private JoinSearch search = null;

    /**
     * This method creates the search with an obstacle check that can block or fail.
     *
     * @throws IOException if the trajectory can't be loaded.
     */
    @BeforeEach
    public void setUp() throws IOException
    {
        HAL.initialize();
        TrcPeriodicThread.setRobotInitialized(true);
        trajectory = ChoreoPath.load("DcmpOutpostNeutral").trajectory();
        checking = new CountDownLatch(1);
        search = new JoinSearch(
            "testJoinSearch", limits, 0.5,
            new RoutePlanner()
            {
                @Override
                public void startSearch(TrcPose2d startPose, TrcPose2d startVelocity, TrcPose2d targetPose)
                {
                }   //startSearch

                @Override
                public Status getStatus()
                {
                    return Status.NO_ROUTE;
                }   //getStatus

                @Override
                public HolonomicTrajectory getRoute()
                {
                    return null;
                }   //getRoute

                @Override
                public boolean isFree(List<HolonomicSample> samples)
                {
                    if (fails) throw new IllegalStateException("test");
                    if (blocker.getCount() > 0) checking.countDown();
                    try
                    {
                        blocker.await();
                    }
                    catch (InterruptedException e)
                    {
                        Thread.currentThread().interrupt();
                    }
                    return true;
                }   //isFree
            });
    }   //setUp

    /**
     * This method lets a blocked search end, so that it doesn't wait forever.
     */
    @AfterEach
    public void tearDown()
    {
        blocker.countDown();
        TrcPeriodicThread.setRobotInitialized(false);
    }   //tearDown

    /**
     * This method checks that the caller isn't blocked, and that a newer search replaces one that is still running.
     *
     * @throws InterruptedException if the test is interrupted.
     */
    @Test
    public void callerIsNotBlocked() throws InterruptedException
    {
        CountDownLatch firstBlocker = new CountDownLatch(1);

        blocker = firstBlocker;
        start(1.0, 0.0);
        // The search is in the obstacle check now and stays there, but this thread can go on.
        assertTrue(checking.await(10, TimeUnit.SECONDS));
        assertFalse(search.isDone());
        assertNull(search.getResult());

        start(3.0, 0.0);
        blocker = new CountDownLatch(0);
        firstBlocker.countDown();
        waitUntilDone();
        ResumePoint result = search.getResult();
        assertNotNull(result);
        assertEquals(0.0, getStartDistance(result, 3.0, 0.0), 0.01);
    }   //callerIsNotBlocked

    /**
     * This method checks that the way starts where a moving robot will be when the result is used.
     *
     * @throws InterruptedException if the test is interrupted.
     */
    @Test
    public void startsAheadOfMovingRobot() throws InterruptedException
    {
        start(1.0, 100.0);
        waitUntilDone();
        // 100 in/s for 0.02 s.
        assertEquals(0.0, getStartDistance(search.getResult(), 1.0, 2.0), 0.01);
    }   //startsAheadOfMovingRobot

    /**
     * This method checks that a failure ends the search, and that the next one works.
     *
     * @throws InterruptedException if the test is interrupted.
     */
    @Test
    public void survivesFailure() throws InterruptedException
    {
        fails = true;
        start(1.0, 0.0);
        waitUntilDone();
        assertNull(search.getResult());

        fails = false;
        start(1.0, 0.0);
        waitUntilDone();
        assertNotNull(search.getResult());
    }   //survivesFailure

    /**
     * This method starts a search for a robot that was pushed 30 inches in Y direction.
     *
     * @param time specifies the time in the trajectory where it was pushed in seconds.
     * @param xVelocity specifies the X velocity of the robot in inches per second.
     */
    private void start(double time, double xVelocity)
    {
        TrcPose2d pose = TrcPose2d.fromPose2d(trajectory.sampleAt(time).pose);

        pose.y += 30.0;
        search.start(
            new ResumePoint(trajectory, List.of(), time), pose, new TrcPose2d(xVelocity, 0.0, 0.0), 18.0);
    }   //start

    /**
     * This method waits for the search thread.
     *
     * @throws InterruptedException if the test is interrupted.
     */
    private void waitUntilDone() throws InterruptedException
    {
        long startTime = System.nanoTime();

        while (!search.isDone() && System.nanoTime() - startTime < MAX_WAIT_NANOS) Thread.sleep(1);
        assertTrue(search.isDone());
    }   //waitUntilDone

    /**
     * This method calculates how far the way back starts from where it should.
     *
     * @param result specifies the way back.
     * @param time specifies the time in the trajectory where the robot was pushed in seconds.
     * @param xOffset specifies how far the robot moved in X direction since then in inches.
     * @return distance in inches.
     */
    private double getStartDistance(ResumePoint result, double time, double xOffset)
    {
        TrcPose2d expected = TrcPose2d.fromPose2d(trajectory.sampleAt(time).pose);

        expected.x += xOffset;
        expected.y += 30.0;
        return expected.distanceTo(TrcPose2d.fromPose2d(result.trajectory().start().pose));
    }   //getStartDistance

}   //class JoinSearchTest
