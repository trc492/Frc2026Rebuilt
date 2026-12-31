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

package sim;

import org.apache.commons.math3.optim.InitialGuess;
import org.apache.commons.math3.optim.MaxEval;
import org.apache.commons.math3.optim.MaxIter;
import org.apache.commons.math3.optim.SimpleBounds;
import org.apache.commons.math3.optim.nonlinear.scalar.GoalType;
import org.apache.commons.math3.optim.nonlinear.scalar.ObjectiveFunction;
import org.apache.commons.math3.optim.nonlinear.scalar.noderiv.CMAESOptimizer;
import org.apache.commons.math3.random.Well19937c;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.List;

import teamcode.FrcAuto;
import teamcode.FrcAuto.AutoStrategy;
import teamcode.Robot;
import teamcode.RobotParams;
import trclib.pathdrive.TrcPose2d;
import trclib.simulation.TrcSimulator;

/**
 * This class moves the waypoints of the DCMP auto with CMA-ES, like TrcSimAutoTuner does with the settings of the pure
 * pursuit drive: it drives the whole auto in simulation with a group of slightly different paths, moves the spread
 * toward the better ones, and repeats. Because the real drive code follows the paths, the result includes how it cuts
 * corners.
 * <p>
 * It doesn't know where fuel is. A path is good if it is fast, still sweeps the floor of the neutral zone that the
 * present auto sweeps, and keeps the bumpers away from the walls. The first and last pose of both paths stay. Only the
 * path from the outpost through the trench is optimized. The simulation has no walls and an estimated robot, so the
 * result has to be tried on the robot before it replaces the path.
 */
final class PathOptimizer
{
    // The result, for AutoLog. One line per waypoint: x and y in inches, heading in degrees.
    static final Path RESULT_FILE = Path.of("logs/OptimizedPath.csv");

    // What a waypoint may move, and how much the first group is spread, as a part of that.
    private static final double MAX_DISTANCE = 24.0;    // in inches
    private static final double MAX_TURN = 60.0;        // in degrees
    private static final double START_SPREAD = 0.12;
    private static final long[] TUNE_SEEDS = {1, 2};
    private static final long[] CHECK_SEEDS = {101, 102, 103, 104, 105, 106};
    // Seconds that sweeping the whole floor is worth, so losing a tenth of it must save more than a second.
    private static final double SWEEP_WEIGHT = 10.0;
    // Seconds for every inch that the bumpers come too close to a wall.
    private static final double CLEARANCE_WEIGHT = 0.5;

    private static final double HALF_ROBOT = 17.0;       // with bumpers, in inches
    // Assumed: the intake reaches this far out of the front bumper and is this wide, in inches.
    private static final double INTAKE_REACH = 8.0;
    private static final double INTAKE_HALF_WIDTH = 13.0;
    // The hub, the bump and the walls of the trench are between these, on the blue side. The opening of the trench is
    // from the field wall to TRENCH_WIDTH.
    private static final double HUB_NEAR_X = 158.6, HUB_FAR_X = 205.6;
    private static final double TRENCH_WIDTH = 50.3;
    private static final double MARGIN = 2.0;
    private static final int CELL = 2;                  // in inches
    private static final int CELLS_PER_ROW = 400;
    private static final double STANDING_SPEED = 3.0;   // in inches per second

    /**
     * This record contains what an auto did.
     *
     * @param time specifies the time from the start of each path until the robot stands, both added, in seconds.
     * @param swept specifies the cells of the neutral zone floor that the intake went over.
     * @param tooClose specifies how much too close the bumpers came to a wall in inches.
     * @param finished specifies true if it drove both paths.
     */
    private record Score(double time, BitSet swept, double tooClose, boolean finished)
    {
    }   //record Score

    private final Robot robot;
    private final AutoRunner runner;
    private final TrcPose2d[] waypoints;
    private final TrcPose2d[] presentWaypoints;
    private BitSet presentSwept = null;
    private int numEvaluations = 0;
    private double bestCost = Double.POSITIVE_INFINITY;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot.
     * @param runner specifies the object that runs the autonomous.
     */
    PathOptimizer(Robot robot, AutoRunner runner)
    {
        this.robot = robot;
        this.runner = runner;
        waypoints = getWaypoints();
        presentWaypoints = Arrays.stream(waypoints).map(TrcPose2d::clone).toArray(TrcPose2d[]::new);
    }   //PathOptimizer

    /**
     * This method returns the waypoints that can be optimized: the poses that the auto itself uses, so changing them
     * changes the auto. The last pose of each path, where the robot shoots, isn't in it.
     *
     * @return waypoints of both paths.
     */
    private static TrcPose2d[] getWaypoints()
    {
        TrcPose2d[] neutral = RobotParams.Game.blueDoubleSweepOutpostShallowPath;
        TrcPose2d[] hub = RobotParams.Game.blueDoubleSweepOutpostTrenchPath;
        List<TrcPose2d> poses = new ArrayList<>(Arrays.asList(neutral).subList(0, neutral.length - 1));

        poses.addAll(Arrays.asList(hub).subList(5, hub.length - 1));
        return poses.toArray(TrcPose2d[]::new);
    }   //getWaypoints

    /**
     * This method makes the auto use the result of an earlier optimization.
     *
     * @throws IOException if there is no result.
     */
    static void applyResult() throws IOException
    {
        TrcPose2d[] waypoints = getWaypoints();
        List<String> lines = Files.readAllLines(RESULT_FILE);

        if (lines.size() != waypoints.length) throw new IOException(RESULT_FILE + " is for another path.");
        for (int i = 0; i < waypoints.length; i++)
        {
            String[] values = lines.get(i).split(",");
            waypoints[i].x = Double.parseDouble(values[0]);
            waypoints[i].y = Double.parseDouble(values[1]);
            waypoints[i].angle = Double.parseDouble(values[2]);
        }
    }   //applyResult

    /**
     * This method optimizes the paths, prints the result and writes it to the result file if it is better.
     *
     * @param maxEvaluations specifies how many paths to try.
     * @param seed specifies the seed of the optimizer. Other seeds can find other paths.
     * @param resultFile specifies the file to write.
     * @throws IOException if the file can't be written.
     */
    void optimize(int maxEvaluations, int seed, Path resultFile) throws IOException
    {
        FrcAuto.autoChoices.strategy = AutoStrategy.DCMP_AUTO;
        ((FrcAuto) robot.getAutoMode()).loadPath();
        // The first autonomous after a restart goes slightly differently, so it doesn't count.
        drive(null);
        presentSwept = drive(null).swept;

        int size = waypoints.length*3;
        double[] start = new double[size], lower = new double[size], upper = new double[size];
        double[] spread = new double[size];
        Arrays.fill(lower, -1.0);
        Arrays.fill(upper, 1.0);
        Arrays.fill(spread, START_SPREAD);

        int groupSize = 4 + (int) (3.0*Math.log(size));
        int numGroups = Math.max(maxEvaluations/groupSize, 1);
        CMAESOptimizer optimizer = new CMAESOptimizer(
            numGroups, Double.NEGATIVE_INFINITY, true, 0, 1, new Well19937c(seed), false, null);
        double[] best = optimizer.optimize(
            new MaxEval(numGroups*groupSize + 1), new MaxIter(numGroups), new ObjectiveFunction(this::evaluate),
            GoalType.MINIMIZE, new SimpleBounds(lower, upper), new InitialGuess(start),
            new CMAESOptimizer.Sigma(spread), new CMAESOptimizer.PopulationSize(groupSize)).getPoint();

        double presentCost = check("Present path", start), bestCheckCost = check("Optimized path", best);
        PathingMain.out.printf("SimPath: cost %.2f before, %.2f after.%n", presentCost, bestCheckCost);
        for (int i = 0; i < waypoints.length; i++)
        {
            PathingMain.out.printf(
                "    (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f)%n",
                presentWaypoints[i].x, presentWaypoints[i].y, presentWaypoints[i].angle,
                waypoints[i].x, waypoints[i].y, waypoints[i].angle);
        }
        if (bestCheckCost < presentCost)
        {
            Files.createDirectories(resultFile.toAbsolutePath().getParent());
            Files.write(
                resultFile,
                Arrays.stream(waypoints).map(pose -> pose.x + "," + pose.y + "," + pose.angle).toList());
            PathingMain.out.println("SimPath: wrote " + resultFile);
        }
        else
        {
            PathingMain.out.println("SimPath: keep the present path.");
        }
    }   //optimize

    /**
     * This method calculates the cost of a path.
     *
     * @param offsets specifies how much every waypoint moves in X and Y and turns, as a part of the maximum.
     * @return cost in seconds, lower is better.
     */
    private double evaluate(double[] offsets)
    {
        apply(offsets);
        double cost = 0.0;
        for (long seed : TUNE_SEEDS) cost += getCost(drive(seed))/TUNE_SEEDS.length;

        numEvaluations++;
        if (cost < bestCost)
        {
            bestCost = cost;
            PathingMain.out.printf("SimPath %5d: cost %.3f%n", numEvaluations, cost);
        }
        return cost;
    }   //evaluate

    /**
     * This method drives a path with timings that were not used for optimizing and prints what happened.
     *
     * @param name specifies the name to print.
     * @param offsets specifies how much every waypoint moves, as a part of the maximum.
     * @return average cost in seconds.
     */
    private double check(String name, double[] offsets)
    {
        apply(offsets);
        double cost = 0.0;
        for (long seed : CHECK_SEEDS)
        {
            Score score = drive(seed);
            cost += getCost(score)/CHECK_SEEDS.length;
            PathingMain.out.printf(
                "SimPath %s, timing %d: %.2f s, sweeps %.0f%% of the present floor, %.1f in too close to a wall%s%n",
                name, seed, score.time, 100.0*getKeptPart(score), score.tooClose,
                score.finished? "": ", DID NOT FINISH");
        }
        return cost;
    }   //check

    /**
     * This method returns how bad an auto is.
     *
     * @param score specifies what the auto did.
     * @return cost, lower is better.
     */
    private double getCost(Score score)
    {
        return (score.finished? 0.0: 100.0) + score.time + SWEEP_WEIGHT*(1.0 - getKeptPart(score)) +
               CLEARANCE_WEIGHT*score.tooClose;
    }   //getCost

    /**
     * This method returns how much of the floor that the present auto sweeps is still swept.
     *
     * @param score specifies what the auto did.
     * @return part between 0.0 and 1.0.
     */
    private double getKeptPart(Score score)
    {
        BitSet kept = (BitSet) presentSwept.clone();
        kept.and(score.swept);
        return (double) kept.cardinality()/presentSwept.cardinality();
    }   //getKeptPart

    /**
     * This method moves the waypoints of the auto.
     *
     * @param offsets specifies how far each waypoint is moved.
     */
    private void apply(double[] offsets)
    {
        for (int i = 0; i < waypoints.length; i++)
        {
            waypoints[i].x = presentWaypoints[i].x + MAX_DISTANCE*offsets[3*i];
            waypoints[i].y = presentWaypoints[i].y + MAX_DISTANCE*offsets[3*i + 1];
            waypoints[i].angle = presentWaypoints[i].angle + MAX_TURN*offsets[3*i + 2];
        }
    }   //apply

    /**
     * This method runs the auto and measures what the robot really does.
     *
     * @param seed specifies the seed of the timing variation, null for perfect timing.
     * @return what it did.
     */
    private Score drive(Long seed)
    {
        Meter meter = new Meter();
        runner.run(seed, meter);
        return new Score(
            meter.driveTime/1000.0, meter.swept, meter.tooClose, meter.numPaths == 2 && !meter.isDriving);
    }   //drive

    /**
     * This class measures one auto.
     */
    private final class Meter implements AutoRunner.StepListener
    {
        private static final int PERIOD = 10;           // in msec
        private static final int START_POSE_TIME = 50;  // in msec

        private final BitSet swept = new BitSet();
        private TrcPose2d prevPose = null;
        private boolean wasFollowing = false, isDriving = false;
        private int numPaths = 0, driveTime = 0;
        private double tooClose = 0.0;

        @Override
        public void step(int time)
        {
            boolean isFollowing = robot.robotBase.purePursuitDrive.getPath() != null;
            if (isFollowing && !wasFollowing)
            {
                numPaths++;
                isDriving = true;
            }
            wasFollowing = isFollowing;
            if (isDriving) driveTime++;
            if (time%PERIOD != 0 || time < START_POSE_TIME) return;

            TrcPose2d pose = TrcSimulator.getDriveBase().getPose();
            if (prevPose != null && !isFollowing &&
                prevPose.distanceTo(pose)*1000.0/PERIOD < STANDING_SPEED)
            {
                isDriving = false;
            }
            prevPose = pose;

            double cos = Math.cos(Math.toRadians(pose.angle)), sin = Math.sin(Math.toRadians(pose.angle));
            for (int i = 0; i < 4; i++)
            {
                double forward = (i & 1) == 0? HALF_ROBOT: -HALF_ROBOT, left = (i & 2) == 0? HALF_ROBOT: -HALF_ROBOT;
                double x = pose.x + forward*cos - left*sin, y = pose.y + forward*sin + left*cos;
                tooClose = Math.max(tooClose, -y);
                // How far the corner is in the hub, the bump or a wall of the trench: the nearest way out.
                double inside = Math.min(
                    y - (TRENCH_WIDTH - MARGIN), Math.min(HUB_FAR_X + MARGIN - x, x - (HUB_NEAR_X - MARGIN)));
                tooClose = Math.max(tooClose, inside);
            }

            for (double forward = HALF_ROBOT; forward <= HALF_ROBOT + INTAKE_REACH; forward += CELL)
            {
                for (double left = -INTAKE_HALF_WIDTH; left <= INTAKE_HALF_WIDTH; left += 1.0)
                {
                    double x = pose.x + forward*cos - left*sin, y = pose.y + forward*sin + left*cos;
                    if (x > HUB_FAR_X && x < CELL*CELLS_PER_ROW && y > 0.0)
                    {
                        swept.set((int) (y/CELL)*CELLS_PER_ROW + (int) (x/CELL));
                    }
                }
            }
        }   //step
    }   //class Meter

}   //class PathOptimizer
