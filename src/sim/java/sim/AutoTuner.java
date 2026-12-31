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

import teamcode.Robot;
import trclib.controller.TrcPidController.PidCoefficients;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPurePursuitDrive;

/**
 * This class tunes the pure pursuit drive with CMA-ES: it runs the autonomous with a group of settings that are spread
 * around the best guess, moves and reshapes the spread toward the better ones, and repeats. It needs no gradient and
 * copes with settings that depend on each other. The cost is one autonomous per setting and timing seed.
 * <p>
 * It only prints the result. The simulation has no walls, no wheel slip and an estimated robot, so the result is a
 * start for tuning on the robot, not the end of it.
 */
final class AutoTuner
{
    private static final String[] NAMES =
    {
        "drivePidCoeffs.kP", "turnPidCoeffs.kP", "velPidCoeffs.kP", "velPidCoeffs.kF", "followingDistance"
    };
    // Every setting is tuned as the power of 2 that multiplies its present value, so all have the same scale.
    private static final double MAX_POWER = 2.0;
    private static final double START_SPREAD = 0.4;
    // The timing seeds of the tuning, and others to check that the result isn't only good for those.
    private static final long[] TUNE_SEEDS = {1, 2, 3};
    private static final long[] CHECK_SEEDS = {101, 102, 103, 104, 105, 106};
    // Seconds on a path that are worth an average inch off its line. Leaving the line costs time on a real field.
    private static final double DEVIATION_WEIGHT = 0.5;
    // The same for an average degree off its heading. Without it, the tuning gives up turning to drive faster.
    private static final double HEADING_WEIGHT = 0.1;

    private final AutoRunner runner;
    private final TrcPurePursuitDrive purePursuitDrive;
    private final TrcDriveBase.BaseParams baseParams;
    private final double[] presentValues;
    private int numEvaluations = 0;
    private double bestCost = Double.POSITIVE_INFINITY;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot.
     * @param runner specifies the object that runs the autonomous.
     */
    AutoTuner(Robot robot, AutoRunner runner)
    {
        this.runner = runner;
        purePursuitDrive = robot.robotBase.purePursuitDrive;
        baseParams = robot.robotInfo.baseParams;
        presentValues = new double[]
        {
            baseParams.xDrivePidCoeffs.kP, baseParams.turnPidCoeffs.kP, baseParams.pathVelPidCoeffs.kP,
            baseParams.pathVelPidCoeffs.kF, robot.robotInfo.ppdFollowingDistance
        };
    }   //AutoTuner

    /**
     * This method tunes the settings and prints the result.
     *
     * @param maxEvaluations specifies how many settings to try.
     */
    void tune(int maxEvaluations)
    {
        double[] start = new double[NAMES.length], lower = new double[NAMES.length], upper = new double[NAMES.length];
        double[] spread = new double[NAMES.length];
        for (int i = 0; i < NAMES.length; i++)
        {
            lower[i] = -MAX_POWER;
            upper[i] = MAX_POWER;
            spread[i] = START_SPREAD;
        }
        // The usual size of a group for this number of settings.
        int groupSize = 4 + (int) (3.0*Math.log(NAMES.length));
        int numGroups = Math.max(maxEvaluations/groupSize, 1);
        CMAESOptimizer optimizer = new CMAESOptimizer(
            numGroups, Double.NEGATIVE_INFINITY, true, 0, 1, new Well19937c(1), false, null);
        double[] best = optimizer.optimize(
            new MaxEval(numGroups*groupSize + 1), new MaxIter(numGroups),
            new ObjectiveFunction(this::evaluate), GoalType.MINIMIZE, new SimpleBounds(lower, upper),
            new InitialGuess(start), new CMAESOptimizer.Sigma(spread),
            new CMAESOptimizer.PopulationSize(groupSize)).getPoint();

        double presentCost = check("Present settings", start), bestCheckCost = check("Tuned settings", best);
        if (bestCheckCost < presentCost)
        {
            SimMain.out.printf(
                "SimTune result, %.1f%% better with timings it was not tuned with:%n",
                100.0*(presentCost - bestCheckCost)/presentCost);
        }
        else
        {
            SimMain.out.println("SimTune: keep the present settings, these are not better with other timings:");
        }
        for (int i = 0; i < NAMES.length; i++)
        {
            SimMain.out.printf("    %-20s %9.5f -> %9.5f%n", NAMES[i], presentValues[i], getValue(i, best));
        }
    }   //tune

    /**
     * This method calculates the cost of some settings, the average of all timing seeds of the tuning.
     *
     * @param powers specifies the power of 2 for each setting.
     * @return cost in seconds, lower is better.
     */
    private double evaluate(double[] powers)
    {
        apply(powers);
        double cost = 0.0;
        for (long seed : TUNE_SEEDS) cost += getCost(runner.run(seed, false))/TUNE_SEEDS.length;

        numEvaluations++;
        if (cost < bestCost)
        {
            bestCost = cost;
            StringBuilder values = new StringBuilder();
            for (int i = 0; i < NAMES.length; i++)
            {
                values.append(String.format(" %s=%.5f", NAMES[i], getValue(i, powers)));
            }
            SimMain.out.printf("SimTune %4d: cost %.3f with%s%n", numEvaluations, cost, values);
        }
        return cost;
    }   //evaluate

    /**
     * This method runs some settings with timings that were not used for tuning and prints what happened.
     *
     * @param name specifies the name to print.
     * @param powers specifies the power of 2 for each setting.
     * @return average cost in seconds.
     */
    private double check(String name, double[] powers)
    {
        apply(powers);
        double cost = 0.0;
        for (long seed : CHECK_SEEDS)
        {
            AutoRunner.Result result = runner.run(seed, false);
            cost += getCost(result)/CHECK_SEEDS.length;
            SimMain.out.printf("%s, timing %d: %s%n", name, seed, result);
        }
        SimMain.out.printf("%s: cost %.3f%n", name, cost);
        return cost;
    }   //check

    /**
     * This method calculates the cost of an autonomous.
     *
     * @param result specifies what the robot did.
     * @return cost in seconds.
     */
    private static double getCost(AutoRunner.Result result)
    {
        // An autonomous may cancel a path near its end, the earlier the longer the following distance is. So this uses
        // the time the whole path would take, or stopping early would look like driving faster.
        double wholeTime = result.pathTime*result.pathLength/Math.max(result.pathLength - result.distanceLeft, 1.0);

        return wholeTime + DEVIATION_WEIGHT*result.averageDeviation +
               HEADING_WEIGHT*result.averageHeadingError;
    }   //getCost

    private double getValue(int index, double[] powers)
    {
        return presentValues[index]*Math.pow(2.0, powers[index]);
    }   //getValue

    /**
     * This method makes the pure pursuit drive use the given settings.
     *
     * @param powers specifies the power of 2 for each setting.
     */
    private void apply(double[] powers)
    {
        purePursuitDrive.setPositionPidCoefficients(
            withGains(baseParams.xDrivePidCoeffs, getValue(0, powers), baseParams.xDrivePidCoeffs.kF));
        purePursuitDrive.setTurnPidCoefficients(
            withGains(baseParams.turnPidCoeffs, getValue(1, powers), baseParams.turnPidCoeffs.kF));
        purePursuitDrive.setVelocityPidCoefficients(
            withGains(baseParams.pathVelPidCoeffs, getValue(2, powers), getValue(3, powers)));
        purePursuitDrive.setlookaheadRadius(getValue(4, powers));
    }   //apply

    private static PidCoefficients withGains(PidCoefficients coeffs, double kP, double kF)
    {
        return new PidCoefficients(kP, coeffs.kI, coeffs.kD, kF, coeffs.iZone);
    }   //withGains

}   //class AutoTuner
