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

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import java.awt.Desktop;
import java.io.IOException;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.URI;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.Callable;
import java.util.concurrent.FutureTask;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.stream.Collectors;

import pathinglib.ChoreoPath;
import pathinglib.PathingMgr;
import pathinglib.TrajectoryDrive;
import teamcode.FrcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.subsystems.DriveBase;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcField;
import trclib.simulation.TrcSimulator;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class shows a web page where the robot can be pushed off its path. Every push runs the real PathingMgr on the
 * simulated robot, the page only draws what it did. Only this computer can open the page.
 */
final class PathingWeb
{
    private static final int PORT = 5492;
    private static final Path PAGE = Path.of("src/sim/web/pathing.html");
    private static final Path MAP = Path.of("src/main/deploy/pathplanner/navgrid.json");
    private static final String[] PATHS = {"DcmpOutpostNeutral", "DcmpOutpostHub"};
    private static final int PACKET_PERIOD = 20;    // in msec
    private static final int LOG_PERIOD = 20;       // in msec
    private static final int MAX_TIME = 20000;      // in msec
    private static final int PUSH_DURATION = 100;   // in msec
    private static final int GYRO_PERIOD = 10;      // in msec
    private static final int MAX_REJOINS = 2;       // as in Robot
    // Pushes for each path and value in printTable.
    private static final int TABLE_PUSHES = 40;
    private static final double[] TABLE_COSTS = {0.0, 0.0025, 0.005, 0.01, 0.015, 0.03};    // in seconds per inch
    private static final double MAX_MISS_DISTANCE = 12.0;   // in inches

    private final TrcDriveBase driveBase;
    // One for each acceleration, because each has threads that never end.
    private final Map<Double, WebMgr> managers = new HashMap<>();
    private final TrcEvent event = new TrcEvent("simWebEvent");
    private final List<HolonomicTrajectory> trajectories = new ArrayList<>();
    // The clock and the robot belong to one thread, so the threads of the web server only leave their work here.
    private final BlockingQueue<FutureTask<String>> requests = new LinkedBlockingQueue<>();
    private int time = 0;                           // in msec
    private final Robot robot;
    private int rejoins = 0;

    /**
     * This class contains a PathingMgr and the parameters that can be changed while it is used.
     *
     * @param pathingMgr specifies the object that drives.
     * @param params specifies its parameters.
     */
    private record WebMgr(PathingMgr pathingMgr, PathingMgr.Params params)
    {
    }   //record WebMgr

    /**
     * This class contains what the robot did after a push.
     *
     * @param completed specifies true if it got to the end of its path.
     * @param lostTime specifies how much longer than planned it took in seconds.
     * @param poses specifies where it was.
     * @param json specifies all of it for the page.
     */
    private record Run(boolean completed, double lostTime, List<TrcPose2d> poses, String json)
    {
    }   //record Run

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot, completely created.
     * @throws IOException if the map or a trajectory can't be loaded.
     */
    PathingWeb(Robot robot) throws IOException
    {
        if (robot.visionLocalizer == null)
        {
            throw new IllegalStateException("Turn on useVision and visionLocalizationEnabled in RobotParams first.");
        }

        this.robot = robot;
        driveBase = robot.robotBase.driveBase;
        for (String path: PATHS) trajectories.add(ChoreoPath.load(path).trajectory());
    }   //PathingWeb

    /**
     * This method opens the page and answers it until the program is ended.
     *
     * @throws IOException if the port is in use.
     * @throws InterruptedException if the program ends.
     */
    void run() throws IOException, InterruptedException
    {
        // The robot must not do an autonomous of its own.
        FrcAuto.autoChoices.strategy = FrcAuto.AutoStrategy.DO_NOTHING;
        step(1000, false);

        HttpServer server = HttpServer.create(new InetSocketAddress(InetAddress.getLoopbackAddress(), PORT), 0);
        String url = "http://localhost:" + PORT + "/";
        server.createContext("/", exchange -> answer(exchange, "text/html", () -> Files.readString(PAGE)));
        server.createContext("/field", exchange -> answer(exchange, "application/json", this::describeField));
        server.createContext(
            "/run",
            exchange -> answer(
                exchange, "application/json",
                () ->
                {
                    Map<String, Double> query = parseQuery(exchange.getRequestURI().getQuery());
                    FutureTask<String> request = new FutureTask<>(() -> push(query).json);
                    requests.add(request);
                    return request.get();
                }));
        server.start();
        PathingMain.out.println("SimWeb: open " + url + ", end it with Ctrl+C.");
        if (!Boolean.getBoolean("simNoBrowser") && Desktop.isDesktopSupported())
        {
            Desktop.getDesktop().browse(URI.create(url));
        }

        while (true) requests.take().run();
    }   //run

    /**
     * This method answers one request of the page.
     *
     * @param exchange specifies the request.
     * @param type specifies the content type of the answer.
     * @param content specifies the method that creates the answer.
     * @throws IOException if the page is gone.
     */
    private static void answer(HttpExchange exchange, String type, Callable<String> content) throws IOException
    {
        int status = 200;
        String text;

        try
        {
            text = content.call();
        }
        catch (Exception e)
        {
            status = 500;
            text = e.toString();
            PathingMain.out.println("SimWeb: " + e);
        }

        byte[] bytes = text.getBytes(StandardCharsets.UTF_8);
        exchange.getResponseHeaders().set("Content-Type", type + "; charset=utf-8");
        exchange.getResponseHeaders().set("Cache-Control", "no-store");
        exchange.sendResponseHeaders(status, bytes.length);
        exchange.getResponseBody().write(bytes);
        exchange.close();
    }   //answer

    /**
     * This method reads the numbers of a request.
     *
     * @param query specifies the part of the address after the question mark.
     * @return value of each name.
     */
    private static Map<String, Double> parseQuery(String query)
    {
        Map<String, Double> values = new HashMap<>();

        for (String part: query.split("&"))
        {
            String[] pair = part.split("=");
            double value = Double.parseDouble(pair[1]);
            if (!Double.isFinite(value)) throw new IllegalArgumentException("Not a number: " + part);
            values.put(pair[0], value);
        }

        return values;
    }   //parseQuery

    /**
     * This method describes what the page draws below the robot: the field, the blocked places of the map, the hubs and
     * the planned paths.
     *
     * @return description in JSON, in inches, degrees and seconds.
     * @throws IOException if the map can't be read.
     */
    private String describeField() throws IOException
    {
        Field field = TrcField.getField();
        // PathPlanner measures from the right corner of the blue alliance wall.
        Pose2d corner = new Pose2d(field.getFieldLength()/2.0, field.getFieldWidth()/2.0, Rotation2d.PI);
        Pose2d origin = field.getOrigin().toPose2d().relativeTo(corner);
        TrcPose2d low = TrcPose2d.fromPose2d(new Pose2d().relativeTo(origin));
        TrcPose2d high = TrcPose2d.fromPose2d(
            new Pose2d(field.getFieldLength(), field.getFieldWidth(), Rotation2d.ZERO).relativeTo(origin));
        TrcPose2d hub = RobotParams.Game.BLUE_HUB_POSE;

        return String.format(
            Locale.ROOT, "{\"low\":[%.2f,%.2f],\"high\":[%.2f,%.2f],\"hub\":[%.2f,%.2f],\"map\":%s,\"paths\":[%s]}",
            low.x, low.y, high.x, high.y, hub.x, hub.y, Files.readString(MAP),
            trajectories.stream().map(PathingWeb::toJson).collect(Collectors.joining(",")));
    }   //describeField

    /**
     * This method converts a trajectory for the page.
     *
     * @param trajectory specifies the trajectory.
     * @return list of time, X, Y and heading in JSON.
     */
    private static String toJson(HolonomicTrajectory trajectory)
    {
        List<String> samples = new ArrayList<>();

        for (HolonomicSample sample: trajectory.getSamples())
        {
            samples.add(toJson(sample.time, TrcPose2d.fromPose2d(sample.pose)));
        }

        return "[" + String.join(",", samples) + "]";
    }   //toJson

    /**
     * This method converts a pose for the page.
     *
     * @param poseTime specifies its time in seconds.
     * @param pose specifies the pose.
     * @return time, X, Y and heading in JSON.
     */
    private static String toJson(double poseTime, TrcPose2d pose)
    {
        return String.format(Locale.ROOT, "[%.3f,%.2f,%.2f,%.2f]", poseTime, pose.x, pose.y, pose.angle);
    }   //toJson

    /**
     * This method creates the object that drives with an acceleration.
     *
     * @param acceleration specifies how hard the robot turns back into its path in inches per second squared.
     * @return created object with its parameters.
     */
    private WebMgr createManager(double acceleration)
    {
        PathingMgr.Params params = DriveBase.createPathingParams(acceleration);
        PathingMgr pathingMgr = DriveBase.createPathingMgr(
            "simWebMgr" + acceleration, driveBase,
            new TrajectoryDrive(
                "simWebDrive" + acceleration, driveBase, DriveBase.RebuiltRobotInfo.trajectoryDriveParams),
            params, true);

        pathingMgr.setAutoRejoin(
            MAX_REJOINS, 0.0,
            () ->
            {
                rejoins++;
                robot.visionLocalizer.setWaypointMode(0);
            });
        return new WebMgr(pathingMgr, params);
    }   //createManager

    /**
     * This method drives a path, pushes the robot away and lets PathingMgr bring it back, as in CmdDcmpAuto.
     *
     * @param query specifies the path, when and where to the robot is pushed, how long nobody notices it, and the
     *        limits of PathingMgr.
     * @return what the robot did.
     */
    private Run push(Map<String, Double> query)
    {
        HolonomicTrajectory path = trajectories.get(query.get("path").intValue());
        int pushTime = (int) (query.get("at")*1000.0);
        int noticeTime = pushTime + PUSH_DURATION + (int) (query.get("delay")*1000.0);
        TrcPose2d start = TrcPose2d.fromPose2d(path.start().pose);
        List<String> poses = new ArrayList<>(), plans = new ArrayList<>();
        List<TrcPose2d> drivenPoses = new ArrayList<>();
        HolonomicTrajectory plan = path;
        TrcPose2d end = TrcPose2d.fromPose2d(path.end().pose);
        int searches = 0;
        double calculationTime = 0.0;
        WebMgr manager = managers.computeIfAbsent(query.get("accel"), this::createManager);
        PathingMgr pathingMgr = manager.pathingMgr;

        rejoins = 0;
        step(1000, true);
        // Only the cameras can find out about the push, and not before somebody notices it. Enabling the robot turns
        // them on, so this must be done after that.
        robot.visionLocalizer.setLocalizationMode(TrcVisionLocalizer.LocalizationMode.Disabled, false, false);
        TrcSimulator.getDriveBase().setPose(start);
        driveBase.setFieldPosition(start);
        step(100, true);

        int startTime = time;
        pathingMgr.followTrajectory(null, path, null, event, 0.0, query.get("cost"));
        while (time - startTime < MAX_TIME)
        {
            int runTime = time - startTime;

            // The wheels don't feel the push. It takes a moment, because the robot drives in the direction of its
            // wheels: if it was turned at once, it would suddenly drive in another direction.
            if (runTime >= pushTime && runTime < pushTime + PUSH_DURATION)
            {
                TrcPose2d pose = TrcSimulator.getDriveBase().getPose();
                pose.x += query.get("dx")/PUSH_DURATION;
                pose.y += query.get("dy")/PUSH_DURATION;
                pose.angle += query.get("turn")/PUSH_DURATION;
                TrcSimulator.getDriveBase().setPose(pose);
                // The gyro feels it at once.
                if (runTime%GYRO_PERIOD == 0)
                {
                    TrcPose2d odometry = driveBase.getFieldPosition();
                    odometry.angle = pose.angle;
                    driveBase.setFieldPosition(odometry);
                }
            }
            // The cameras tell once where the robot is, as at a waypoint of an auto.
            if (runTime == noticeTime) robot.visionLocalizer.setWaypointMode(0);
            if (runTime%LOG_PERIOD == 0)
            {
                drivenPoses.add(TrcSimulator.getDriveBase().getPose());
                poses.add(toJson(runTime/1000.0, TrcSimulator.getDriveBase().getPose()));
            }
            if (!pathingMgr.isActive()) break;
            if (pathingMgr.getTrajectory() != null && pathingMgr.getTrajectory() != plan)
            {
                plan = pathingMgr.getTrajectory();
                // A route of PathPlanner ends somewhere on the path.
                if (TrcPose2d.fromPose2d(plan.end().pose).distanceTo(end) > 1.0) searches++;
                plans.add(
                    String.format(Locale.ROOT, "{\"time\":%.3f,\"samples\":%s}", runTime/1000.0, toJson(plan)));
            }
            // The clock waits for the calculations on the other threads.
            long stepStart = System.nanoTime();
            step(1, true);
            if (runTime > noticeTime)
            {
                calculationTime = Math.max(calculationTime, (System.nanoTime() - stepStart)/1.0e6);
            }
        }

        String result = pathingMgr.isActive()? "STILL_DRIVING": pathingMgr.getResult().toString();
        int endTime = time - startTime;
        poses.add(toJson(endTime/1000.0, TrcSimulator.getDriveBase().getPose()));
        pathingMgr.cancel();

        String json = String.format(
            Locale.ROOT,
            "{\"result\":\"%s\",\"time\":%.3f,\"planned\":%.3f,\"resumes\":%d,\"searches\":%d," +
            "\"calculation\":%.2f,\"plans\":[%s],\"poses\":[%s]}",
            result, endTime/1000.0, path.duration(), rejoins, searches, calculationTime, String.join(",", plans),
            String.join(",", poses));

        return new Run(result.equals("COMPLETED"), endTime/1000.0 - path.duration(), drivenPoses, json);
    }   //push

    /**
     * This method pushes the robot many times with different costs of the missed path (see
     * PathingMgr.followTrajectory), to choose one for each path. All costs get the same pushes.
     */
    void printTable()
    {
        FrcAuto.autoChoices.strategy = FrcAuto.AutoStrategy.DO_NOTHING;
        step(1000, false);
        PathingMain.out.printf(
            "%-20s%12s%12s%14s%12s%10s%n", "Path", "Cost s/in", "Lost s", "Worst 10% s", "Missed in", "Finished");
        for (int i = 0; i < PATHS.length; i++)
        {
            for (double cost: TABLE_COSTS)
            {
                Random random = new Random(1);
                double[] lostTimes = new double[TABLE_PUSHES];
                double missed = 0.0;
                int completed = 0;

                for (int j = 0; j < TABLE_PUSHES; j++)
                {
                    double pushTime = 0.3 + random.nextDouble()*(trajectories.get(i).duration() - 1.0);
                    double direction = random.nextDouble()*2.0*Math.PI, distance = 8.0 + random.nextDouble()*52.0;
                    Run run = push(
                        Map.of(
                            "path", (double) i, "at", pushTime, "dx", distance*Math.cos(direction),
                            "dy", distance*Math.sin(direction), "turn", random.nextDouble()*90.0 - 45.0, "delay", 0.0,
                            "accel", DriveBase.RebuiltRobotInfo.JOIN_ACCELERATION, "cost", cost));

                    lostTimes[j] = run.lostTime;
                    missed += getMissedDistance(trajectories.get(i), run.poses);
                    if (run.completed) completed++;
                }
                Arrays.sort(lostTimes);
                PathingMain.out.printf(
                    "%-20s%12.4f%12.2f%14.2f%12.0f%7d/%d%n", PATHS[i], cost,
                    Arrays.stream(lostTimes).average().orElseThrow(), lostTimes[TABLE_PUSHES*9/10],
                    missed/TABLE_PUSHES, completed, TABLE_PUSHES);
            }
        }
    }   //printTable

    /**
     * This method calculates how much of a path the robot didn't get close to.
     *
     * @param path specifies the path.
     * @param poses specifies where the robot was.
     * @return length of the missed part in inches.
     */
    private static double getMissedDistance(HolonomicTrajectory path, List<TrcPose2d> poses)
    {
        TrcPose2d previous = TrcPose2d.fromPose2d(path.start().pose);
        double missed = 0.0;

        for (HolonomicSample sample: path.getSamples())
        {
            TrcPose2d planned = TrcPose2d.fromPose2d(sample.pose);

            if (poses.stream().noneMatch(pose -> pose.distanceTo(planned) <= MAX_MISS_DISTANCE))
            {
                missed += planned.distanceTo(previous);
            }
            previous = planned;
        }

        return missed;
    }   //getMissedDistance

    /**
     * This method moves the clock.
     *
     * @param duration specifies the time in msec.
     * @param enabled specifies true if the robot is enabled, false if disabled.
     */
    private void step(int duration, boolean enabled)
    {
        for (int i = 0; i < duration; i++, time++)
        {
            if (time%PACKET_PERIOD == 0)
            {
                DriverStationSim.setEnabled(enabled);
                DriverStationSim.notifyNewData();
            }
            SimHooks.stepTiming(0.001);
        }
    }   //step

}   //class PathingWeb
