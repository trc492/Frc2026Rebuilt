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
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.fields.Field.OriginPosition;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Stream;

import trclib.pathdrive.TrcPath;
import trclib.pathdrive.TrcWaypoint;
import trclib.robotcore.TrcField;

/**
 * This class tests ChoreoPath with a path of Choreo's own tests (their swerve_test.traj of v2027.0.0-alpha-3)
 * and with small paths for the special cases. The expected numbers are calculated by hand from the file: meters
 * divided by 0.0254. The field is 16.541 m x 8.069 m. It also checks the paths that the robot drives.
 */
public class ChoreoPathTest
{
    private static final Path SAMPLE_FILE = Path.of("src/test/resources/pathinglib/choreo_sample.traj");
    private static final Path TURNING_FILE = Path.of("src/test/resources/pathinglib/turning_test.traj");
    private static final Path ROBOT_FOLDER = Path.of("src/main/deploy/choreo");
    private static final double TOLERANCE = 1.0e-3;

    @TempDir
    private Path tempDir;

    /**
     * This method starts the WPILib simulation, because ChoreoLib crashes without it.
     */
    @BeforeAll
    public static void setUpAll()
    {
        HAL.initialize();
    }   //setUpAll

    /**
     * This method selects the field of the test numbers.
     */
    @BeforeEach
    public void setUp()
    {
        TrcField.setField(Fields.FRC_2026_REBUILT_WELDED);
    }   //setUp

    /**
     * This method restores the default field, because it is shared by all tests.
     */
    @AfterEach
    public void tearDown()
    {
        TrcField.setField(Fields.DEFAULT_FIELD);
    }   //tearDown

    /**
     * This test checks the start, middle and end with the origin at the blue wall, which is Choreo's own origin.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void loadsPosesFromBlueWall() throws IOException
    {
        TrcField.getField().setOrigin(OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
        TrcPath path = load(SAMPLE_FILE).toPurePursuitPath();

        assertEquals(17, path.getSize());
        assertPose(103.0919, 237.5932, 0.0, path.getWaypoint(0));
        assertPose(194.2308, 200.1149, 0.0, path.getWaypoint(8));
        assertPose(254.2609, 175.4374, 0.0, path.getLastWaypoint());
    }   //loadsPosesFromBlueWall

    /**
     * This test checks the same poses with the origin at the field center, where X points toward the blue wall.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void loadsPosesFromFieldCenter() throws IOException
    {
        TrcField.getField().setOrigin(OriginPosition.FIELD_CENTER);
        TrcPath path = load(SAMPLE_FILE).toPurePursuitPath();

        assertPose(222.5183, -78.7546, 180.0, path.getWaypoint(0));
        assertPose(131.3794, -41.2763, 180.0, path.getWaypoint(8));
        assertPose(71.3493, -16.5988, 180.0, path.getLastWaypoint());
    }   //loadsPosesFromFieldCenter

    /**
     * This test checks the speed, time and distance, which don't depend on the origin.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void loadsMotion() throws IOException
    {
        TrcPath path = load(SAMPLE_FILE).toPurePursuitPath();

        assertEquals(0.0, path.getWaypoint(0).velocity, TOLERANCE);
        assertEquals(193.2377, path.getWaypoint(8).velocity, TOLERANCE);
        assertEquals(0.0, path.getLastWaypoint().velocity, TOLERANCE);
        assertEquals(1.392668, path.getPathDuration(), 1.0e-6);
        assertEquals(path.getArcLength(), path.getLastWaypoint().encoderPosition, TOLERANCE);
    }   //loadsMotion

    /**
     * This test checks that the velocities turn with the field frame: at the field center, both axes are reversed.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void turnsVelocitiesWithFrame() throws IOException
    {
        TrcField.getField().setOrigin(OriginPosition.FIELD_CENTER);
        HolonomicSample sample = load(SAMPLE_FILE).trajectory().getSamples().get(5);

        // In the file: vx = 3.628898, vy = -1.492397, ax = 8.323758, ay = -3.422738.
        assertTrue(sample.velocity.vx < 0.0 && sample.velocity.vy > 0.0);
        assertTrue(sample.acceleration.ax < 0.0 && sample.acceleration.ay > 0.0);
    }   //turnsVelocitiesWithFrame

    /**
     * This test checks the time of a marker: 1 s before the target at 1.392668 s, and the order of several.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void loadsMarkers() throws IOException
    {
        List<TrajectoryDrive.Marker> markers = load(SAMPLE_FILE).markers();

        assertEquals(1, markers.size());
        assertEquals("testEvent", markers.get(0).name());
        assertEquals(0.392668, markers.get(0).time(), 1.0e-6);

        markers = load(TURNING_FILE).markers();
        assertEquals(2, markers.size());
        assertEquals(0.0, markers.get(0).time(), 1.0e-6);
        assertEquals(1.19616, markers.get(1).time(), 1.0e-6);
    }   //loadsMarkers

    /**
     * This test checks the other alliance on both kinds of fields. The turning path starts at (1 m, 1 m) heading 0.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void flipsAlliance() throws IOException
    {
        TrcField.getField().setOrigin(OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
        ChoreoPath blue = load(TURNING_FILE);
        HolonomicSample middle = blue.trajectory().getSamples().get(20);
        HolonomicTrajectory rotated = blue.flipAlliance(false).trajectory();
        HolonomicTrajectory mirrored = blue.flipAlliance(true).trajectory();
        HolonomicSample rotatedMiddle = rotated.getSamples().get(20), mirroredMiddle = mirrored.getSamples().get(20);

        assertEquals(15.541, rotated.start().pose.getX(), 1.0e-6);
        assertEquals(7.069, rotated.start().pose.getY(), 1.0e-6);
        assertEquals(180.0, Math.abs(rotated.start().pose.getRotation().getDegrees()), 1.0e-6);
        assertEquals(-middle.velocity.vx, rotatedMiddle.velocity.vx, 1.0e-9);
        assertEquals(-middle.velocity.vy, rotatedMiddle.velocity.vy, 1.0e-9);
        assertEquals(middle.velocity.omega, rotatedMiddle.velocity.omega, 1.0e-9);

        assertEquals(15.541, mirrored.start().pose.getX(), 1.0e-6);
        assertEquals(1.0, mirrored.start().pose.getY(), 1.0e-6);
        assertEquals(180.0, Math.abs(mirrored.start().pose.getRotation().getDegrees()), 1.0e-6);
        assertEquals(-middle.velocity.vx, mirroredMiddle.velocity.vx, 1.0e-9);
        assertEquals(middle.velocity.vy, mirroredMiddle.velocity.vy, 1.0e-9);
        assertEquals(-middle.velocity.omega, mirroredMiddle.velocity.omega, 1.0e-9);
    }   //flipsAlliance

    /**
     * This test checks the time step and acceleration of each waypoint, and that a heading that passes 180 degrees
     * keeps going. 3.1 to -3.1 radians is a left turn of 4.7662 degrees.
     *
     * @param origin specifies the origin of the field frame.
     * @throws IOException if the file can't be loaded.
     */
    @ParameterizedTest
    @ValueSource(strings = {"FIELD_CENTER", "BLUE_ALLIANCE_WALL_RIGHT_SIDE", "RED_ALLIANCE_WALL_RIGHT_SIDE"})
    public void keepsHeadingContinuous(OriginPosition origin) throws IOException
    {
        TrcField.getField().setOrigin(origin);
        TrcPath path = load(write(3, "\"Swerve\"",
            sample(0.0, 1.0, 3.1, 0.0) + "," + sample(0.5, 1.0, -3.1, 0.254) + "," + sample(0.7, 1.0, -3.0, 0.0)))
            .toPurePursuitPath();

        assertEquals(4.7662, path.getWaypoint(1).pose.angle - path.getWaypoint(0).pose.angle, TOLERANCE);
        assertEquals(5.7296, path.getWaypoint(2).pose.angle - path.getWaypoint(1).pose.angle, TOLERANCE);
        assertEquals(0.5, path.getWaypoint(0).timeStep, 1.0e-9);
        assertEquals(20.0, path.getWaypoint(0).acceleration, TOLERANCE);
        assertEquals(0.2, path.getWaypoint(1).timeStep, 1.0e-9);
        assertEquals(-50.0, path.getWaypoint(1).acceleration, TOLERANCE);
        assertEquals(0.0, path.getWaypoint(2).timeStep, 1.0e-9);
    }   //keepsHeadingContinuous

    /**
     * This test checks that every kind of bad file is reported with the exception that the caller must handle.
     *
     * @throws IOException if a test file can't be written.
     */
    @Test
    public void rejectsBadFiles() throws IOException
    {
        String first = sample(0.0, 1.0, 0.0, 0.0);
        String second = sample(0.1, 1.05, 0.0, 0.0);

        assertRejected(tempDir.resolve("missing.traj"));
        assertRejected(Files.writeString(tempDir.resolve("empty.traj"), ""));
        assertRejected(Files.writeString(tempDir.resolve("cut.traj"), "{\"version\":3,\"trajectory\":{"));
        assertRejected(Files.writeString(tempDir.resolve("other.traj"), "{}"));
        assertRejected(Files.writeString(tempDir.resolve("null.traj"), "null"));
        assertRejected(write(2, "\"Swerve\"", first + "," + second));
        assertRejected(write(3, "\"Differential\"", first + "," + second));
        assertRejected(write(3, "null", ""));
        assertRejected(write(3, "\"Swerve\"", first));
        assertRejected(write(3, "\"Swerve\"", first + "," + first));
        // ChoreoLib reads a missing position as (0, 0).
        assertRejected(write(3, "\"Swerve\"", first + ",{\"t\":0.1}"));
        assertRejected(write(3, "\"Swerve\"", first + ",5"));
        // The same file without a mistake.
        assertEquals(2, load(write(3, "\"Swerve\"", first + "," + second)).trajectory().getSamples().size());
    }   //rejectsBadFiles

    /**
     * This test cuts the turning path after sample 20, as Choreo does at a split point. The first marker is at the
     * start and the second one in the other part.
     *
     * @throws IOException if a file can't be read or written.
     */
    @Test
    public void loadsSplits() throws IOException
    {
        HolonomicTrajectory whole = load(TURNING_FILE).trajectory();
        HolonomicSample cut = whole.getSamples().get(20);
        Path file = Files.writeString(
            tempDir.resolve("split.traj"),
            Files.readString(TURNING_FILE).replaceFirst("\"splits\":\\s*\\[0\\]", "\"splits\":[0,20]"));
        List<ChoreoPath> parts = ChoreoPath.loadSplits(file.toString());

        assertEquals(1, ChoreoPath.loadSplits(TURNING_FILE.toAbsolutePath().toString()).size());
        assertEquals(2, parts.size());
        assertEquals(cut.time, parts.get(0).trajectory().duration(), 1.0e-9);
        assertEquals(whole.duration() - cut.time, parts.get(1).trajectory().duration(), 1.0e-9);
        assertEquals(0.0, parts.get(1).trajectory().start().time);
        assertEquals(cut.pose, parts.get(1).trajectory().start().pose);
        assertEquals(1, parts.get(0).markers().size());
        assertEquals(1.19616 - cut.time, parts.get(1).markers().get(0).time(), 1.0e-6);
    }   //loadsSplits

    /**
     * This test checks every path in the deploy folder. Choreo ignores the heading of a waypoint if only the heading
     * is fixed and not the position, and it may turn the long way between two waypoints.
     *
     * @param file specifies the .traj file.
     * @throws IOException if the file can't be read.
     */
    @ParameterizedTest
    @MethodSource("getRobotFiles")
    public void robotPathsTurnAsAsked(Path file) throws IOException
    {
        // The headings in the file are for Choreo's own origin.
        TrcField.getField().setOrigin(OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
        TrcPath path = load(file).toPurePursuitPath();
        JsonObject json = JsonParser.parseString(Files.readString(file)).getAsJsonObject();
        JsonArray waypoints = json.getAsJsonObject("params").getAsJsonArray("waypoints");
        JsonArray times = json.getAsJsonObject("trajectory").getAsJsonArray("waypoints");
        Double prevHeading = null;

        for (int i = 0; i < times.size(); i++)
        {
            JsonObject waypoint = waypoints.get(i).getAsJsonObject();
            if (!waypoint.get("fixHeading").getAsBoolean()) continue;

            double heading = Math.toDegrees(waypoint.getAsJsonObject("heading").get("val").getAsDouble());
            double pathHeading = getHeading(path, times.get(i).getAsDouble());

            assertEquals(
                0.0, Math.IEEEremainder(pathHeading - heading, 360.0), 2.0,
                "waypoint " + (i + 1) + " must face " + heading + ", fix its position too");
            if (prevHeading != null)
            {
                assertTrue(
                    Math.abs(pathHeading - prevHeading) < 185.0,
                    "turns " + (pathHeading - prevHeading) + " degrees before waypoint " + (i + 1));
            }
            prevHeading = pathHeading;
        }
    }   //robotPathsTurnAsAsked

    /**
     * This method returns the paths that the robot drives.
     *
     * @return .traj files of the deploy folder.
     * @throws IOException if the folder can't be read.
     */
    private static List<Path> getRobotFiles() throws IOException
    {
        try (Stream<Path> files = Files.list(ROBOT_FOLDER))
        {
            return files.filter(file -> file.toString().endsWith(".traj")).toList();
        }
    }   //getRobotFiles

    /**
     * This method looks up the heading of a path, without jumps by full turns.
     *
     * @param path specifies the path.
     * @param time specifies the time of a sample in seconds.
     * @return heading in degrees.
     */
    private static double getHeading(TrcPath path, double time)
    {
        double currTime = 0.0;
        int index = 0;

        while (index + 1 < path.getSize() && currTime < time - 1.0e-4)
        {
            currTime += path.getWaypoint(index++).timeStep;
        }

        return path.getWaypoint(index).pose.angle;
    }   //getHeading

    /**
     * This method loads a file that is not in the deploy folder.
     *
     * @param file specifies the file.
     * @return loaded path.
     * @throws IOException if it can't be loaded.
     */
    private static ChoreoPath load(Path file) throws IOException
    {
        return ChoreoPath.load(file.toAbsolutePath().toString());
    }   //load

    /**
     * This method checks a waypoint's pose. Headings that differ by full turns are the same.
     *
     * @param x specifies the expected x position in inches.
     * @param y specifies the expected y position in inches.
     * @param heading specifies the expected heading in degrees.
     * @param waypoint specifies the waypoint to check.
     */
    private static void assertPose(double x, double y, double heading, TrcWaypoint waypoint)
    {
        assertEquals(x, waypoint.pose.x, TOLERANCE);
        assertEquals(y, waypoint.pose.y, TOLERANCE);
        assertEquals(0.0, Math.IEEEremainder(waypoint.pose.angle - heading, 360.0), TOLERANCE);
    }   //assertPose

    /**
     * This method checks that a file can't be loaded.
     *
     * @param file specifies the file.
     */
    private static void assertRejected(Path file)
    {
        assertThrows(IOException.class, () -> load(file));
    }   //assertRejected

    /**
     * This method creates the JSON text of a sample at y = 1 m that moves along X.
     *
     * @param t specifies the time in seconds.
     * @param x specifies the x position in meters.
     * @param heading specifies the heading in radians.
     * @param vx specifies the velocity in meters per second.
     * @return JSON text.
     */
    private static String sample(double t, double x, double heading, double vx)
    {
        return "{\"t\":" + t + ",\"x\":" + x + ",\"y\":1.0,\"heading\":" + heading + ",\"vx\":" + vx +
               ",\"vy\":0.0,\"omega\":0.0,\"ax\":0.0,\"ay\":0.0,\"alpha\":0.0}";
    }   //sample

    /**
     * This method writes a small .traj file.
     *
     * @param version specifies the version of the file format.
     * @param sampleType specifies the JSON text of the sample type.
     * @param samples specifies the JSON text of the samples.
     * @return written file.
     * @throws IOException if the file can't be written.
     */
    private Path write(int version, String sampleType, String samples) throws IOException
    {
        return Files.writeString(
            tempDir.resolve("test.traj"),
            "{\"name\":\"test\",\"version\":" + version + ",\"events\":[],\"trajectory\":{\"sampleType\":" +
            sampleType + ",\"splits\":[0],\"samples\":[" + samples + "]}}");
    }   //write

    /**
     * This test checks that a name that can't be a file is reported like a missing file. Some are only wrong on
     * Windows.
     *
     * @param name specifies the name.
     */
    @ParameterizedTest
    @ValueSource(strings = {"", "a|b", "Q:\\missing.traj", "\0"})
    public void rejectsBadNames(String name)
    {
        assertThrows(IOException.class, () -> ChoreoPath.load(name));
    }   //rejectsBadNames

}   //class ChoreoPathTest
