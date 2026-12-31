package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.Topic;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import frc.robot.DashboardLayout.Tile;
import frc.robot.constants.Constants;
import frc.robot.subsystems.shooter.ShooterConstants.TurretConstants;
import frc.robot.subsystems.vision.TagTargetTracker;
import frc.robot.subsystems.vision.VisionIO.TagObservation;
import java.io.IOException;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;

/**
 * Runs the whole robot in simulation, in tuning mode, and checks what the Elastic dashboard depends
 * on: every tile's topic exists with the right type, typed gains arrive, and the turret test runs
 * while Back is held and leaves the turret at 0 V when it is let go. One test method, because the
 * robot can be built once per JVM.
 */
class DashboardRobotTest {
    private static final String kOutputs = "/RealOutputs/";
    private static final String kVolts = kOutputs + "Shooter/Turret/Profiled/AppliedVolts";
    private static final String kDegrees = kOutputs + "Shooter/Turret/PositionDegrees";
    private static final String kStatus = kOutputs + "Shooter/Turret/Test/Status";

    private volatile Map<String, LogTable.LogValue> log = Map.of();
    private volatile double mostTurretVolts = 0.0;
    private volatile double lowestTurretDegrees = Double.POSITIVE_INFINITY;
    private volatile double highestTurretDegrees = Double.NEGATIVE_INFINITY;
    private XboxControllerSim driver;

    private void run(double seconds) throws InterruptedException {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            driver.notifyNewData();
            DriverStationSim.notifyNewData();
            SimHooks.stepTiming(0.02);
        }
        Thread.sleep(100); // the logger sends from its own thread
    }

    /** Sees every robot loop, so a short voltage spike or a brief trip past a limit is not missed. */
    private void receive(LogTable table) {
        log = Map.copyOf(table.getAll(false));
        LogTable.LogValue volts = log.get(kVolts);
        if (volts != null) {
            mostTurretVolts = Math.max(mostTurretVolts, Math.abs(volts.getDouble()));
        }
        LogTable.LogValue degrees = log.get(kDegrees);
        if (degrees != null) {
            lowestTurretDegrees = Math.min(lowestTurretDegrees, degrees.getDouble());
            highestTurretDegrees = Math.max(highestTurretDegrees, degrees.getDouble());
        }
    }

    private double number(String key) {
        return log.get(key).getDouble();
    }

    private String text(String key) {
        return log.get(key).getString();
    }

    /**
     * PhotonVision publishes its own camera alerts, and this test runs without its cameras. The name
     * comes from PhotonVision, so a rename there still fails the test.
     */
    private static String photonAlertsTopic() throws ReflectiveOperationException {
        Field group = PhotonCamera.class.getDeclaredField("PHOTON_ALERT_GROUP");
        group.setAccessible(true);
        return "/SmartDashboard/" + group.get(null);
    }

    private static Object field(Object owner, String name) throws ReflectiveOperationException {
        Field field = owner.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return field.get(owner);
    }

    /** What a camera reports when it sees the demo target (tag 1) 2 m in front of the robot. */
    private static void seeDemoTarget(Robot robot) throws ReflectiveOperationException {
        TagTargetTracker target =
                (TagTargetTracker) field(field(robot, "robotContainer"), "tagTarget");
        Transform3d ahead = new Transform3d(2.0, 0.0, 0.5, Rotation3d.kZero);
        target.update(new TagObservation[] {new TagObservation(1, 0.0, ahead)});
    }

    private static List<String> missingTopics() throws IOException, ReflectiveOperationException {
        Map<String, String> types = new TreeMap<>();
        types.put(photonAlertsTopic() + "/.type", "string");
        for (Topic topic : NetworkTableInstance.getDefault().getTopics()) {
            types.put(topic.getName(), topic.getTypeString());
        }
        List<String> missing = new ArrayList<>();
        List<Tile> tiles = new ArrayList<>(DashboardLayout.tiles(DashboardLayout.MATCH));
        tiles.addAll(DashboardLayout.tiles(DashboardLayout.DEMO));
        for (Tile tile : tiles) {
            boolean wholeTable = tile.dataType().isEmpty();
            String actual = types.get(tile.topic() + (wholeTable ? "/.type" : ""));
            if (!(wholeTable ? "string" : tile.dataType()).equals(actual)) {
                missing.add(tile.name() + ": " + tile.topic() + " is " + actual);
            }
        }
        return missing;
    }

    @Test
    void theDashboardAndTheTurretTestWorkOnTheWholeRobot() throws Exception {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.setProgramStarted();
        SimHooks.pauseTiming();
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setDsAttached(true);
        driver = new XboxControllerSim(0);
        Constants.tuningMode = true;
        Constants.simulateCameras = false;
        Logger.addDataReceiver(this::receive);
        Robot robot = new Robot();
        Thread loop = new Thread(robot::startCompetition, "robot");
        loop.setDaemon(true);
        loop.start();
        Thread.sleep(1000);
        run(0.5);

        // X is the test shot: it publishes the shot numbers on the Shooter tab.
        DriverStationSim.setEnabled(true);
        driver.setXButton(true);
        run(0.5);
        driver.setXButton(false);
        run(0.5);
        seeDemoTarget(robot);
        run(0.2);
        assertEquals(List.of(), missingTopics());
        assertTrue(log.get(kOutputs + "DemoTarget/HasTarget").getBoolean());
        assertEquals(2.0, number(kOutputs + "DemoTarget/DistanceMeters"), 0.05);

        // A demo gets no pop-up about hub shifts.
        NetworkTableInstance nt = NetworkTableInstance.getDefault();
        assertEquals("", nt.getEntry("/Elastic/RobotNotifications").getString(""));

        // Gains typed on the dashboard.
        nt.getEntry("/Tuning/Turret/kP").setDouble(45.0);
        nt.getEntry("/Tuning/Intake/kP").setDouble(900.0);
        nt.getEntry("/Tuning/Flywheel/kP").setDouble(0.3);
        nt.getEntry("/Tuning/Hood/kP").setDouble(280.0);
        run(0.2);
        assertTrue(text(kOutputs + "Tuning/Turret/InUse").contains("kP 45 "));
        assertEquals("OK", text(kOutputs + "Tuning/Turret/Message"));
        assertEquals("kP must be 0 to 150. Still using 72", text(kOutputs + "Tuning/Intake/Message"));
        assertTrue(text(kOutputs + "Tuning/Flywheel/InUse").contains("kP 0.3 "));
        assertTrue(text(kOutputs + "Tuning/Hood/InUse").contains("kP 280 "));

        // Turret test: runs while Back is held, inside its voltage limit.
        // The angle range starts here because the very first loop logs the encoder before it is seeded.
        lowestTurretDegrees = Double.POSITIVE_INFINITY;
        highestTurretDegrees = Double.NEGATIVE_INFINITY;
        mostTurretVolts = 0.0;
        driver.setBackButton(true);
        run(2.6);
        assertTrue(text(kStatus).startsWith("Measuring"), text(kStatus));
        assertTrue(mostTurretVolts > 0.5, "the turret was driven");
        assertTrue(mostTurretVolts <= TurretConstants.kTestVolts, "volts " + mostTurretVolts);

        // Letting go stops the motor at once, and the turret stays where it is.
        driver.setBackButton(false);
        run(0.3);
        double stoppedAt = number(kDegrees);
        mostTurretVolts = 0.0;
        run(1.0);
        assertTrue(text(kStatus).startsWith("Stopped early"), text(kStatus));
        assertEquals(0.0, mostTurretVolts);
        assertEquals(stoppedAt, number(kDegrees), 0.5);

        // Held to the end it finishes, scores the moves, and stays inside the travel limits.
        driver.setBackButton(true);
        run(28.0);
        assertEquals("Done", text(kStatus));
        assertTrue(!text(kOutputs + "Shooter/Turret/Test/Moves/Advice").equals("-"));
        assertTrue(mostTurretVolts <= TurretConstants.kTestVolts, "volts " + mostTurretVolts);

        double lowLimit = TurretConstants.kSoftLimitMin.in(Degrees);
        double highLimit = TurretConstants.kSoftLimitMax.in(Degrees);
        assertTrue(lowestTurretDegrees >= lowLimit, "lowest angle " + lowestTurretDegrees);
        assertTrue(highestTurretDegrees <= highLimit, "highest angle " + highestTurretDegrees);

        // Measuring again with other gains typed in must not put them on the old score.
        String scored = text(kOutputs + "Shooter/Turret/Test/LastMoves");
        assertTrue(scored.startsWith("kP 45,"), scored);
        driver.setBackButton(false);
        nt.getEntry("/Tuning/Turret/kP").setDouble(50.0);
        nt.getEntry("/SmartDashboard/Turret Test/selected").setString("Measure only");
        run(0.2);
        driver.setBackButton(true);
        run(17.0);
        assertEquals("Done", text(kStatus));
        assertEquals(scored, text(kOutputs + "Shooter/Turret/Test/LastMoves"));

        // Disabling in the middle of a run stops it too. A lost Driver Station does the same.
        driver.setBackButton(false);
        run(0.1);
        driver.setBackButton(true);
        run(2.0);
        DriverStationSim.setEnabled(false);
        run(0.2);
        assertTrue(text(kStatus).startsWith("Stopped early"), text(kStatus));
        assertEquals(0.0, number(kVolts));
    }
}
