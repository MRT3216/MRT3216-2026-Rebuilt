package frc.robot.util.control;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.shooter.ShooterConstants.TurretConstants;
import frc.robot.util.control.ProfiledMechanismController.Gains;
import frc.robot.util.control.ProfiledMechanismController.Limits;
import frc.robot.util.control.ProfiledMechanismController.Output;
import org.junit.jupiter.api.Test;

class ProfiledMechanismControllerTest {
    private static final double kDt = 0.02;
    private static final double kDegree = 1.0 / 360.0;

    // Turret-like numbers: NEO 27:1, about 0.05 kg m^2 (see ShooterConstants.TurretConstants).
    private static final double kS = 0.3;
    private static final double kV = 3.42;
    private static final double kA = 0.05;

    private static Limits turretLimits(double maxVolts) {
        return new Limits(
                600.0 * kDegree, // 600 deg/s
                2400.0 * kDegree, // 2400 deg/s^2
                maxVolts,
                -90.0 * kDegree,
                155.0 * kDegree,
                1.0 * kDegree,
                0.5 * kDegree,
                30.0 * kDegree,
                0.0);
    }

    /**
     * Simple DC-motor mechanism with Coulomb friction and optional gravity, stepped at 1 ms with the
     * controller's voltage held for each 20 ms loop.
     */
    private static final class Plant {
        final double plantKs;
        final double plantKv;
        final double plantKa;
        final double plantKg;
        final double gravityZero;
        double position;
        double velocity;

        Plant(double ks, double kv, double ka, double kg, double gravityZero, double start) {
            this.plantKs = ks;
            this.plantKv = kv;
            this.plantKa = ka;
            this.plantKg = kg;
            this.gravityZero = gravityZero;
            this.position = start;
        }

        void step(double volts, double dt) {
            int substeps = 20;
            double h = dt / substeps;
            for (int i = 0; i < substeps; i++) {
                double gravity = plantKg * Math.cos(2.0 * Math.PI * (position + gravityZero));
                double drive = volts - gravity - plantKv * velocity;
                if (Math.abs(velocity) < 1e-4 && Math.abs(drive) <= plantKs) {
                    velocity = 0.0; // stuck by static friction
                    continue;
                }
                double friction = plantKs * Math.signum(Math.abs(velocity) > 1e-4 ? velocity : drive);
                double accel = (drive - friction) / plantKa;
                velocity += accel * h;
                position += velocity * h;
            }
        }
    }

    private static Output run(
            ProfiledMechanismController controller, Plant plant, double goal, double seconds) {
        Output out = null;
        int loops = (int) Math.round(seconds / kDt);
        for (int i = 0; i < loops; i++) {
            out = controller.calculate(plant.position, plant.velocity, goal, kDt);
            plant.step(out.volts(), kDt);
        }
        return out;
    }

    @Test
    void feedforwardAloneFollowsAMatchedPlant() {
        var controller =
                new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 0, 0), turretLimits(12));
        var plant = new Plant(kS, kV, kA, 0, 0, 0);
        double maxLag = 0;
        double goal = 90.0 * kDegree;
        for (int i = 0; i < 100; i++) {
            Output out = controller.calculate(plant.position, plant.velocity, goal, kDt);
            plant.step(out.volts(), kDt);
            maxLag = Math.max(maxLag, Math.abs(out.referencePosition() - plant.position));
        }
        assertTrue(maxLag < 3.0 * kDegree, "lag was " + maxLag / kDegree + " deg");
        assertEquals(goal, plant.position, 2.0 * kDegree);
    }

    @Test
    void feedbackSettlesWithinToleranceAndReportsAtGoal() {
        // Plant is 30% heavier and has more friction than the gains assume.
        var controller =
                new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 2.0), turretLimits(12));
        var plant = new Plant(0.45, kV * 1.1, kA * 1.3, 0, 0, 0);
        Output out = run(controller, plant, 45.0 * kDegree, 1.0);
        assertEquals(45.0 * kDegree, plant.position, 1.0 * kDegree);
        assertTrue(out.atGoal());
    }

    @Test
    void staticFrictionIsBeatenWhenTheProfileHasStopped() {
        // kP alone is too weak to break 0.45 V of friction from 2 deg away; kS on the error does it.
        var limits = turretLimits(12);
        var weakP = new Gains(0.45, kV, kA, 0, 36.0, 0); // 0.1 V per degree, like the 2026 turret
        var plant = new Plant(0.45, kV, kA, 0, 0, 0);
        var controller = new ProfiledMechanismController(weakP, limits);
        controller.reset(0, 0);
        Output out = run(controller, plant, 3.0 * kDegree, 1.0);
        assertEquals(3.0 * kDegree, plant.position, 0.6 * kDegree);
        assertTrue(Math.abs(out.feedforwardVolts()) <= 0.45 + 1e-9);
    }

    @Test
    void noStaticVoltageInsideTheDeadband() {
        var controller =
                new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 0, 0), turretLimits(12));
        controller.reset(0.2 * kDegree, 0);
        Output out = controller.calculate(0.2 * kDegree, 0, 0, kDt);
        assertEquals(0.0, out.feedforwardVolts(), 1e-6);
    }

    @Test
    void referenceRespectsVelocityAndAcceleration() {
        var limits = turretLimits(12);
        var controller = new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 0), limits);
        var plant = new Plant(kS, kV, kA, 0, 0, -80.0 * kDegree);
        for (int i = 0; i < 100; i++) {
            Output out = controller.calculate(plant.position, plant.velocity, 150.0 * kDegree, kDt);
            plant.step(out.volts(), kDt);
            assertTrue(Math.abs(out.referenceVelocity()) <= limits.maxVelocity() + 1e-9);
            assertTrue(Math.abs(out.referenceAcceleration()) <= limits.maxAcceleration() + 1e-6);
        }
    }

    @Test
    void outputNeverExceedsTheVoltageCap() {
        var controller =
                new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 720.0, 0), turretLimits(12));
        controller.setMaxVolts(2.0);
        var plant = new Plant(kS, kV, kA, 0, 0, 0);
        for (int i = 0; i < 100; i++) {
            Output out = controller.calculate(plant.position, plant.velocity, 120 * kDegree, kDt);
            plant.step(out.volts(), kDt);
            assertTrue(Math.abs(out.volts()) <= 2.0 + 1e-9);
        }
        controller.setMaxVolts(50.0);
        assertEquals(12.0, controller.getMaxVolts(), 1e-9);
    }

    @Test
    void goalOutsideTravelIsClamped() {
        var limits = turretLimits(12);
        var controller = new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 0), limits);
        Output out = controller.calculate(0, 0, 200.0 * kDegree, 5.0 * kDegree, kDt);
        assertEquals(limits.maxPosition(), out.goalPosition(), 1e-12);
        out = controller.calculate(0, 0, -120.0 * kDegree, kDt);
        assertEquals(limits.minPosition(), out.goalPosition(), 1e-12);
    }

    @Test
    void neverPushesFurtherPastALimit() {
        var limits = turretLimits(12);
        var controller = new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 0), limits);
        double beyond = limits.maxPosition() + 2.0 * kDegree;
        controller.reset(beyond, 0.5);
        Output out = controller.calculate(beyond, 0.5, limits.maxPosition() + 10 * kDegree, kDt);
        assertTrue(out.volts() <= 0.0);
        double below = limits.minPosition() - 2.0 * kDegree;
        controller.reset(below, -0.5);
        out = controller.calculate(below, -0.5, limits.minPosition() - 10 * kDegree, kDt);
        assertTrue(out.volts() >= 0.0);
    }

    @Test
    void neverPushesOutwardAtExactlyALimit() {
        var limits = turretLimits(12);
        var controller = new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 0), limits);
        controller.reset(limits.maxPosition(), 0.5);
        Output out = controller.calculate(limits.maxPosition(), 0.5, limits.maxPosition(), kDt);
        assertTrue(out.volts() <= 0.0, "outward at max: " + out.volts());
        controller.reset(limits.minPosition(), -0.5);
        out = controller.calculate(limits.minPosition(), -0.5, limits.minPosition(), kDt);
        assertTrue(out.volts() >= 0.0, "outward at min: " + out.volts());
    }

    @Test
    void nonFiniteSamplesGiveZeroVoltsAndRestartFromTheNextGoodOne() {
        var controller =
                new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 0), turretLimits(12));
        controller.reset(0, 0);
        for (int i = 0; i < 10; i++) {
            controller.calculate(0, 0, 90.0 * kDegree, kDt);
        }
        double[] bad = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (double b : bad) {
            assertEquals(0.0, controller.calculate(b, 0, 90.0 * kDegree, kDt).volts());
            assertEquals(0.0, controller.calculate(0, b, 90.0 * kDegree, kDt).volts());
            assertEquals(0.0, controller.calculate(0, 0, b, kDt).volts());
            assertEquals(0.0, controller.calculate(0, 0, 90.0 * kDegree, b, kDt).volts());
        }
        // Next good sample restarts the profile from the measurement, not the old reference.
        Output out = controller.calculate(10.0 * kDegree, 0, 90.0 * kDegree, kDt);
        assertTrue(Double.isFinite(out.volts()));
        assertTrue(Math.abs(out.referencePosition() - 10.0 * kDegree) < 1.0 * kDegree);
    }

    @Test
    void rejectsNonFiniteSettings() {
        var controller =
                new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 0), turretLimits(12));
        assertThrows(IllegalArgumentException.class, () -> controller.calculate(0, 0, 0, Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> controller.calculate(0, 0, 0, 0.0));
        assertThrows(IllegalArgumentException.class, () -> controller.setMaxVolts(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new Gains(Double.NaN, 0, 0, 0, 0, 0));
        assertThrows(
                IllegalArgumentException.class,
                () -> new Limits(1, 1, Double.POSITIVE_INFINITY, -1, 1, 0.01, 0.01, 0.1, 0));
    }

    @Test
    void blockedMechanismRestartsTheProfileInsteadOfWindingUp() {
        var limits = turretLimits(12);
        var controller = new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 0), limits);
        controller.reset(0, 0);
        Output out = null;
        // Mechanism held at 0 while the profile runs toward 120 deg.
        for (int i = 0; i < 50; i++) {
            out = controller.calculate(0, 0, 120.0 * kDegree, kDt);
        }
        assertTrue(Math.abs(out.referencePosition()) <= limits.resyncError() + 0.05);
        assertTrue(Math.abs(out.feedbackVolts()) < 180.0 * (limits.resyncError() + 0.05));
    }

    @Test
    void tracksAMovingGoalWithSmallError() {
        // Robot turning at 90 deg/s: turret goal sweeps from -60 deg at -90 deg/s.
        var controller =
                new ProfiledMechanismController(new Gains(kS, kV, kA, 0, 180.0, 2.0), turretLimits(12));
        var plant = new Plant(kS, kV, kA, 0, 0, 0);
        double goalVelocity = -90.0 * kDegree;
        double goal = 0;
        double worst = 0;
        for (int i = 0; i < 50; i++) {
            goal += goalVelocity * kDt;
            Output out = controller.calculate(plant.position, plant.velocity, goal, goalVelocity, kDt);
            plant.step(out.volts(), kDt);
            if (i > 25) {
                worst = Math.max(worst, Math.abs(goal - plant.position));
            }
        }
        assertTrue(worst < 2.0 * kDegree, "tracking error " + worst / kDegree + " deg");
    }

    @Test
    void gravityFeedforwardHoldsAnArm() {
        // Intake-pivot-like: kG 0.21 V, 0 = horizontal. Holding at 30 deg needs kG * cos(30 deg).
        var limits =
                new Limits(1.0, 4.0, 12, -15.0 * kDegree, 130.0 * kDegree, kDegree, 0.5 * kDegree, 0.1, 0);
        var controller = new ProfiledMechanismController(new Gains(0, 0, 0, 0.21, 0, 0), limits);
        controller.reset(30.0 * kDegree, 0);
        Output out = controller.calculate(30.0 * kDegree, 0, 30.0 * kDegree, kDt);
        assertEquals(0.21 * Math.cos(Math.toRadians(30)), out.volts(), 1e-9);
        assertFalse(Double.isNaN(out.volts()));
    }

    @Test
    void rejectsBadLimits() {
        assertThrows(
                IllegalArgumentException.class, () -> new Limits(0, 1, 12, -1, 1, 0.01, 0.01, 0.1, 0));
        assertThrows(
                IllegalArgumentException.class, () -> new Limits(1, 1, 12, 1, -1, 0.01, 0.01, 0.1, 0));
    }

    @Test
    void noFeedbackWhenTheMechanismIsWhereTheProfileWasAtTheStartOfTheLoop() {
        // kV and kS are 0, so any output is feedback.
        var controller =
                new ProfiledMechanismController(new Gains(0, 0, 0, 0, 60, 5), turretLimits(12));
        controller.reset(0.0, 0.0);
        double position = 0.0;
        double velocity = 0.0;
        for (int i = 0; i < 10; i++) {
            Output out = controller.calculate(position, velocity, 90.0 * kDegree, kDt);
            assertEquals(0.0, out.feedbackVolts(), 1e-9);
            assertTrue(out.referencePosition() > position);
            position = out.referencePosition();
            velocity = out.referenceVelocity();
        }

        // Half a degree behind and 0.1 rot/s slow pushes forward: 60 * 0.5/360 + 5 * 0.1.
        Output behind =
                controller.calculate(position - 0.5 * kDegree, velocity - 0.1, 90.0 * kDegree, kDt);
        assertEquals(0.58333, behind.feedbackVolts(), 1e-4);
    }

    @Test
    void turretGainsSettleWithALateEncoderReading() {
        // The robot's own turret gains, at 8 V, with readings 25 ms old. kP = 180 swings forever here.
        Gains gains =
                new Gains(
                        TurretConstants.kProfiledS,
                        TurretConstants.kProfiledV,
                        TurretConstants.kProfiledA,
                        0,
                        TurretConstants.kProfiledP,
                        TurretConstants.kProfiledD);
        var controller = new ProfiledMechanismController(gains, turretLimits(8));
        double goal = 45.0 * kDegree;
        Plant plant = new Plant(0.25, 3.42, 0.05, 0, 0, 0);
        int delayMs = 25;
        double[] positions = new double[delayMs + 1]; // [0] is the oldest
        double[] velocities = new double[delayMs + 1];
        double highest = 0.0;
        double worstLate = 0.0;
        for (int loop = 0; loop < 150; loop++) {
            double volts = controller.calculate(positions[0], velocities[0], goal, kDt).volts();
            for (int ms = 0; ms < 20; ms++) {
                plant.step(volts, 0.001);
                System.arraycopy(positions, 1, positions, 0, delayMs);
                System.arraycopy(velocities, 1, velocities, 0, delayMs);
                positions[delayMs] = plant.position;
                velocities[delayMs] = plant.velocity;
            }
            highest = Math.max(highest, plant.position);
            if (loop >= 50) { // after the first second
                worstLate = Math.max(worstLate, Math.abs(plant.position - goal));
            }
        }
        assertTrue(highest < goal + 9.0 * kDegree, "peak " + highest / kDegree);
        assertTrue(worstLate < 1.0 * kDegree, "late error " + worstLate / kDegree);
    }

    @Test
    void liveProfileLimitsNeverPassTheOnesInTheCode() {
        ProfiledMechanismController controller =
                new ProfiledMechanismController(
                        new Gains(0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
                        new Limits(1.0, 2.0, 12.0, -10.0, 10.0, 0.01, 0.01, 5.0, 0.0));
        controller.setProfileLimits(50.0, 500.0);
        controller.reset(0.0, 0.0);
        double fastest = 0.0;
        double position = 0.0;
        for (int i = 0; i < 100; i++) {
            Output output = controller.calculate(position, 0.0, 5.0, 0.02);
            position = output.referencePosition();
            fastest = Math.max(fastest, output.referenceVelocity());
        }
        assertEquals(1.0, fastest, 1e-9);
    }

    @Test
    void newGainsTakeEffectAtOnce() {
        ProfiledMechanismController controller =
                new ProfiledMechanismController(
                        new Gains(0.0, 0.0, 0.0, 0.0, 10.0, 0.0),
                        new Limits(1.0, 2.0, 12.0, -10.0, 10.0, 0.0, 0.0, 5.0, 0.0));
        controller.reset(0.0, 0.0);
        double before = controller.calculate(-0.1, 0.0, 0.0, 0.02).volts();
        controller.setGains(new Gains(0.0, 0.0, 0.0, 0.0, 20.0, 0.0));
        double after = controller.calculate(-0.1, 0.0, 0.0, 0.02).volts();
        assertEquals(2.0 * before, after, 1e-9);
        assertTrue(before > 0.0);
    }
}
