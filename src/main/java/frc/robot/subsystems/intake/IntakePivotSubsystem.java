package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kD;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kD_sim;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kGearing;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kI;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kI_sim;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kLength;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kMass;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kMaxAccel;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kMaxVelocity;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kMotorInverted;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kP;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kP_sim;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kStatorCurrentLimit;
import static frc.robot.subsystems.intake.IntakeConstants.Pivot.kTolerance;

import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkFlex;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.constants.Constants;
import frc.robot.constants.RobotMap;
import frc.robot.subsystems.intake.IntakeConstants.Pivot;
import frc.robot.util.control.AbsoluteAngle;
import frc.robot.util.control.FeedSweep;
import frc.robot.util.control.LiveGains;
import frc.robot.util.control.ProfiledMechanismController;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.local.SparkWrapper;

/**
 * AdvantageKit-ready Intake Pivot Subsystem for MRT 3216.
 *
 * <p>This subsystem manages a single-Kraken intake arm pivot using the YAMS library and Phoenix 6.
 * It utilizes an IO-layer abstraction for full log replay capabilities, ensuring that hardware
 * states (Inputs) are separated from software commands (Outputs).
 */
public class IntakePivotSubsystem extends SubsystemBase {
    private static final String kIntakeArmMotorTelemetry = "IntakeArmMotor";
    private static final String kIntakeArmMechTelemetry = "IntakeArmMech";

    // region Inputs & telemetry

    /**
     * IO inputs for the Intake Pivot. AutoLogged to provide synchronized data for AdvantageScope and
     * log replay.
     */
    @AutoLog
    public static class IntakePivotInputs {
        /** Actual angle of the intake arm. */
        public Angle angle = Degrees.of(0);
        /** Actual angular velocity of the intake arm. */
        public AngularVelocity velocity = DegreesPerSecond.of(0);
        /** Current target angle requested from the motor controller. */
        public Angle setpoint = Degrees.of(0);
        /** Applied voltage across the motor. */
        public Voltage volts = Volts.of(0);
        /** Stator current draw of the motor. */
        public Current current = Amps.of(0);
        /** Through-bore reading on the left SPARK Flex, raw 0-1 rotation. */
        public double absoluteRawRotations = 0.0;
        /** Through-bore reading as an arm angle, rollover moved half a turn from deployed. */
        public Angle absoluteAngle = Degrees.of(0);
        /** True when the through-bore reading is finite and inside the arm's possible travel. */
        public boolean absoluteValid = false;
    }

    private final IntakePivotInputsAutoLogged intakePivotInputs = new IntakePivotInputsAutoLogged();

    // endregion

    // region Hardware

    /* Hardware controllers (left master, right follower) */
    private final SparkFlex leftPivotMotor =
            new SparkFlex(RobotMap.Intake.Pivot.kLeftMotorId, SparkFlex.MotorType.kBrushless);
    private final SparkFlex rightPivotMotor =
            new SparkFlex(RobotMap.Intake.Pivot.kRightMotorId, SparkFlex.MotorType.kBrushless);

    /** Through-bore on the left SPARK Flex data port, read directly (not as YAMS feedback). */
    private final SparkAbsoluteEncoder absoluteEncoder = leftPivotMotor.getAbsoluteEncoder();

    // endregion

    // region Controller & mechanism

    /* Configuration for the Smart Motor Controller (SMC) */
    private final SmartMotorControllerConfig motorConfig;

    /** The SmartMotorController abstraction that allows for hardware/sim parity. */
    private final SmartMotorController smartMotor;

    /* High-level mechanism configuration */
    private final ArmConfig intakePivotConfig;

    private final Arm intakePivot;

    /** roboRIO profile + feedforward used when {@link Pivot#kUseProfiledControl} is on. */
    private final ProfiledMechanismController profiled =
            new ProfiledMechanismController(
                    new ProfiledMechanismController.Gains(
                            Pivot.kProfiledS,
                            Pivot.kProfiledV,
                            Pivot.kProfiledA,
                            Pivot.kProfiledG,
                            Pivot.kProfiledP,
                            Pivot.kProfiledD),
                    new ProfiledMechanismController.Limits(
                            Pivot.kProfiledMaxVelocity.in(RotationsPerSecond),
                            Pivot.kProfiledMaxAccel.in(RotationsPerSecondPerSecond),
                            Pivot.kProfiledMaxVolts,
                            Pivot.kProfiledMinAngle.in(Rotations),
                            Pivot.kProfiledMaxAngle.in(Rotations),
                            kTolerance.in(Rotations),
                            Degrees.of(0.5).in(Rotations),
                            Degrees.of(20).in(Rotations),
                            -Pivot.kHorizontalAngle.in(Rotations)));

    /** The profiled controller's gains and the feed sweep, typed on the dashboard in tuning mode. */
    private final LiveGains liveGains =
            new LiveGains("Intake", Constants.tuningMode)
                    .add("kS", Pivot.kProfiledS, 0.0, 1.5)
                    .add("kG", Pivot.kProfiledG, 0.0, 1.5)
                    .add("kV", Pivot.kProfiledV, 0.5, 8.0)
                    .add("kA", Pivot.kProfiledA, 0.0, 0.5)
                    .add("kP", Pivot.kProfiledP, 0.0, 150.0)
                    .add("kD", Pivot.kProfiledD, 0.0, 5.0)
                    .add(
                            "MaxSpeed",
                            Pivot.kProfiledMaxVelocity.in(DegreesPerSecond),
                            10.0,
                            Pivot.kProfiledMaxVelocity.in(DegreesPerSecond))
                    .add(
                            "MaxAccel",
                            Pivot.kProfiledMaxAccel.in(DegreesPerSecondPerSecond),
                            50.0,
                            Pivot.kProfiledMaxAccel.in(DegreesPerSecondPerSecond))
                    .add("SweepSeconds", Pivot.kSweepRiseSeconds, 1.0, 15.0);

    private static final double kLoopSeconds = 0.02;

    /** Last loop's profile position, for logging how far the arm is from its plan. */
    private double previousReferenceDeg = Double.NaN;

    /**
     * Possible arm travel (hard stops plus 5 deg). A through-bore reading outside it is not trusted.
     */
    private static final Angle kPlausibleMin = Pivot.kHardLimitMin.minus(Degrees.of(5));

    private static final Angle kPlausibleMax = Pivot.kHardLimitMax.plus(Degrees.of(5));

    /**
     * True once the motor encoder has been seeded from a plausible through-bore reading. Profiled
     * output is 0 V until then, so software limits never act on a guessed position.
     */
    private boolean positionTrusted = false;

    /** Feed sweep: true while the arm is too far from the sweep's goal, and for how long. */
    private boolean sweepBehind = false;

    private Debouncer sweepBlocked = new Debouncer(Pivot.kSweepBlockedSeconds);

    // endregion

    // region Constructor

    /** Initializes the subsystem, sets signal update frequencies, and optimizes CAN utilization. */
    public IntakePivotSubsystem() {
        // Initialize motor controller config in constructor to avoid object-escape
        motorConfig =
                new SmartMotorControllerConfig(this)
                        .withControlMode(ControlMode.CLOSED_LOOP)
                        .withClosedLoopController(kP, kI, kD, kMaxVelocity, kMaxAccel)
                        .withSimClosedLoopController(kP_sim, kI_sim, kD_sim, kMaxVelocity, kMaxAccel)
                        // .withFeedforward(armFeedforward())
                        // .withSimFeedforward(armFeedforwardSim())
                        .withTelemetry(kIntakeArmMotorTelemetry, Constants.telemetryVerbosity())
                        .withGearing(kGearing)
                        .withMotorInverted(kMotorInverted)
                        .withIdleMode(MotorMode.BRAKE)
                        .withStatorCurrentLimit(kStatorCurrentLimit)
                        .withVoltageCompensation(Volts.of(12))
                        .withOpenLoopRampRate(Seconds.of(0.25))
                        // .withExternalEncoder(leftPivotMotor.getAbsoluteEncoder())
                        // .withExternalEncoderInverted(false)
                        // .withUseExternalFeedbackEncoder(true)
                        // .withExternalEncoderZeroOffset(kEncoderZeroOffset)
                        // .withExternalEncoderGearing(new MechanismGearing(GearBox.fromStages("1:1")))
                        .withFollowers(Pair.of(rightPivotMotor, true));

        smartMotor = new SparkWrapper(leftPivotMotor, DCMotor.getNeoVortex(2), motorConfig);

        intakePivotConfig =
                new ArmConfig(smartMotor)
                        .withMass(kMass)
                        .withLength(kLength)
                        .withTelemetry(kIntakeArmMechTelemetry, Constants.telemetryVerbosity())
                        // .withSoftLimits(kSoftLimitMin, kSoftLimitMax)
                        .withStartingPosition(Degrees.of(90))
                        .withHardLimit(Degrees.of(0), Degrees.of(90));
        intakePivot = new Arm(intakePivotConfig);
        Logger.recordOutput("Intake/Pivot/Profiled/Enabled", Pivot.kUseProfiledControl);
        // So the dashboard graphs have a line before the first move.
        Logger.recordOutput("Intake/Pivot/Profiled/ErrorDeg", 0.0);
        Logger.recordOutput("Intake/Pivot/Profiled/AppliedVolts", 0.0);
        liveGains.log();

        // Profiled mode trusts the through-bore, not the 90 deg boot guess above.
        // (Sim has no through-bore, so it keeps the YAMS starting position.)
        if (RobotBase.isSimulation()) {
            positionTrusted = true; // sim starts at the known YAMS starting position
        } else if (Pivot.kUseProfiledControl) {
            double raw = absoluteEncoder.getPosition();
            trySeed(
                    raw,
                    AbsoluteAngle.centered(
                            raw, Pivot.kAbsoluteZeroRotations, Pivot.kAbsoluteEncoderInverted));
        }
    }

    // endregion

    // region Lifecycle

    /**
     * Updates the AdvantageKit "inputs" by reading hardware state. Provides synchronized telemetry
     * for log replay.
     */
    private void updateInputs() {
        intakePivotInputs.angle = intakePivot.getAngle();
        intakePivotInputs.velocity = smartMotor.getMechanismVelocity();
        intakePivotInputs.volts = smartMotor.getVoltage();
        intakePivotInputs.current = smartMotor.getStatorCurrent();
        intakePivotInputs.setpoint = smartMotor.getMechanismPositionSetpoint().orElse(Degrees.of(0));
        intakePivotInputs.absoluteRawRotations = absoluteEncoder.getPosition();
        intakePivotInputs.absoluteAngle =
                Rotations.of(
                        AbsoluteAngle.centered(
                                intakePivotInputs.absoluteRawRotations,
                                Pivot.kAbsoluteZeroRotations,
                                Pivot.kAbsoluteEncoderInverted));
        intakePivotInputs.absoluteValid =
                AbsoluteAngle.isPlausible(
                        intakePivotInputs.absoluteRawRotations,
                        intakePivotInputs.absoluteAngle.in(Rotations),
                        kPlausibleMin.in(Rotations),
                        kPlausibleMax.in(Rotations));
        Logger.recordOutput(
                "Mechanisms/IntakePivotIsMoving",
                Math.abs(intakePivotInputs.velocity.in(DegreesPerSecond)) > 2.0);

        Robot.batteryLogger.reportCurrentUsage("IntakePivot", intakePivotInputs.current.in(Amps));
    }

    @Override
    public void periodic() {
        updateInputs();
        Logger.processInputs("Intake/Pivot", intakePivotInputs);
        Logger.recordOutput("Intake/Pivot/PositionDegrees", intakePivotInputs.angle.in(Degrees));
        intakePivot.updateTelemetry();
        if (Constants.tuningMode) {
            if (liveGains.update()) {
                applyLiveGains();
            }
            liveGains.log();
        }

        // While disabled and still, keep the motor encoder matched to the through-bore so slips
        // against the hard stops never carry into the next enable.
        if (Pivot.kUseProfiledControl
                && RobotBase.isReal()
                && DriverStation.isDisabled()
                && Math.abs(intakePivotInputs.velocity.in(DegreesPerSecond)) < 1.0
                && (!positionTrusted
                        || Math.abs(
                                        intakePivotInputs.absoluteAngle.in(Degrees)
                                                - intakePivotInputs.angle.in(Degrees))
                                > 1.0)) {
            trySeed(
                    intakePivotInputs.absoluteRawRotations, intakePivotInputs.absoluteAngle.in(Rotations));
        }
        Logger.recordOutput("Intake/Pivot/Profiled/PositionTrusted", positionTrusted);
    }

    private void applyLiveGains() {
        profiled.setGains(
                new ProfiledMechanismController.Gains(
                        liveGains.get("kS"),
                        liveGains.get("kV"),
                        liveGains.get("kA"),
                        liveGains.get("kG"),
                        liveGains.get("kP"),
                        liveGains.get("kD")));
        profiled.setProfileLimits(liveGains.get("MaxSpeed") / 360.0, liveGains.get("MaxAccel") / 360.0);
    }

    /** Seed the motor encoder from the through-bore, only if the reading is plausible. */
    private void trySeed(double rawRotations, double angleRotations) {
        boolean plausible =
                AbsoluteAngle.isPlausible(
                        rawRotations, angleRotations, kPlausibleMin.in(Rotations), kPlausibleMax.in(Rotations));
        Logger.recordOutput("Intake/Pivot/Profiled/SeedRejected", !plausible);
        if (!plausible) {
            return;
        }
        smartMotor.setEncoderPosition(Rotations.of(angleRotations));
        positionTrusted = true;
        Logger.recordOutput("Intake/Pivot/Profiled/SeededDeg", angleRotations * 360.0);
    }

    /** Zero output; used when a profiled command ends or is interrupted. */
    private void stopOutput() {
        smartMotor.setVoltage(Volts.of(0));
        Logger.recordOutput("Intake/Pivot/Profiled/AppliedVolts", 0.0);
    }

    @Override
    public void simulationPeriodic() {
        intakePivot.simIterate();
    }

    // endregion

    // region Public API

    /**
     * Sets the target angle for the intake arm.
     *
     * @param angle The target Angle.
     * @return A command to set and maintain the requested angle.
     */
    public Command setAngle(Angle angle) {
        return intakePivot.run(angle);
    }

    /**
     * Move the intake arm to the requested angle and finish when within tolerance.
     *
     * @param angle target arm angle
     * @return a command that completes when the arm reaches the target
     */
    public Command setAngleAndStop(Angle angle) {
        return intakePivot.runTo(angle, kTolerance);
    }

    /**
     * Sets the duty cycle (percent output) for the intake arm.
     *
     * @param dutyCycle The output percentage (-1.0 to 1.0).
     * @return A command to run the intake arm at the specified duty cycle.
     */
    public Command set(double dutyCycle) {
        return intakePivot.set(dutyCycle);
    }

    /**
     * Sets a fixed voltage on the intake arm. Unlike duty-cycle control, this delivers the same
     * torque regardless of battery voltage, making behaviour consistent across matches.
     *
     * @param volts The voltage to apply (positive = pull in / retract, negative = push out / deploy).
     * @return A command to run the intake arm at the specified voltage.
     */
    public Command setVoltage(Voltage volts) {
        return intakePivot.setVoltage(volts);
    }

    // region Profiled control

    /** Returns the arm angle the profiled controller works from. */
    public Angle getAngle() {
        return intakePivotInputs.angle;
    }

    /**
     * Profiled move to {@code angle}, then hold it. When the goal is the deploy stop and the arm is
     * already within {@link Pivot#kDeployRestBand} of it, the arm rests on the stop at 0 V instead of
     * fighting it.
     *
     * @param angle target arm angle
     * @return a command that never ends on its own
     */
    public Command profiledHold(Angle angle) {
        double goal = angle.in(Rotations);
        return startRun(this::resetProfile, () -> driveProfiled(goal, 0.0))
                .finallyDo(this::stopOutput)
                .withName("IntakePivot.ProfiledHold");
    }

    /**
     * Profiled move to {@code angle}; finishes once the arm is within tolerance. A move to the deploy
     * stop finishes inside {@link Pivot#kDeployRestBand}, where the arm is left resting on the stop.
     * If the arm is blocked, the move gives up after {@link Pivot#kProfiledMoveTimeoutSeconds}
     * instead of pushing forever; check {@link #hasArrived(Angle)} afterwards.
     *
     * @param angle target arm angle
     * @return a command that ends at the target, or at 0 V when it gives up
     */
    public Command profiledMoveTo(Angle angle) {
        return profiledHold(angle)
                .until(() -> hasArrived(angle))
                .withTimeout(Pivot.kProfiledMoveTimeoutSeconds)
                .withName("IntakePivot.ProfiledMoveTo");
    }

    /** True if the arm is where {@link #profiledMoveTo(Angle)} to {@code angle} counts as done. */
    public boolean hasArrived(Angle angle) {
        return hasArrived(positionTrusted, intakePivotInputs.angle.in(Rotations), angle.in(Rotations));
    }

    /** Pure rule for {@link #hasArrived(Angle)}; an untrusted position never counts as arrived. */
    static boolean hasArrived(boolean trusted, double position, double goal) {
        return trusted
                && (isRestingOnDeployStop(position, goal)
                        || Math.abs(position - goal) <= kTolerance.in(Rotations));
    }

    /**
     * True if the goal is the deploy stop and the arm is on it. One-sided: the encoder can read a few
     * degrees past the stop, and the arm is still down.
     */
    private static boolean isRestingOnDeployStop(double position, double goal) {
        return goal <= deployedRotations() + 1e-6
                && position <= deployedRotations() + Pivot.kDeployRestBand.in(Rotations);
    }

    /**
     * Feed sweep: while {@code feeding} is true, rise slowly from the arm's current angle to stowed
     * with a small wiggle, pushing the last balls into the spindexer. Pauses when feeding pauses. If
     * the arm is blocked and stays behind the sweep, it gives up at 0 V.
     *
     * @param feeding true while balls are being fed to the shooter
     * @return a command that holds the top once the sweep finishes; ends on its own only if blocked
     */
    public Command feedSweep(BooleanSupplier feeding) {
        return startRun(
                        () -> {
                            resetProfile();
                            // Built at each start so a sweep time typed on the dashboard is used.
                            sweep =
                                    new FeedSweep(
                                            deployedRotations(),
                                            Pivot.kStowedAngle.in(Rotations),
                                            liveGains.get("SweepSeconds"),
                                            Pivot.kSweepWiggleAmplitude.in(Rotations),
                                            Pivot.kSweepWiggleHz);
                            sweep.reset(intakePivotInputs.angle.in(Rotations));
                            sweepBehind = false;
                            sweepBlocked = new Debouncer(Pivot.kSweepBlockedSeconds);
                        },
                        () -> {
                            boolean isFeeding = feeding.getAsBoolean();
                            FeedSweep.Goal goal = sweep.update(kLoopSeconds, isFeeding);
                            Logger.recordOutput("Intake/Pivot/Sweep/Feeding", isFeeding);
                            Logger.recordOutput("Intake/Pivot/Sweep/Finished", sweep.isFinished());
                            driveProfiled(goal.position(), goal.velocity());
                            sweepBehind =
                                    Math.abs(goal.position() - intakePivotInputs.angle.in(Rotations))
                                            > Pivot.kSweepBlockedError.in(Rotations);
                        })
                .until(this::sweepGaveUp)
                .finallyDo(this::stopOutput)
                .withName("IntakePivot.FeedSweep");
    }

    /** The running feed sweep; only one command can own the arm, so one is enough. */
    private FeedSweep sweep;

    private boolean sweepGaveUp() {
        boolean gaveUp = sweepBlocked.calculate(sweepBehind);
        Logger.recordOutput("Intake/Pivot/Sweep/GaveUp", gaveUp);
        if (gaveUp) {
            DriverStation.reportWarning("[Intake] Feed sweep is blocked; gave up.", false);
        }
        return gaveUp;
    }

    private static double deployedRotations() {
        return Pivot.kDeployedAngle.in(Rotations);
    }

    /** Disables closed-loop control and sets the motor to zero output, right now. */
    public void stopMotor() {
        smartMotor.stopClosedLoopController();
        smartMotor.setDutyCycle(0);
    }

    private void resetProfile() {
        smartMotor.stopClosedLoopController();
        profiled.reset(
                intakePivotInputs.angle.in(Rotations), intakePivotInputs.velocity.in(RotationsPerSecond));
        previousReferenceDeg = Double.NaN;
    }

    private void driveProfiled(double goalRotations, double goalVelocity) {
        if (!positionTrusted) {
            // No trusted position yet: no output, and restart the profile once there is one.
            stopOutput();
            resetProfile();
            return;
        }
        double position = intakePivotInputs.angle.in(Rotations);
        ProfiledMechanismController.Output out =
                profiled.calculate(
                        position,
                        intakePivotInputs.velocity.in(RotationsPerSecond),
                        goalRotations,
                        goalVelocity,
                        kLoopSeconds);

        double volts = out.volts();
        boolean resting = isRestingOnDeployStop(position, goalRotations);
        if (resting) {
            volts = 0.0;
        }
        smartMotor.setVoltage(Volts.of(volts));

        Logger.recordOutput("Intake/Pivot/Profiled/GoalDeg", out.goalPosition() * 360.0);
        Logger.recordOutput("Intake/Pivot/Profiled/ReferenceDeg", out.referencePosition() * 360.0);
        Logger.recordOutput(
                "Intake/Pivot/Profiled/ReferenceVelocityDegPerSec", out.referenceVelocity() * 360.0);
        Logger.recordOutput("Intake/Pivot/Profiled/FeedforwardVolts", out.feedforwardVolts());
        Logger.recordOutput("Intake/Pivot/Profiled/FeedbackVolts", out.feedbackVolts());
        Logger.recordOutput("Intake/Pivot/Profiled/AppliedVolts", volts);
        Logger.recordOutput("Intake/Pivot/Profiled/Resting", resting);
        Logger.recordOutput("Intake/Pivot/Profiled/AtGoal", out.atGoal());
        // Compared with last loop's plan, because the reading is from the start of this loop.
        double positionDeg = position * 360.0;
        Logger.recordOutput(
                "Intake/Pivot/Profiled/ErrorDeg",
                positionDeg - (Double.isNaN(previousReferenceDeg) ? positionDeg : previousReferenceDeg));
        previousReferenceDeg = out.referencePosition() * 360.0;
    }

    // endregion

    /** Run a YAMS SysId routine for feedforward characterization. */
    public Command sysId() {
        return intakePivot.sysId(Volts.of(7), Volts.of(2).per(Second), Seconds.of(4));
    }

    // endregion
}
