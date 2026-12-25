package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kA;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kA_sim;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTCommonRatio;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTDriveGearTeeth;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTEncoder1Inverted;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTEncoder1Offset;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTEncoder1PinionTeeth;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTEncoder2Inverted;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTEncoder2Offset;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTEncoder2PinionTeeth;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTMatchTolerance;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTMechanismMax;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kCRTMechanismMin;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kD;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kD_sim;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kGearing;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kHardLimitMax;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kHardLimitMin;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kI;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kI_sim;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kMOI;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kMaxAccel;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kMaxVelocity;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kMotorInverted;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kP;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kP_sim;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kS;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kS_sim;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kSoftLimitMax;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kSoftLimitMin;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kStartingPosition;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kStatorCurrentLimit;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kUseCRT;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kV;
import static frc.robot.subsystems.shooter.ShooterConstants.TurretConstants.kV_sim;

import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.constants.Constants;
import frc.robot.constants.RobotMap;
import frc.robot.subsystems.shooter.ShooterConstants.TurretConstants;
import frc.robot.util.control.GoalVelocityEstimator;
import frc.robot.util.control.LiveGains;
import frc.robot.util.control.MotionFit;
import frc.robot.util.control.MoveScore;
import frc.robot.util.control.ProfiledMechanismController;
import frc.robot.util.control.TurretTuningTest;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import yams.mechanisms.config.PivotConfig;
import yams.mechanisms.positional.Pivot;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.local.SparkWrapper;
import yams.units.EasyCRT;
import yams.units.EasyCRT.CRTStatus;
import yams.units.EasyCRTConfig;

/**
 * AdvantageKit-ready Turret Subsystem for MRT 3216.
 *
 * <p>This subsystem manages a single-NEO turret pivot using the YAMS library and RevLib. It
 * utilizes an IO-layer abstraction for full log replay capabilities, ensuring that hardware states
 * (Inputs) are separated from software commands (Outputs).
 *
 * <h3>Wrap-around behavior</h3>
 *
 * The turret's travel range is defined by {@code kSoftLimitMin} / {@code kSoftLimitMax} (currently
 * ±180°, 360° total — hard limits are ±190°). When the shot solver or stick input requests an
 * angle, {@link #wrapAngle(Angle)} selects the ±360° equivalent <em>closest to the turret's current
 * position</em> and clamps to the soft limits. This prevents unnecessary full-rotation swings when
 * {@code atan2} wraps at ±180°.
 *
 * <p>The algorithm naturally handles both symmetric limits (±180°) and asymmetric limits (e.g.,
 * −60° / +320° if the turret's encoder zero isn't straight-forward). Only the soft-limit constants
 * need to change.
 *
 * <p><b>Note:</b> YAMS {@code PivotConfig.withWrapping()} cannot be used here because it calls
 * {@code SmartMotorControllerConfig.withContinuousWrapping()}, which is incompatible with soft
 * limits. Continuous wrapping is designed for infinite-rotation mechanisms (swerve azimuth), not
 * limited-travel turrets. The wrap logic is implemented manually in {@link #wrapAngle(Angle)}.
 */
public class TurretSubsystem extends SubsystemBase {
    private static final String kTurretMotorTelemetry = "TurretMotor";
    private static final String kTurretMechTelemetry = "TurretMech";

    // region Inputs & telemetry

    /**
     * Inputs for AdvantageKit recording for the turret pivot. Public fields are populated from the
     * mechanism each loop and included in logs for replay and analysis.
     */
    @AutoLog
    public static class TurretInputs {
        /** Current turret angle (degrees). */
        public Angle angle = Degrees.of(0);

        /** Target setpoint angle (degrees) if any. */
        public Angle setpoint = Degrees.of(0);

        /** Applied voltage across the motor. */
        public Voltage volts = Volts.of(0);

        /** Measured motor current draw. */
        public Current current = Amps.of(0);

        /** Turret angular velocity (from the NEO encoder). */
        public AngularVelocity velocity = DegreesPerSecond.of(0);
    }

    private final TurretInputsAutoLogged turretInputs = new TurretInputsAutoLogged();

    // endregion

    // region Hardware

    private final SparkMax pivotMotor =
            new SparkMax(RobotMap.Shooter.Turret.kMotorId, SparkMax.MotorType.kBrushless);

    /**
     * PWM absolute encoder on the RoboRIO DIO channel, kept as a persistent field so raw readings can
     * be logged continuously (not just at boot). This enables live monitoring when manually rotating
     * the turret back to zero.
     */
    private final DutyCycleEncoder pwmEncoder =
            new DutyCycleEncoder(RobotMap.Shooter.Turret.kAbsoluteEncoderPwmChannel);

    // endregion

    // region Controller & mechanism

    private final SmartMotorControllerConfig motorConfig;

    /** The SmartMotorController abstraction that allows for hardware/sim parity. */
    private final SmartMotorController smartMotor;

    private final Pivot turret;

    /** roboRIO profile + feedforward used when {@link TurretConstants#kUseProfiledControl} is on. */
    private final ProfiledMechanismController profiled =
            new ProfiledMechanismController(
                    new ProfiledMechanismController.Gains(
                            TurretConstants.kProfiledS,
                            TurretConstants.kProfiledV,
                            TurretConstants.kProfiledA,
                            0.0,
                            TurretConstants.kProfiledP,
                            TurretConstants.kProfiledD),
                    new ProfiledMechanismController.Limits(
                            TurretConstants.kProfiledMaxVelocity.in(RotationsPerSecond),
                            TurretConstants.kProfiledMaxAccel.in(RotationsPerSecondPerSecond),
                            TurretConstants.kProfiledMaxVolts,
                            kSoftLimitMin.in(Rotations),
                            kSoftLimitMax.in(Rotations),
                            Degrees.of(1).in(Rotations),
                            TurretConstants.kProfiledStaticDeadband.in(Rotations),
                            Degrees.of(30).in(Rotations),
                            0.0));

    /** The profiled controller's gains, typed on the dashboard in tuning mode. */
    private final LiveGains liveGains =
            new LiveGains("Turret", Constants.tuningMode)
                    .add("kS", TurretConstants.kProfiledS, 0.0, 1.5)
                    .add("kV", TurretConstants.kProfiledV, 0.5, 8.0)
                    .add("kA", TurretConstants.kProfiledA, 0.0, 0.5)
                    .add("kP", TurretConstants.kProfiledP, 0.0, 150.0)
                    .add("kD", TurretConstants.kProfiledD, 0.0, 5.0)
                    .add(
                            "MaxSpeed",
                            TurretConstants.kProfiledMaxVelocity.in(DegreesPerSecond),
                            10.0,
                            TurretConstants.kProfiledMaxVelocity.in(DegreesPerSecond))
                    .add(
                            "MaxAccel",
                            TurretConstants.kProfiledMaxAccel.in(DegreesPerSecondPerSecond),
                            50.0,
                            TurretConstants.kProfiledMaxAccel.in(DegreesPerSecondPerSecond));

    private final TurretTuningTest tuningTest =
            new TurretTuningTest(
                    new TurretTuningTest.Config(
                            kSoftLimitMin.in(Degrees),
                            kSoftLimitMax.in(Degrees),
                            TurretConstants.kTestVolts,
                            kLoopSeconds,
                            TurretConstants.kProfiledV,
                            TurretConstants.kProfiledA));

    private double testAcceleration = 0.0;
    private double testKS = 0.0;
    private boolean testWasMoving = false;
    private String testGainsText = "";
    private String lastMovesText = "Not run yet";

    private final GoalVelocityEstimator goalVelocity =
            new GoalVelocityEstimator(
                    TurretConstants.kTrackingMaxStep.in(Rotations),
                    TurretConstants.kProfiledMaxVelocity.in(RotationsPerSecond),
                    0.5);

    private static final double kLoopSeconds = 0.02;

    /**
     * True when the boot position is known: the CRT solve succeeded, or CRT is off and the turret is
     * trusted to start at {@code kStartingPosition}. Profiled output is 0 V otherwise.
     */
    private boolean positionTrusted = false;

    /** Last loop's profile position, for logging how far the turret is from its plan. */
    private double previousReferenceDeg = Double.NaN;

    /** Goal of the running profiled command, for {@link #getTarget()} and logging. */
    private Angle profiledGoal = null;

    // endregion

    // region Constructor

    /** CRT status string logged once at boot, then every loop in telemetry. */
    private CRTStatus crtStatus = CRTStatus.NOT_ATTEMPTED;

    private double crtResolvedDeg = Double.NaN;
    private double crtErrorRot = Double.NaN;
    private int crtIterations = 0;

    /** Initializes the subsystem, sets signal update frequencies, and optimizes CAN utilization. */
    public TurretSubsystem() {
        // Initialize motor controller config in constructor to avoid object-escape
        motorConfig =
                new SmartMotorControllerConfig(this)
                        .withControlMode(ControlMode.CLOSED_LOOP)
                        .withClosedLoopController(kP, kI, kD)
                        .withSimClosedLoopController(kP_sim, kI_sim, kD_sim, kMaxVelocity, kMaxAccel)
                        .withFeedforward(new SimpleMotorFeedforward(kS, kV, kA))
                        .withSimFeedforward(new SimpleMotorFeedforward(kS_sim, kV_sim, kA_sim))
                        .withTelemetry(kTurretMotorTelemetry, Constants.telemetryVerbosity())
                        .withGearing(kGearing)
                        .withMotorInverted(kMotorInverted)
                        .withIdleMode(MotorMode.BRAKE)
                        .withVoltageCompensation(Volts.of(12))
                        .withStatorCurrentLimit(kStatorCurrentLimit);

        smartMotor = new SparkWrapper(pivotMotor, DCMotor.getNEO(1), motorConfig);

        // ── EasyCRT absolute-position bootstrapping ──
        // When enabled, uses two absolute encoders with different gear ratios on the 90T ring
        // gear to resolve the turret's true position via the Chinese Remainder Theorem at boot.
        // Encoder 1: REV Through Bore on SparkMax abs-encoder port (13T pinion).
        // Encoder 2: PWM absolute encoder on RoboRIO DIO (10T pinion).
        // Falls back to kStartingPosition if CRT is disabled or the solve fails.
        Angle startingPosition = kStartingPosition;
        positionTrusted =
                TurretPositionTrust.trustStartingPosition(kUseCRT, false, RobotBase.isSimulation());

        if (kUseCRT) {
            Optional<Angle> crtResult = attemptCRTSolve();
            positionTrusted =
                    TurretPositionTrust.trustStartingPosition(
                            true, crtResult.isPresent(), RobotBase.isSimulation());
            if (crtResult.isPresent()) {
                startingPosition = crtResult.get();
            } else if (!RobotBase.isSimulation()) {
                DriverStation.reportWarning(
                        "[Turret CRT] Solve failed (status="
                                + crtStatus
                                + "). Falling back to kStartingPosition="
                                + kStartingPosition,
                        false);
            }
        } else {
            crtStatus = CRTStatus.NOT_ATTEMPTED;
            crtResolvedDeg = Double.NaN;
            crtErrorRot = Double.NaN;
            crtIterations = 0;
        }

        PivotConfig turretConfig =
                new PivotConfig(smartMotor)
                        .withStartingPosition(startingPosition)
                        .withTelemetry(kTurretMechTelemetry, Constants.telemetryVerbosity())
                        .withMOI(kMOI)
                        .withHardLimit(kHardLimitMin, kHardLimitMax)
                        .withSoftLimits(kSoftLimitMin, kSoftLimitMax);

        turret = new Pivot(turretConfig);

        // Log CRT results at boot for easy inspection.
        Logger.recordOutput("Shooter/Turret/CRT/Status", crtStatus.name());
        Logger.recordOutput("Shooter/Turret/CRT/ResolvedDeg", crtResolvedDeg);
        Logger.recordOutput("Shooter/Turret/CRT/ErrorRot", crtErrorRot);
        Logger.recordOutput("Shooter/Turret/CRT/Iterations", crtIterations);
        Logger.recordOutput("Shooter/Turret/CRT/Enabled", kUseCRT);

        Logger.recordOutput("Shooter/Turret/Profiled/Enabled", TurretConstants.kUseProfiledControl);
        Logger.recordOutput("Shooter/Turret/Profiled/PositionTrusted", positionTrusted);
        // So the dashboard graphs have a line before the first move.
        Logger.recordOutput("Shooter/Turret/Profiled/ErrorDeg", 0.0);
        Logger.recordOutput("Shooter/Turret/Profiled/AppliedVolts", 0.0);
        Logger.recordOutput("Shooter/Turret/Test/PreviousMoves", "Not run yet");
        liveGains.log();
        logTest();
    }

    /**
     * Maximum number of CRT solve attempts before giving up.
     *
     * <p>PWM duty-cycle encoders need a few signal cycles (~2–5 ms each at 1 kHz) before the RoboRIO
     * reports a valid reading. Retrying with short delays gives the hardware time to stabilize
     * without blocking the constructor for an excessive amount of time.
     */
    private static final int kCRTMaxAttempts = 5;

    /**
     * Milliseconds to wait between CRT solve attempts.
     *
     * <p>A typical PWM absolute encoder outputs at 1 kHz (1 ms period). Waiting 10 ms between retries
     * guarantees several full PWM cycles have been captured by the DIO hardware.
     */
    private static final long kCRTRetryDelayMs = 10;

    /**
     * Milliseconds to wait after creating the {@link DutyCycleEncoder} before the first read.
     *
     * <p>The RoboRIO's DIO duty-cycle measurement needs at least one full PWM period to latch a valid
     * reading. Reading immediately after construction almost always returns 0.0, which causes the
     * solver to fail. 100 ms is conservative and negligible at boot.
     */
    private static final long kCRTInitialSettleMs = 100;

    /**
     * Attempts to resolve the turret's absolute position using EasyCRT.
     *
     * <p>Reads two absolute encoders that mesh with the 90T turret ring gear through different pinion
     * sizes:
     *
     * <ul>
     *   <li><b>Encoder 1 (13T pinion):</b> REV Through Bore plugged into the SparkMax's
     *       absolute-encoder port. Read via {@code pivotMotor.getAbsoluteEncoder().getPosition()}
     *       (returns 0–1 rotations).
     *   <li><b>Encoder 2 (10T pinion):</b> Absolute encoder wired to a RoboRIO DIO channel as a PWM
     *       duty-cycle signal. Read via {@code turretPwmEncoder.get()} (returns 0–1 rotations).
     * </ul>
     *
     * <p>A newly-created {@link DutyCycleEncoder} may not have a valid reading immediately — the
     * RoboRIO's DIO needs at least one full PWM cycle to latch. This method waits {@value
     * #kCRTInitialSettleMs} ms after construction, then retries up to {@value #kCRTMaxAttempts} times
     * with {@value #kCRTRetryDelayMs} ms delays if the solver returns {@code NO_SOLUTION}.
     *
     * <p>Stores diagnostic fields ({@link #crtStatus}, {@link #crtErrorRot}, {@link #crtIterations})
     * for telemetry regardless of outcome.
     *
     * @return the resolved mechanism angle, or empty if all attempts fail.
     */
    private Optional<Angle> attemptCRTSolve() {
        // Encoder 1: SparkMax absolute encoder (10T pinion on 90T ring gear)
        Supplier<Angle> enc1Supplier =
                () -> Rotations.of(pivotMotor.getAbsoluteEncoder().getPosition());

        // Encoder 2: RoboRIO PWM DutyCycleEncoder (13T pinion on 90T ring gear).
        // Uses the persistent field `pwmEncoder` so it remains available for continuous telemetry.

        // Wait for the PWM encoder to latch valid data before reading.
        try {
            Thread.sleep(kCRTInitialSettleMs);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }

        Supplier<Angle> enc2Supplier = () -> Rotations.of(pwmEncoder.get());

        // Build EasyCRT config
        EasyCRTConfig config =
                new EasyCRTConfig(enc1Supplier, enc2Supplier)
                        .withCommonDriveGear(
                                kCRTCommonRatio,
                                kCRTDriveGearTeeth,
                                kCRTEncoder1PinionTeeth,
                                kCRTEncoder2PinionTeeth)
                        .withMechanismRange(kCRTMechanismMin, kCRTMechanismMax)
                        .withAbsoluteEncoderOffsets(kCRTEncoder1Offset, kCRTEncoder2Offset)
                        .withAbsoluteEncoderInversions(kCRTEncoder1Inverted, kCRTEncoder2Inverted)
                        .withMatchTolerance(kCRTMatchTolerance);

        EasyCRT solver = new EasyCRT(config);

        // Retry loop — each attempt re-reads both encoders via the suppliers.
        for (int attempt = 1; attempt <= kCRTMaxAttempts; attempt++) {
            // Log raw encoder readings (before offset/wrap) for offset calibration.
            double rawEnc1 = pivotMotor.getAbsoluteEncoder().getPosition();
            double rawEnc2 = pwmEncoder.get();
            Logger.recordOutput("Shooter/Turret/CRT/RawEncoder1Rot", rawEnc1);
            Logger.recordOutput("Shooter/Turret/CRT/RawEncoder2Rot", rawEnc2);

            Optional<Angle> result = solver.getAngleOptional();

            // Capture diagnostics (overwritten each attempt; final state is what we log).
            crtStatus = solver.getLastStatus();
            crtErrorRot = solver.getLastErrorRotations();
            crtIterations = solver.getLastIterations();
            crtResolvedDeg = result.map(a -> a.in(Degrees)).orElse(Double.NaN);

            if (result.isPresent()) {
                Logger.recordOutput("Shooter/Turret/CRT/AttemptsUsed", attempt);
                return result;
            }

            // Only retry on NO_SOLUTION (encoder may not be ready yet).
            // AMBIGUOUS and INVALID_CONFIG won't improve with more reads.
            if (crtStatus != CRTStatus.NO_SOLUTION) {
                break;
            }

            // Wait for more PWM cycles before retrying.
            if (attempt < kCRTMaxAttempts) {
                try {
                    Thread.sleep(kCRTRetryDelayMs);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        }

        Logger.recordOutput("Shooter/Turret/CRT/AttemptsUsed", kCRTMaxAttempts);
        return Optional.empty();
    }

    // endregion

    // region Lifecycle

    /**
     * Updates the AdvantageKit "inputs" by refreshing hardware signals. Synchronizes signals to
     * ensure telemetry is time-aligned.
     */
    private void updateInputs() {
        turretInputs.angle = turret.getAngle();
        Logger.recordOutput("Shooter/Turret/PositionDegrees", turretInputs.angle.in(Degrees));
        turretInputs.volts = smartMotor.getVoltage();
        turretInputs.current = smartMotor.getStatorCurrent();
        turretInputs.velocity = smartMotor.getMechanismVelocity();
        turretInputs.setpoint =
                profiledGoal != null
                        ? profiledGoal
                        : smartMotor.getMechanismPositionSetpoint().orElse(Degrees.of(0));
        Logger.recordOutput(
                "Mechanisms/TurretIsMoving",
                Math.abs(turretInputs.setpoint.in(Degrees) - turretInputs.angle.in(Degrees)) > 1.0);

        Robot.batteryLogger.reportCurrentUsage("Turret", turretInputs.current.in(Amps));
    }

    @Override
    public void periodic() {
        updateInputs();
        Logger.processInputs("Shooter/Turret", turretInputs);
        turret.updateTelemetry();
        // Gains are held still while the test runs, so its score belongs to one set of numbers.
        if (Constants.tuningMode && !tuningTest.isRunning()) {
            if (liveGains.update()) {
                applyLiveGains();
            }
            liveGains.log();
        }
    }

    private void applyLiveGains() {
        profiled.setGains(
                new ProfiledMechanismController.Gains(
                        liveGains.get("kS"),
                        liveGains.get("kV"),
                        liveGains.get("kA"),
                        0.0,
                        liveGains.get("kP"),
                        liveGains.get("kD")));
        profiled.setProfileLimits(liveGains.get("MaxSpeed") / 360.0, liveGains.get("MaxAccel") / 360.0);
    }

    /** Advance the turret simulation model by one simulation tick. */
    @Override
    public void simulationPeriodic() {
        turret.simIterate();
    }

    // endregion

    // region Wrap-around logic

    /**
     * Wraps a requested turret angle into the soft-limit range [{@code kSoftLimitMin}, {@code
     * kSoftLimitMax}], choosing the representation closest to the turret's <em>current</em> encoder
     * position to avoid unnecessary full-rotation swings.
     *
     * <h4>Why position-aware?</h4>
     *
     * The shot solver ({@link frc.robot.util.shooter.HybridTurretUtil}) computes a robot-relative
     * azimuth via {@code atan2}, which returns values in (−180°, 180°]. Anubis's turret only reaches
     * −90° to +155° (soft limits), so part of that range is unreachable: the drivetrain heading
     * assist keeps the target inside the window, and this method clamps to the nearest limit
     * otherwise. Choosing the candidate nearest the current position matters when a target crosses
     * ±180°: +170° and −190° are the same direction, and only one may be reachable.
     *
     * <h4>Algorithm</h4>
     *
     * <ol>
     *   <li>Normalize the requested angle into (−360°, 360°) via modulo.
     *   <li>Generate three candidates: {@code normalized}, {@code normalized + 360°}, {@code
     *       normalized − 360°}.
     *   <li>Select the candidate closest to the current turret position.
     *   <li>Clamp to [{@code kSoftLimitMin}, {@code kSoftLimitMax}].
     * </ol>
     *
     * <p>The final clamp handles boundary cases gracefully — if all candidates fall outside the soft
     * limits, the turret drives as close as it can.
     *
     * @param requested the raw target angle (any range, typically from the shot solver or stick
     *     input).
     * @return the wrapped Angle, guaranteed within [{@code kSoftLimitMin}, {@code kSoftLimitMax}].
     */
    public Angle wrapAngle(Angle requested) {
        double minDeg = kSoftLimitMin.in(Degrees);
        double maxDeg = kSoftLimitMax.in(Degrees);
        double currentDeg = getPosition().in(Degrees);

        // Normalize into (-360, 360)
        double deg = requested.in(Degrees) % 360.0;

        // Generate three candidates and pick the one nearest the current position
        double[] candidates = {deg, deg + 360.0, deg - 360.0};
        double best = candidates[0];
        double bestDist = Math.abs(candidates[0] - currentDeg);
        for (int i = 1; i < candidates.length; i++) {
            double dist = Math.abs(candidates[i] - currentDeg);
            if (dist < bestDist) {
                best = candidates[i];
                bestDist = dist;
            }
        }

        // If the nearest candidate is outside soft limits, try the other candidates
        // that ARE within limits. This handles the boundary case: when the target
        // is outside the soft-limit range, the nearest candidate gets clamped at the limit,
        // but the opposite-side candidate (360° away) may be reachable.
        if (best < minDeg || best > maxDeg) {
            double fallback = best;
            double fallbackDist = Double.MAX_VALUE;
            for (double c : candidates) {
                if (c >= minDeg && c <= maxDeg) {
                    double dist = Math.abs(c - currentDeg);
                    if (dist < fallbackDist) {
                        fallback = c;
                        fallbackDist = dist;
                    }
                }
            }
            // If we found a valid in-range candidate, use it; otherwise clamp
            if (fallback != best) {
                return Degrees.of(fallback);
            }
        }

        // Clamp to soft limits
        return Degrees.of(Math.max(minDeg, Math.min(maxDeg, best)));
    }

    // endregion

    // region Public API

    /**
     * Gets the current angle of the turret.
     *
     * @return The current Angle measured by the encoder.
     */
    public Angle getPosition() {
        return turretInputs.angle;
    }

    /**
     * Returns the current commanded target for the turret.
     *
     * <p>Reads the mechanism's stored setpoint (if present) and falls back to the measured position
     * when no setpoint is available.
     */
    public Angle getTarget() {
        if (profiledGoal != null) {
            return profiledGoal;
        }
        return smartMotor.getMechanismPositionSetpoint().orElse(getPosition());
    }

    /**
     * Sets the duty cycle (percent output) for the turret.
     *
     * @param dutyCycle The output percentage (-1.0 to 1.0).
     * @return A command to run the turret at the specified duty cycle.
     */
    public Command setDutyCycle(double dutyCycle) {
        // Allow open-loop duty outputs; mechanism-level hard/soft limits are applied
        // via PivotConfig
        return turret.set(dutyCycle);
    }

    /**
     * Sets the target angle using a dynamic supplier (e.g., from a Vision subsystem). The supplied
     * angle is passed through {@link #wrapAngle(Angle)} every loop so the turret will automatically
     * jump to the opposite side of its travel when the target crosses the rear dead-zone.
     *
     * @param angle A supplier providing the target Angle.
     * @return A command to track the supplier's angle with wrap-around.
     */
    public Command setAngle(Supplier<Angle> angle) {
        if (TurretConstants.kUseProfiledControl) {
            return profiledTrack(angle);
        }
        return turret.setAngle(() -> wrapAngle(angle.get()));
    }

    /**
     * Sets the target angle for the turret. The angle is passed through {@link #wrapAngle(Angle)} so
     * out-of-range requests are mapped to the reachable side of the turret's travel.
     *
     * @param angle The target Angle.
     * @return A command to set and maintain the requested angle.
     */
    public Command setAngle(Angle angle) {
        if (TurretConstants.kUseProfiledControl) {
            return profiledTrack(() -> angle);
        }
        return turret.setAngle(wrapAngle(angle));
    }

    /**
     * Profiled tracking: each loop the requested angle goes through {@link #wrapAngle(Angle)}, its
     * rate of change is estimated (so a moving target is led, not chased), and the profiled
     * controller turns it into a voltage. Sets 0 V when the command ends or is interrupted, and
     * outputs nothing at all if the boot position is not trusted.
     *
     * @param angle supplier of the requested turret angle
     * @return a command that never ends on its own
     */
    public Command profiledTrack(Supplier<Angle> angle) {
        return startRun(
                        () -> {
                            smartMotor.stopClosedLoopController();
                            goalVelocity.reset();
                            resetProfile();
                        },
                        () -> driveProfiled(wrapAngle(angle.get())))
                .finallyDo(
                        () -> {
                            applyVolts(0);
                            profiledGoal = null;
                        })
                .withName("Turret.ProfiledTrack");
    }

    private void resetProfile() {
        profiled.reset(turretInputs.angle.in(Rotations), turretInputs.velocity.in(RotationsPerSecond));
        previousReferenceDeg = Double.NaN;
    }

    private void applyVolts(double volts) {
        smartMotor.setVoltage(Volts.of(volts));
        Logger.recordOutput("Shooter/Turret/Profiled/AppliedVolts", volts);
    }

    private void driveProfiled(Angle wrappedGoal) {
        profiledGoal = wrappedGoal;
        if (!positionTrusted) {
            applyVolts(0);
            Logger.recordOutput("Shooter/Turret/Profiled/PositionTrusted", false);
            return;
        }
        double goal = wrappedGoal.in(Rotations);
        double goalRate = goalVelocity.update(goal, kLoopSeconds);
        ProfiledMechanismController.Output out =
                profiled.calculate(
                        turretInputs.angle.in(Rotations),
                        turretInputs.velocity.in(RotationsPerSecond),
                        goal,
                        goalRate,
                        kLoopSeconds);
        applyVolts(out.volts());

        Logger.recordOutput("Shooter/Turret/Profiled/PositionTrusted", true);
        Logger.recordOutput("Shooter/Turret/Profiled/GoalDeg", out.goalPosition() * 360.0);
        Logger.recordOutput("Shooter/Turret/Profiled/GoalVelocityDegPerSec", goalRate * 360.0);
        Logger.recordOutput("Shooter/Turret/Profiled/ReferenceDeg", out.referencePosition() * 360.0);
        Logger.recordOutput(
                "Shooter/Turret/Profiled/ReferenceVelocityDegPerSec", out.referenceVelocity() * 360.0);
        Logger.recordOutput("Shooter/Turret/Profiled/FeedforwardVolts", out.feedforwardVolts());
        Logger.recordOutput("Shooter/Turret/Profiled/FeedbackVolts", out.feedbackVolts());
        Logger.recordOutput("Shooter/Turret/Profiled/AtGoal", out.atGoal());
        // Compared with last loop's plan, because the reading is from the start of this loop.
        Logger.recordOutput(
                "Shooter/Turret/Profiled/ErrorDeg",
                turretInputs.angle.in(Degrees)
                        - (Double.isNaN(previousReferenceDeg)
                                ? turretInputs.angle.in(Degrees)
                                : previousReferenceDeg));
        previousReferenceDeg = out.referencePosition() * 360.0;
    }

    // endregion

    // region Tuning test

    /**
     * Tuning test for the profiled controller: measure friction and motor gains, then run four set
     * moves and score them. Bind it to a held button, with {@link #stayStopped()} on release: letting
     * go, or disabling the robot, sets 0 V. After the last move, or after the test stopped itself, it
     * keeps 0 V while the button is still held, so the turret never starts back to its stow angle. It
     * works with {@link TurretConstants#kUseProfiledControl} off and never changes a gain. See
     * docs/TurretProfiling.md.
     *
     * <p>Voltage is limited to {@link TurretConstants#kTestVolts} while measuring and to the profiled
     * controller's cap during the moves. Measuring stays inside the soft limits, and the test stops
     * itself if the turret does not do what it was told.
     *
     * @param mode which parts to run, read when the button is pressed
     * @return a command that runs until it is interrupted
     */
    public Command tuningTest(Supplier<TurretTuningTest.Mode> mode) {
        return startRun(() -> startTest(mode.get()), this::runTest)
                .finallyDo(this::endTest)
                .withName("Turret.TuningTest");
    }

    /**
     * Keep the turret motor at 0 V until another turret command or a disable, instead of letting the
     * default command drive it back to the stow angle.
     */
    public Command stayStopped() {
        return startRun(smartMotor::stopClosedLoopController, () -> applyVolts(0))
                .withName("Turret.StayStopped");
    }

    private void startTest(TurretTuningTest.Mode mode) {
        smartMotor.stopClosedLoopController();
        applyVolts(0);
        testWasMoving = false;
        // The set moves must be possible at the voltage cap, or they would score the cap and not the
        // gains: plan them at 70% of the speed the cap can hold.
        double spareVolts = profiled.getMaxVolts() - liveGains.get("kS");
        double speed =
                Math.min(
                        liveGains.get("MaxSpeed"),
                        Math.max(10.0, 0.7 * spareVolts / liveGains.get("kV") * 360.0));
        double acceleration = Math.min(liveGains.get("MaxAccel"), speed / 0.1);
        profiled.setProfileLimits(speed / 360.0, acceleration / 360.0);
        if (mode != TurretTuningTest.Mode.MEASURE) {
            // Only for a run that scores moves: a measure-only run keeps the last score on the
            // dashboard, and that score belongs to the gains it was made with.
            testAcceleration = acceleration;
            testKS = liveGains.get("kS");
            testGainsText =
                    String.format("kP %s, kS %s, accel %.0f", show("kP"), show("kS"), acceleration);
            Logger.recordOutput("Shooter/Turret/Test/PreviousMoves", lastMovesText);
        }
        tuningTest.start(mode, speed, acceleration);
        if (!positionTrusted) {
            tuningTest.fail("turret position not known, check the two turret encoders");
            finishTest();
            return;
        }
        logTest();
    }

    private void runTest() {
        if (!tuningTest.isRunning()) {
            applyVolts(0);
            return;
        }
        TurretTuningTest.Action action = tuningTest.update(turretInputs.angle.in(Degrees));
        boolean moving = action.kind() == TurretTuningTest.Kind.GOAL;
        if (moving) {
            if (!testWasMoving) {
                goalVelocity.reset();
                resetProfile();
            }
            driveProfiled(Degrees.of(action.value()));
        } else {
            profiledGoal = null;
            applyVolts(action.value()); // 0 V for STOP
        }
        testWasMoving = moving;
        if (tuningTest.isRunning()) {
            logTest();
        } else {
            finishTest();
        }
    }

    /** The command ended: stop the motor, and stop the test if it was still going. */
    private void endTest() {
        applyVolts(0);
        if (tuningTest.isRunning()) {
            finishTest();
        }
    }

    private void finishTest() {
        profiledGoal = null;
        tuningTest.cancel();
        applyLiveGains(); // puts the profile speed back
        tuningTest
                .moves()
                .ifPresent(
                        score ->
                                lastMovesText =
                                        String.format(
                                                "%s: %.1f° over, %.2f s to settle, %.1f° off, %.1f° shake",
                                                testGainsText,
                                                score.overshootDeg(),
                                                score.settleSeconds(),
                                                score.finalErrorDeg(),
                                                score.wobbleDeg()));
        if (tuningTest.hasFailed()) {
            DriverStation.reportWarning("[Turret test] " + tuningTest.status(), false);
        }
        logTest();
    }

    private String show(String gain) {
        return LiveGains.show(liveGains.get(gain));
    }

    /** What the Turret tab shows. Text, so an empty result reads "-" and not 0. */
    private void logTest() {
        String key = "Shooter/Turret/Test/";
        Logger.recordOutput(key + "Status", tuningTest.status());
        Logger.recordOutput(key + "Running", tuningTest.isRunning());

        MotionFit.Result measured = tuningTest.measured().orElse(null);
        boolean known = measured != null;
        Logger.recordOutput(key + "Suggested/kS", known ? LiveGains.show(measured.kS()) : "-");
        Logger.recordOutput(key + "Suggested/kV", known ? LiveGains.show(measured.kV()) : "-");
        Logger.recordOutput(key + "Suggested/kA", known ? LiveGains.show(measured.kA()) : "-");
        Logger.recordOutput(
                key + "Suggested/kP",
                known ? String.format("%.0f", measured.suggestedP(kLoopSeconds)) : "-");
        Logger.recordOutput(
                key + "Measured/Lag",
                known ? String.format("%.0f ms", measured.lagSeconds() * 1000.0) : "-");
        Logger.recordOutput(
                key + "Measured/Breakaway",
                known ? String.format("%.2f V", measured.breakawayVolts()) : "-");
        Logger.recordOutput(
                key + "Measured/FitError",
                known ? String.format("%.2f°", measured.rmsError() * 360.0) : "-");

        MoveScore.Score score = tuningTest.moves().orElse(null);
        boolean scored = score != null;
        Logger.recordOutput(
                key + "Moves/Overshoot", scored ? String.format("%.1f°", score.overshootDeg()) : "-");
        Logger.recordOutput(
                key + "Moves/Settle", scored ? String.format("%.2f s", score.settleSeconds()) : "-");
        Logger.recordOutput(
                key + "Moves/FinalError", scored ? String.format("%.1f°", score.finalErrorDeg()) : "-");
        Logger.recordOutput(
                key + "Moves/Shake", scored ? String.format("%.1f°", score.wobbleDeg()) : "-");
        Logger.recordOutput(
                key + "Moves/Advice",
                scored ? score.advice(testAcceleration, testKS, known ? measured.kS() : Double.NaN) : "-");
        Logger.recordOutput(key + "Moves/Good", scored && score.isGood());
        Logger.recordOutput(key + "LastMoves", lastMovesText);
    }

    // endregion
}
