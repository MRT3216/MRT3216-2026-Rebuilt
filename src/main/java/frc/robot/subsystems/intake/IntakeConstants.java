package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;

/** Intake constants (rollers and pivot). Tuned by the team. */
public final class IntakeConstants {
    private IntakeConstants() {}

    // -------------------------------------------------------------------------
    // Rollers (velocity)
    // -------------------------------------------------------------------------

    public static final class Rollers {
        private Rollers() {}

        // Mechanical
        public static final Distance kWheelDiameter = Inches.of(1);
        public static final Mass kWheelMass = Pounds.of(0.5);
        public static final double kGearReduction = 20 / 12.0;

        // Motor wiring
        public static final boolean kMotorInverted = true;
        public static final Current kStatorCurrentLimit = Amps.of(40);

        // PID
        public static final double kP = 0.5;
        public static final double kI = 0.0;
        public static final double kD = 0.0;

        // Feedforward
        public static final double kS = 0.39;
        public static final double kV = 0.24;
        public static final double kA = 0.0;

        // Simulation overrides
        public static final double kP_sim = 0.01;
        public static final double kI_sim = 0.0;
        public static final double kD_sim = 0.0;
        public static final double kS_sim = 0.0;
        public static final double kV_sim = 0.2477;
        public static final double kA_sim = 0.0;

        /** Returns a preconfigured feedforward for the intake rollers. */
        public static SimpleMotorFeedforward motorFeedforward() {
            return new SimpleMotorFeedforward(kS, kV, kA);
        }

        /** Simulation variant of the intake rollers feedforward. */
        public static SimpleMotorFeedforward motorFeedforwardSim() {
            return new SimpleMotorFeedforward(kS_sim, kV_sim, kA_sim);
        }

        // Soft limits
        public static final AngularVelocity kSoftLimitMax = RPM.of(2500.0);
        public static final AngularVelocity kSoftLimitMin = RPM.of(0.0);

        // Targets / tunables
        public static final AngularVelocity kTargetAngularVelocity = RPM.of(2000.0);
    }

    // -------------------------------------------------------------------------
    // Pivot (positional)
    // -------------------------------------------------------------------------

    public static final class Pivot {
        private Pivot() {}

        // Mechanical
        public static final double kGearing = 30.0;
        public static final Distance kLength = Inches.of(11);
        public static final Mass kMass = Pounds.of(6.4);

        // Motor wiring
        public static final boolean kMotorInverted = true;
        public static final Current kStatorCurrentLimit = Amps.of(40);

        // Absolute encoder zero offset — raw reading when arm is at true 0°
        public static final Angle kEncoderZeroOffset = Degrees.of(305.05);

        // PID
        public static final double kP = 0.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;

        // Feedforward
        public static final double kG = 0.21;
        public static final double kS = 0.11;
        public static final double kV = 0.0;
        public static final double kA = 0.0;

        // Motion profile
        public static final AngularVelocity kMaxVelocity = DegreesPerSecond.of(90.0);
        public static final AngularAcceleration kMaxAccel = DegreesPerSecondPerSecond.of(90.0);

        // Simulation overrides
        public static final double kP_sim = 0.0;
        public static final double kI_sim = 0.0;
        public static final double kD_sim = 0.0;
        public static final double kG_sim = 0.0;
        public static final double kS_sim = 0.0;
        public static final double kV_sim = 0.0;
        public static final double kA_sim = 0.0;

        /** Returns a preconfigured ArmFeedforward for the intake pivot. */
        public static ArmFeedforward armFeedforward() {
            return new ArmFeedforward(kS, kG, kV);
        }

        /** Simulation variant of the intake pivot feedforward. */
        public static ArmFeedforward armFeedforwardSim() {
            return new ArmFeedforward(kS_sim, kG_sim, kV_sim);
        }

        // Hard limits
        public static final Angle kHardLimitMax = Degrees.of(134);
        public static final Angle kHardLimitMin = Degrees.of(-20);

        // Soft limits — lower limit is slightly below the deployed position
        // (0°) so the agitate command can oscillate the arm a few degrees
        // past the deploy hard-stop without the SparkFlex firmware clamping
        // the open-loop duty-cycle output.
        public static final Angle kSoftLimitMax = Degrees.of(130);
        public static final Angle kSoftLimitMin = Degrees.of(-15);

        // Presets / tunables
        public static final Angle kStowedAngle = Degrees.of(125);
        public static final Angle kDeployedAngle = Degrees.of(0);
        public static final Angle kTolerance = Degrees.of(1);

        // ---------------------------------------------------------------------
        // Profiled control (roboRIO profile + feedforward, see ProfiledMechanismController).
        // Everything below is in volts and arm rotations. OFF until the bench test in
        // docs/MotionProfiling.md passes; with it off the duty-cycle commands run as before.
        // ---------------------------------------------------------------------

        /** Master switch for profiled deploy, stow and feed sweep. */
        public static final boolean kUseProfiledControl = false;

        /** Raw through-bore reading (0-1 rot) at the deploy stop; same mark as kEncoderZeroOffset. */
        public static final double kAbsoluteZeroRotations = kEncoderZeroOffset.in(Rotations);

        /** Set true if the through-bore counts down as the arm rises. Check on the bench. */
        public static final boolean kAbsoluteEncoderInverted = false;

        /** Arm angle at which the arm is horizontal (for kG). Measure at the robot. */
        public static final Angle kHorizontalAngle = Degrees.of(0);

        // Gains (V, V per rot/s, V per rot/s^2, V per rot). kS and kG are last season's measured
        // values. kV is 2x NEO Vortex free speed through 30:1 (12 V / 3.77 rot/s); kA is estimated
        // from a 6.4 lb, 11 in arm. Replace all with SysId results.
        public static final double kProfiledS = 0.11;
        public static final double kProfiledG = 0.21;
        public static final double kProfiledV = 3.18;
        public static final double kProfiledA = 0.026;
        public static final double kProfiledP = 72.0; // 1 V at 5 deg of error
        public static final double kProfiledD = 0.0;

        // Profile limits for deploy and stow moves.
        public static final AngularVelocity kProfiledMaxVelocity = DegreesPerSecond.of(360.0);
        public static final AngularAcceleration kProfiledMaxAccel =
                DegreesPerSecondPerSecond.of(1440.0);

        /** Output cap. Starts at 2 V for the first bench test; raise once the motion is verified. */
        public static final double kProfiledMaxVolts = 2.0;

        /** Travel the controller allows, slightly inside the hard stops. */
        public static final Angle kProfiledMinAngle = Degrees.of(-5);

        public static final Angle kProfiledMaxAngle = Degrees.of(128);

        /** Within this far above the deploy stop, with a deploy goal, the arm rests on the stop (0 V). */
        public static final Angle kDeployRestBand = Degrees.of(3);

        /** A profiled move that has not arrived after this long is blocked: give up at 0 V. */
        public static final double kProfiledMoveTimeoutSeconds = 2.0;

        /** A feed sweep this far from its goal for this long is blocked: give up at 0 V. */
        public static final Angle kSweepBlockedError = Degrees.of(5);

        public static final double kSweepBlockedSeconds = 2.0;

        // Feed sweep: while shooting, rise from deployed to stowed over kSweepRiseSeconds of feeding,
        // with a small wiggle on top to keep balls rolling toward the spindexer.
        /** Feeding time to sweep from deployed to stowed. Guess for a full hopper; tune. */
        public static final double kSweepRiseSeconds = 4.0;

        public static final Angle kSweepWiggleAmplitude = Degrees.of(3);
        public static final double kSweepWiggleHz = 2.0;
    }
}
