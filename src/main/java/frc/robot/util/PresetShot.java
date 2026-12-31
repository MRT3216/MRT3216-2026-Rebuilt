package frc.robot.util;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import org.littletonrobotics.junction.Logger;

/**
 * The manual shot's targets: the preset selected when RB goes down, held for the whole shot so
 * D-pad presses during it move nothing. The permission switch is checked every time the flywheel
 * speed is read, so turning it off makes the speed 0, and at 0 the shot never feeds. That holds
 * even if nothing cancels the shot command.
 */
public final class PresetShot {
    private ManualShotPresets.Snapshot shot = null;

    /** Takes the selected preset for a new shot; false (and no shot) if it may not run. */
    public boolean start() {
        shot = ManualShotPresets.Snapshot.take(ManualShotPresets.selected());
        if (shot != null) {
            Logger.recordOutput("Demo/ManualShot/Preset", shot.preset().name());
        }
        return shot != null;
    }

    /** True while the shot that was started may keep running. */
    public boolean isLive() {
        return shot != null && ManualShotPresets.isCommissioned();
    }

    public Angle turretAngle() {
        return Degrees.of(shot != null ? shot.turretDeg() : 0.0);
    }

    public Angle hoodAngle() {
        return Degrees.of(shot != null ? shot.hoodDeg() : 0.0);
    }

    /** The preset's flywheel speed, or 0 while the shot may not run. */
    public AngularVelocity flywheelSpeed() {
        return RPM.of(isLive() ? shot.rpm() : 0.0);
    }
}
