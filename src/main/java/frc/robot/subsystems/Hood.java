package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotHealth;
import frc.robot.commands.HardStopHomingCommand;

/**
 * The shooter HOOD: one Kraken/Falcon (TalonFX 52, roboRIO CAN bus) that tilts the hood.
 * Everything is in HOOD DEGREES; the motor works in motor rotations, so we convert with the gear ratio.
 *
 * 0 deg = the hood resting on its LOWER HARD STOP. + degrees = hood goes UP.
 * The TalonFX counts from 0 when the MOTOR powers on, so 0 is only right if the hood was resting on
 * its stop at power-on. homeCommand() fixes it any time (and runs automatically at every teleop start):
 * it lowers the hood slowly until it presses on the stop (current spike), then backs off slowly until
 * the spike is gone. THAT point (hood just touching the stop, not pushing) = 0 deg, and the hood stays
 * there. See HardStopHomingCommand.
 *
 * Safety:
 *   - every target is clamped to MIN_DEG..MAX_DEG in code, AND
 *   - the TalonFX itself has soft limits at MIN_DEG / MAX_DEG, so the motor refuses to drive past them
 *     even if some other code commands it, AND
 *   - Brake mode, so the hood does not fall when nothing is commanding it.
 *
 * Hardware values come from your shooter code (photon_vision_v1 Shooter.java).
 */
public class Hood extends SubsystemBase {

    /* ======================= SETTINGS ======================= */
    private static final int MOTOR_ID = 45;
    private static final CANBus CAN_BUS = CANBus.roboRIO();
    private static final double GEAR_RATIO = 60.8417;   // motor rotations per 1 hood rotation
    public static final double MIN_DEG = 5;           // never go below this
    public static final double MAX_DEG = 38.0;          // never go above this
    public static final double HOME_DEG = 5;          // stowed position
    public static final double AT_TARGET_TOL_DEG = 1.0; // "close enough" for shooting

    /*
     * Homing numbers (see HardStopHomingCommand.Config). Rotations/velocities are MOTOR units
     * (60.84 motor rotations = 360 deg of hood, so 1 motor rotation = 5.9 deg of hood).
     *   seek -0.5 V (negative = hood DOWN)   -> about 20 deg/s, gentle on the stop
     *   on the stop = > 10 A AND < 0.3 rot/s, for 0.1 s
     *   then back off at 0.3 V until the current is below 5 A -> stop there = 0 deg (hood stays there)
     *   safety: back off at most 0.6 rot (about 3.5 deg); give up after 9 rot (about 53 deg) or 5 s
     */
    private static final HardStopHomingCommand.Config HOMING = HardStopHomingCommand.Config.GENTLE
        .withSeekVolts(-0.5)
        .withStallAmps(10.0)
        .withStallVelocity(0.3)
        .withBackoffVolts(0.3)
        .withReleaseAmps(5.0)
        .withMaxBackoff(0.6)
        .withMaxTravel(9.0)
        .withTimeout(5.0);
    /* ======================================================== */

    private final TalonFX motor = new TalonFX(MOTOR_ID, CAN_BUS);
    private final MotionMagicDutyCycle positionRequest = new MotionMagicDutyCycle(0);

    private double targetDeg = HOME_DEG;

    public Hood() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();

        cfg.MotorOutput.NeutralMode          = NeutralModeValue.Brake; // hold, don't fall, when idle
        cfg.MotorOutput.Inverted             = InvertedValue.CounterClockwise_Positive;
        cfg.MotorOutput.PeakForwardDutyCycle =  0.9;
        cfg.MotorOutput.PeakReverseDutyCycle = -0.9;

        cfg.Slot0.kP = 0.8;

        cfg.MotionMagic.withMotionMagicAcceleration(300)
                       .withMotionMagicCruiseVelocity(300)
                       .withMotionMagicJerk(0);

        // Soft limits: the motor itself will not drive below MIN_DEG or above MAX_DEG
        cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable    = true;
        cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = degToMotorRot(MIN_DEG);
        cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable    = true;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = degToMotorRot(MAX_DEG);

        cfg.CurrentLimits.SupplyCurrentLimit       = 40;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        cfg.CurrentLimits.StatorCurrentLimit       = 80;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(cfg, 0.050);
        RobotHealth.addMotor("Hood", "Hood", motor);
    }

    /** Move the hood to an angle (degrees). Always clamped to MIN_DEG..MAX_DEG. */
    public void setAngle(double deg) {
        targetDeg = MathUtil.clamp(deg, MIN_DEG, MAX_DEG);
        motor.setControl(positionRequest.withPosition(degToMotorRot(targetDeg)).withSlot(0));
    }

    public void goHome() {
        setAngle(HOME_DEG);
    }

    /** Call ONLY when the hood is resting on its hard stop: "this position is 0 deg". */
    public void zeroHere() {
        motor.setPosition(0);
        targetDeg = 0;
    }

    /**
     * HOMING (robot must be ENABLED): press on the stop, back off until the current spike stops,
     * that point = 0 deg. The hood STAYS there (no move afterwards).
     * If the stop is not found it does NOT re-zero (warning on the Driver Station).
     */
    public Command homeCommand() {
        return new HardStopHomingCommand("Hood", motor, HOMING, () -> targetDeg = 0, this);
    }

    public double getAngleDeg() {
        return motor.getPosition().getValueAsDouble() * 360.0 / GEAR_RATIO;
    }

    public double getTargetDeg() {
        return targetDeg;
    }

    public boolean isAtTarget() {
        return Math.abs(targetDeg - getAngleDeg()) < AT_TARGET_TOL_DEG;
    }

    /** Keeps following a CHANGING angle every loop (used for distance-based aiming). */
    public Command trackCommand(DoubleSupplier angleDeg) {
        return run(() -> setAngle(angleDeg.getAsDouble())).withName("Hood Track");
    }

    private static double degToMotorRot(double deg) {
        return deg * GEAR_RATIO / 360.0;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Hood/AngleDeg", Math.round(getAngleDeg() * 100.0) / 100.0);
        SmartDashboard.putNumber("Hood/TargetDeg", targetDeg);
        SmartDashboard.putNumber("Hood/ErrorDeg", targetDeg - getAngleDeg());
        SmartDashboard.putBoolean("Hood/AtTarget", isAtTarget());
        SmartDashboard.putNumber("Hood/StatorAmps", motor.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Hood/MotorRotations", motor.getPosition().getValueAsDouble());
        SmartDashboard.putNumber("Hood/VelocityDegPerSec", motor.getVelocity().getValueAsDouble() * 360.0 / GEAR_RATIO);
        SmartDashboard.putNumber("Hood/DutyCycle", motor.getDutyCycle().getValueAsDouble());
        SmartDashboard.putBoolean("Hood/AtLowerSoftLimit", motor.getFault_ReverseSoftLimit().getValue());
    }
}
