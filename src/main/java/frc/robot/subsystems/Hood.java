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

/**
 * The shooter HOOD: one Kraken/Falcon (TalonFX 52, roboRIO CAN bus) that tilts the hood.
 * Everything is in HOOD DEGREES; the motor works in motor rotations, so we convert with the gear ratio.
 *
 * 0 deg = where the hood sits when the robot is powered on (resting on its hard stop).
 * The TalonFX position starts at 0 at power-on. If code restarts with the hood raised, press the
 * "zero hood" button with the hood resting on its stop (see RobotContainer).
 *
 * Hardware values come from your shooter code (photon_vision_v1 Shooter.java).
 */
public class Hood extends SubsystemBase {

    /* ======================= SETTINGS ======================= */
    private static final int MOTOR_ID = 52;
    private static final CANBus CAN_BUS = CANBus.roboRIO();
    private static final double GEAR_RATIO = 60.8417;   // motor rotations per 1 hood rotation
    public static final double MIN_DEG = 2.5;           // never go below this
    public static final double MAX_DEG = 38.0;          // never go above this
    public static final double HOME_DEG = 2.5;          // stowed position
    public static final double AT_TARGET_TOL_DEG = 1.0; // "close enough" for shooting
    /* ======================================================== */

    private final TalonFX motor = new TalonFX(MOTOR_ID, CAN_BUS);
    private final MotionMagicDutyCycle positionRequest = new MotionMagicDutyCycle(0);

    private double targetDeg = HOME_DEG;

    public Hood() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();

        cfg.MotorOutput.NeutralMode          = NeutralModeValue.Coast;
        cfg.MotorOutput.Inverted             = InvertedValue.CounterClockwise_Positive;
        cfg.MotorOutput.PeakForwardDutyCycle =  0.9;
        cfg.MotorOutput.PeakReverseDutyCycle = -0.9;

        cfg.Slot0.kP = 0.8;

        cfg.MotionMagic.withMotionMagicAcceleration(300)
                       .withMotionMagicCruiseVelocity(300)
                       .withMotionMagicJerk(0);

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
        SmartDashboard.putNumber("Hood/AngleDeg", getAngleDeg());
        SmartDashboard.putNumber("Hood/TargetDeg", targetDeg);
        SmartDashboard.putNumber("Hood/ErrorDeg", targetDeg - getAngleDeg());
        SmartDashboard.putBoolean("Hood/AtTarget", isAtTarget());
        SmartDashboard.putNumber("Hood/StatorAmps", motor.getStatorCurrent().getValueAsDouble());
    }
}
