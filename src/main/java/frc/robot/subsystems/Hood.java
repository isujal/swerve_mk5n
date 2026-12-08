package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotHealth;

/**
 * The shooter HOOD: one Kraken/Falcon (TalonFX 52, roboRIO CAN bus) that tilts the hood.
 * Everything is in HOOD DEGREES; the motor works in motor rotations, so we convert with the gear ratio.
 *
 * 0 deg = the hood resting on its LOWER HARD STOP. + degrees = hood goes UP.
 * The TalonFX counts from 0 when the MOTOR powers on, so 0 is only right if the hood was resting on
 * its stop at power-on. homeCommand() fixes it any time: it lowers the hood gently until it presses on
 * the stop (current rises), and calls that 0.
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

    /* Homing: lower the hood slowly until it presses on the hard stop */
    private static final double HOMING_VOLTS = -1.0;      // negative = hood DOWN, gentle
    private static final double HOMING_STALL_AMPS = 15.0;  // current when it is pushing on the stop
    private static final double HOMING_TIMEOUT_SEC = 3.0;  // give up (no zero) if the stop is not found
    /* ======================================================== */

    private final TalonFX motor = new TalonFX(MOTOR_ID, CAN_BUS);
    private final MotionMagicDutyCycle positionRequest = new MotionMagicDutyCycle(0);
    private final VoltageOut homingRequest = new VoltageOut(0).withIgnoreSoftwareLimits(true);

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
     * HOMING (robot must be ENABLED): lowers the hood at 1 V until it presses on the stop
     * (current above HOMING_STALL_AMPS for 0.15 s), sets that as 0 deg, then moves to HOME_DEG.
     * If the stop is not found within HOMING_TIMEOUT_SEC it does NOT re-zero and prints a warning.
     */
    public Command homeCommand() {
        Debouncer stalled = new Debouncer(0.15);
        boolean[] found = {false}; // set true the moment the stop is detected
        return startRun(
                () -> { stalled.calculate(false); found[0] = false; },
                () -> motor.setControl(homingRequest.withOutput(HOMING_VOLTS)))
            .until(() -> found[0] = stalled.calculate(
                motor.getStatorCurrent().getValueAsDouble() > HOMING_STALL_AMPS))
            .withTimeout(HOMING_TIMEOUT_SEC)
            .finallyDo(interrupted -> {
                if (found[0]) {
                    zeroHere();
                    goHome();
                } else {
                    motor.stopMotor();
                    DriverStation.reportWarning("Hood homing: hard stop NOT found, hood NOT re-zeroed", false);
                }
                SmartDashboard.putBoolean("Hood/Homed", found[0]);
            })
            .withName("Hood Homing");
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
