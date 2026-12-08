package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotHealth;

/**
 * The FLYWHEEL: 4 TalonFX on the roboRIO CAN bus.
 *   54 = right-up (LEADER), 53 = right-down, 55 = left-up, 56 = left-down (followers).
 * The hood is its own subsystem (Hood.java) so it can move while the flywheel spins.
 *
 * Hardware values come from your shooter code (photon_vision_v1 Shooter.java).
 */
public class Shooter extends SubsystemBase {

    private final TalonFX rightUp   = new TalonFX(49, CANBus.roboRIO()); // leader
    private final TalonFX rightDown = new TalonFX(48, CANBus.roboRIO());
    private final TalonFX leftUp    = new TalonFX(50, CANBus.roboRIO());
    private final TalonFX leftDown  = new TalonFX(51, CANBus.roboRIO());

    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0).withEnableFOC(true);

    private double targetRPM = 0.0;

    public Shooter() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();

        cfg.MotorOutput.NeutralMode          = NeutralModeValue.Coast;
        cfg.MotorOutput.Inverted             = InvertedValue.Clockwise_Positive;
        cfg.MotorOutput.PeakForwardDutyCycle =  0.8;
        cfg.MotorOutput.PeakReverseDutyCycle = -0.8;

        cfg.Slot0.kP = 0.4;
        cfg.Slot0.kV = 0.1;
        cfg.Slot0.kS = 0.25;
        cfg.Slot0.kA = 0.09;

        cfg.CurrentLimits.StatorCurrentLimit       = 80;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit       = 40;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;

        rightUp.getConfigurator().apply(cfg, 0.050);
        rightDown.getConfigurator().apply(cfg, 0.050);
        leftUp.getConfigurator().apply(cfg, 0.050);
        leftDown.getConfigurator().apply(cfg, 0.050);

        // Followers copy the leader. Left side spins the opposite way (Opposed).
        leftUp.setControl(new Follower(rightUp.getDeviceID(), MotorAlignmentValue.Opposed));
        leftDown.setControl(new Follower(rightUp.getDeviceID(), MotorAlignmentValue.Opposed));
        rightDown.setControl(new Follower(rightUp.getDeviceID(), MotorAlignmentValue.Aligned));

        RobotHealth.addMotor("Shooter", "Shooter RU", rightUp);
        RobotHealth.addMotor("Shooter", "Shooter RD", rightDown);
        RobotHealth.addMotor("Shooter", "Shooter LU", leftUp);
        RobotHealth.addMotor("Shooter", "Shooter LD", leftDown);
    }

    public void setRPM(double rpm) {
        targetRPM = rpm;
        rightUp.setControl(velocityRequest.withVelocity(rpm / 60.0)); // RPM -> rotations per second
    }

    public void stop() {
        targetRPM = 0.0;
        rightUp.setVoltage(0);
    }

    public double getRPM() {
        return rightUp.getVelocity().getValueAsDouble() * 60.0;
    }

    public boolean isAtSpeed(double toleranceRPM) {
        return targetRPM > 0 && Math.abs(targetRPM - getRPM()) < toleranceRPM;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Shooter/RPM", getRPM());
        SmartDashboard.putNumber("Shooter/TargetRPM", targetRPM);
        SmartDashboard.putBoolean("Shooter/AtSpeed", isAtSpeed(100));
        SmartDashboard.putNumber("Shooter/StatorAmps", rightUp.getStatorCurrent().getValueAsDouble());
    }
}
