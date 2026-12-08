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
 * INDEXER (TalonFX 10) moves game pieces toward the shooter.
 * FEEDER  (TalonFX 57 = leader, 51 = follower, opposed) pushes them into the flywheel.
 * All on the roboRIO CAN bus. Values from your photon_vision_v1 Indexer.java.
 */
public class Indexer extends SubsystemBase {

    private final TalonFX indexer     = new TalonFX(44, CANBus.roboRIO());
    private final TalonFX leftFeeder  = new TalonFX(47, CANBus.roboRIO()); // leader
    private final TalonFX rightFeeder = new TalonFX(46, CANBus.roboRIO()); // follower

    private final VelocityVoltage indexerRequest = new VelocityVoltage(0.0);
    private final VelocityVoltage feederRequest  = new VelocityVoltage(0.0);

    private double indexerTargetRPM = 0.0;
    private double feederTargetRPM = 0.0;

    public Indexer() {
        TalonFXConfiguration cfg = new TalonFXConfiguration();
        cfg.MotorOutput.NeutralMode          = NeutralModeValue.Coast;
        cfg.MotorOutput.Inverted             = InvertedValue.Clockwise_Positive;
        cfg.MotorOutput.PeakForwardDutyCycle =  0.8;
        cfg.MotorOutput.PeakReverseDutyCycle = -0.8;
        cfg.Slot0.kP = 0.1;
        cfg.CurrentLimits.StatorCurrentLimit       = 80;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit       = 40;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;

        indexer.getConfigurator().apply(cfg, 0.050);
        leftFeeder.getConfigurator().apply(cfg, 0.050);
        rightFeeder.setControl(new Follower(leftFeeder.getDeviceID(), MotorAlignmentValue.Opposed));

        RobotHealth.addMotor("Indexer", "Indexer", indexer);
        RobotHealth.addMotor("Feeder", "Feeder L", leftFeeder);
        RobotHealth.addMotor("Feeder", "Feeder R", rightFeeder);
    }

    public void setIndexerRPM(double rpm) {
        indexerTargetRPM = rpm;
        indexer.setControl(indexerRequest.withVelocity(rpm / 60.0));
    }

    public void setFeederRPM(double rpm) {
        feederTargetRPM = rpm;
        leftFeeder.setControl(feederRequest.withVelocity(rpm / 60.0));
    }

    public void stopIndexer() {
        indexerTargetRPM = 0.0;
        indexer.setVoltage(0);
    }

    public void stopFeeder() {
        feederTargetRPM = 0.0;
        leftFeeder.setVoltage(0);
    }

    public void stopAll() {
        stopIndexer();
        stopFeeder();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Indexer/RPM", indexer.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putNumber("Indexer/TargetRPM", indexerTargetRPM);
        SmartDashboard.putNumber("Feeder/RPM", leftFeeder.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putNumber("Feeder/TargetRPM", feederTargetRPM);
    }
}
