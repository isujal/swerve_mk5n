package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotHealth;

/**
 * INTAKE: ROLLER (TalonFX 11) grabs game pieces, PIVOT (TalonFX 12) swings the intake out/in.
 * Both on the roboRIO CAN bus. Values from your photon_vision_v1 Intake.java.
 * Pivot angle 0 deg = where it sits at power-on (the pivot is zeroed in the constructor).
 */
public class Intake extends SubsystemBase {

    /*
     * SAFETY LOCK: set to false to make the pivot NEVER move (setPivotDeg / nudgePivot do nothing).
     * true = pivot works normally (IntakeSeq, InitSeq, shooting commands, D-pad up/down).
     */
    public static final boolean PIVOT_ENABLED = true;

    /* Pivot positions (degrees, 0 = where it sits at power-on). Same values as your original sequences. */
    public static final double PIVOT_HOME_DEG = 0.0;     // InitSeq (Y)
    public static final double PIVOT_SHOOT_DEG = 50.0;   // while shooting (LT / RT / B)
    public static final double PIVOT_DEPLOY_DEG = 110.0; // intake out (RB, and after shooting)

    private static final double PIVOT_GEAR_RATIO = 45.9375; // motor rotations per pivot rotation
    public static final double MIN_DEG = -50.0;
    public static final double MAX_DEG = 135.0;

    private final TalonFX roller = new TalonFX(41, CANBus.roboRIO());
    private final TalonFX roller_left = new TalonFX(42, CANBus.roboRIO());
    private final TalonFX pivot  = new TalonFX(43, CANBus.roboRIO());

    private final MotionMagicDutyCycle pivotRequest = new MotionMagicDutyCycle(0);
    private final VelocityVoltage rollerRequest = new VelocityVoltage(0).withSlot(0).withEnableFOC(true);

    private double pivotTargetDeg = 0.0;

    public Intake() {
        TalonFXConfiguration rollerCfg = new TalonFXConfiguration();
        rollerCfg.MotorOutput.NeutralMode          = NeutralModeValue.Coast;
        rollerCfg.MotorOutput.Inverted             = InvertedValue.CounterClockwise_Positive;
        rollerCfg.MotorOutput.PeakForwardDutyCycle =  0.8;
        rollerCfg.MotorOutput.PeakReverseDutyCycle = -0.8;
        rollerCfg.Slot0.kP = 0.2;
        rollerCfg.CurrentLimits.StatorCurrentLimit       = 80;
        rollerCfg.CurrentLimits.StatorCurrentLimitEnable = true;
        rollerCfg.CurrentLimits.SupplyCurrentLimit       = 40;
        rollerCfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        roller_left.setControl(new Follower(roller.getDeviceID(), MotorAlignmentValue.Opposed));
        roller.getConfigurator().apply(rollerCfg, 0.050);
        roller_left.getConfigurator().apply(rollerCfg, 0.050);


        TalonFXConfiguration pivotCfg = new TalonFXConfiguration();
        pivotCfg.MotorOutput.NeutralMode          = NeutralModeValue.Coast;
        pivotCfg.MotorOutput.Inverted             = InvertedValue.CounterClockwise_Positive;
        pivotCfg.MotorOutput.PeakForwardDutyCycle =  0.7;
        pivotCfg.MotorOutput.PeakReverseDutyCycle = -0.7;
        pivotCfg.Slot0.kP = 2;
        pivotCfg.MotionMagic.withMotionMagicAcceleration(250)
                            .withMotionMagicCruiseVelocity(300)
                            .withMotionMagicJerk(0);
        pivot.getConfigurator().apply(pivotCfg, 0.050);

        pivot.setPosition(0);

        RobotHealth.addMotor("Intake", "Intake Roller", roller);
        RobotHealth.addMotor("Intake", "Intake Pivot", pivot);
    }

    public void setPivotDeg(double deg) {
        if (!PIVOT_ENABLED) {
            return; // locked: never move the pivot
        }
        pivotTargetDeg = MathUtil.clamp(deg, MIN_DEG, MAX_DEG);
        pivot.setControl(pivotRequest.withPosition(pivotTargetDeg * PIVOT_GEAR_RATIO / 360.0));
    }

    public void nudgePivot(double deltaDeg) {
        setPivotDeg(pivotTargetDeg + deltaDeg);
    }

    /**
     * Same behaviour as your original code: the value is passed straight to the TalonFX, which reads it
     * as ROTATIONS PER SECOND (not RPM). With the 0.5 peak duty cycle the roller simply runs at its cap.
     */
    public void setRollerSpeed(double value) {
        roller.setControl(rollerRequest.withVelocity(value));
    }

    public void setRollerVoltage(double value) {
        roller.setVoltage(value);
    }

    public void stopRoller() {
        roller.setVoltage(0);
    }

    public double getPivotDeg() {
        return pivot.getPosition().getValueAsDouble() * 360.0 / PIVOT_GEAR_RATIO;
    }

    @Override
    public void periodic() {
        SmartDashboard.putBoolean("Intake/PivotEnabled", PIVOT_ENABLED);
        SmartDashboard.putNumber("Intake/PivotDeg", Math.round(getPivotDeg() * 10.0) / 10.0);
        SmartDashboard.putNumber("Intake/PivotTargetDeg", pivotTargetDeg);
        SmartDashboard.putNumber("Intake/RollerRPM", roller.getVelocity().getValueAsDouble() * 60.0);
    }
}
