package frc.robot;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.StringJoiner;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * ROBOT HEALTH: everything the drive team needs to see during a match, in one place.
 *
 *   Match/...                match time, battery, brownout, CAN bus load, robot mode
 *   Health/Amps/<motor>      stator current of every motor
 *   Health/Total Amps/<group> current of each mechanism (sum of its motors)
 *   Health/Temp/<group>      hottest motor of each mechanism (deg C)
 *   Health/Hottest           which motor is hottest right now
 *   Health/All Connected     false if ANY CTRE device dropped off the CAN bus
 *   Health/Disconnected      names of the devices that are missing
 *
 * Subsystems add their motors with RobotHealth.addMotor(...) in their constructors.
 * It publishes 10 times per second (enough for a dashboard, light on the CAN bus).
 */
public class RobotHealth extends SubsystemBase {

    private record Motor(String group, String name, TalonFX motor) {}
    private record Device(String name, ParentDevice device) {}

    private static final List<Motor> MOTORS = new ArrayList<>();
    private static final List<Device> DEVICES = new ArrayList<>(); // everything we check for "connected"

    /** Add a motor: its current/temperature are shown, and it is checked for "connected". */
    public static void addMotor(String group, String name, TalonFX motor) {
        MOTORS.add(new Motor(group, name, motor));
        DEVICES.add(new Device(name, motor));
    }

    /** Add a non-motor CTRE device (CANcoder, Pigeon) that is only checked for "connected". */
    public static void addDevice(String name, ParentDevice device) {
        DEVICES.add(new Device(name, device));
    }

    private static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};

    private final CommandSwerveDrivetrain drivetrain;
    private final CANBus driveBus = TunerConstants.kCANBus; // the CANivore the swerve is on
    private int loop = 0;

    public RobotHealth(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
        // Swerve devices (the other subsystems add their own motors)
        for (int i = 0; i < 4; i++) {
            var module = drivetrain.getModule(i);
            addMotor("Drive", MODULE_NAMES[i] + " Drive", module.getDriveMotor());
            addMotor("Steer", MODULE_NAMES[i] + " Steer", module.getSteerMotor());
            addDevice(MODULE_NAMES[i] + " CANcoder", module.getEncoder());
        }
        addDevice("Pigeon", drivetrain.getPigeon2());
    }

    @Override
    public void periodic() {
        // Match info every loop (cheap)
        SmartDashboard.putNumber("Match/Time", DriverStation.getMatchTime());
        SmartDashboard.putNumber("Match/Battery V", round(RobotController.getBatteryVoltage()));
        SmartDashboard.putBoolean("Match/Brownout", RobotController.isBrownedOut());
        SmartDashboard.putString("Match/Mode",
            DriverStation.isDisabled() ? "DISABLED" : DriverStation.isAutonomous() ? "AUTO" : "TELEOP");
        var speeds = drivetrain.getState().Speeds;
        SmartDashboard.putNumber("Match/Drive Speed mps",
            round(Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond)));

        // Motor data 10x per second
        if (loop++ % 5 != 0) {
            return;
        }
        SmartDashboard.putNumber("Match/CAN rio %",
            round(RobotController.getCANStatus().percentBusUtilization * 100.0));
        SmartDashboard.putNumber("Match/CAN drive %", round(driveBus.getStatus().BusUtilization * 100.0));

        Map<String, Double> groupAmps = new LinkedHashMap<>();
        Map<String, Double> groupTemp = new LinkedHashMap<>();
        double totalAmps = 0;
        String hottestName = "-";
        double hottestTemp = 0;

        for (Motor m : MOTORS) {
            double amps = m.motor().getStatorCurrent().getValueAsDouble();
            double temp = m.motor().getDeviceTemp().getValueAsDouble();
            SmartDashboard.putNumber("Health/Amps/" + m.name(), round(amps));

            groupAmps.merge(m.group(), amps, Double::sum);
            groupTemp.merge(m.group(), temp, Math::max);
            totalAmps += amps;
            if (temp > hottestTemp) {
                hottestTemp = temp;
                hottestName = m.name();
            }
        }
        groupAmps.forEach((g, a) -> SmartDashboard.putNumber("Health/Total Amps/" + g, round(a)));
        groupTemp.forEach((g, t) -> SmartDashboard.putNumber("Health/Temp/" + g, round(t)));
        SmartDashboard.putNumber("Health/Total Amps", round(totalAmps));
        SmartDashboard.putString("Health/Hottest", hottestName + " " + Math.round(hottestTemp) + " C");

        StringJoiner missing = new StringJoiner(", ");
        for (Device d : DEVICES) {
            if (!d.device().isConnected()) {
                missing.add(d.name());
            }
        }
        SmartDashboard.putBoolean("Health/All Connected", missing.length() == 0);
        SmartDashboard.putString("Health/Disconnected", missing.length() == 0 ? "none" : missing.toString());
    }

    private static double round(double value) {
        return Math.round(value * 10.0) / 10.0;
    }
}
