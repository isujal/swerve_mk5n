package frc.robot.commands;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * HARD-STOP HOMING for ANY TalonFX mechanism that has no absolute encoder (no CANcoder).
 * Copy this one file into any project; it only needs Phoenix 6 + WPILib.
 *
 *   1. SEEK    : drive SLOWLY toward the hard stop (small voltage).
 *                "On the stop" = current HIGH  AND  motor (almost) NOT moving, for stallTimeSec.
 *                -> motor.setPosition(0)   (0 = exactly at the hard stop)
 *   2. BACKOFF : drive slowly the other way a SMALL, FIXED distance (backoffRotations), so it stops
 *                pushing on the stop (no more noise). Ends early if the current is already low and
 *                the motor has moved at least half of that distance.
 *   3. DONE    : stop the motor, run onHomed (e.g. "go to the stowed angle").
 *
 * Safety:
 *   - The first STARTUP_IGNORE_SEC are ignored (a motor starting from rest briefly draws high current).
 *   - maxTravelRotations: if the motor turns more than this while seeking, something is wrong
 *     (wrong direction, slipping belt, no stop) -> stop, NOT re-zeroed.
 *   - timeoutSec: stop not found in time -> stop, NOT re-zeroed.
 *   - Voltage requests ignore soft limits on purpose (the soft limit would block reaching the stop).
 *
 * Dashboard (Homing/<name>/...): State, Amps, VelocityRps, TravelRot (how far it moved while seeking),
 *   PeakAmps, Result. Use these numbers to tune.
 *
 * All rotations / velocities are MOTOR rotations (the TalonFX's own units), not mechanism degrees.
 */

public class HardStopHomingCommand extends Command {

    public record Config(
            double seekVolts,           // SIGN = direction toward the stop. Small: -0.4 .. -1.0
            double stallAmps,           // current while pushing on the stop must be ABOVE this
            double stallVelocityRps,    // motor speed while on the stop must be BELOW this
            double stallTimeSec,        // both must hold this long
            double backoffVolts,        // size of the back-off voltage (direction is automatic)
            double backoffRotations,    // how far to back off (motor rotations)
            double releaseAmps,         // "free again" current
            double maxTravelRotations,  // never seek further than this (motor rotations)
            double timeoutSec) {        // give up after this

        /** Safe starting values for a small geared mechanism (hood, wrist, small arm). */
        public static final Config GENTLE = new Config(-0.5, 10.0, 0.3, 0.10, 0.4, 0.3, 5.0, 10.0, 4.0);

        public Config withSeekVolts(double v)        { return new Config(v, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, backoffRotations, releaseAmps, maxTravelRotations, timeoutSec); }
        public Config withStallAmps(double a)        { return new Config(seekVolts, a, stallVelocityRps, stallTimeSec, backoffVolts, backoffRotations, releaseAmps, maxTravelRotations, timeoutSec); }
        public Config withStallVelocity(double rps)  { return new Config(seekVolts, stallAmps, rps, stallTimeSec, backoffVolts, backoffRotations, releaseAmps, maxTravelRotations, timeoutSec); }
        public Config withBackoff(double volts, double rotations) { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, volts, rotations, releaseAmps, maxTravelRotations, timeoutSec); }
        public Config withReleaseAmps(double a)      { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, backoffRotations, a, maxTravelRotations, timeoutSec); }
        public Config withMaxTravel(double rot)      { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, backoffRotations, releaseAmps, rot, timeoutSec); }
        public Config withTimeout(double s)          { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, backoffRotations, releaseAmps, maxTravelRotations, s); }
    }

    private enum State { SEEK, BACKOFF, DONE, FAILED }

    private static final double STARTUP_IGNORE_SEC = 0.25;
    private static final double MAX_BACKOFF_SEC = 1.0;

    private final String name;
    private final TalonFX motor;
    private final Config cfg;
    private final Runnable onHomed;
    private final VoltageOut voltage = new VoltageOut(0).withIgnoreSoftwareLimits(true).withEnableFOC(false);

    private final Timer timer = new Timer();
    private final Timer backoffTimer = new Timer();
    private Debouncer stallDebouncer;
    private State state;
    private boolean zeroed;
    private double startRot;
    private double peakAmps;
    private String failReason;

    /**
     * @param name         shown on the dashboard (Homing/<name>/...)
     * @param motor        the TalonFX to home (its position becomes 0 at the hard stop)
     * @param cfg          tuning numbers (start with Config.GENTLE)
     * @param onHomed      runs once after a successful homing (e.g. move to the stowed position); may be null
     * @param requirements the subsystem that owns the motor, so nothing else drives it meanwhile
     */
    public HardStopHomingCommand(String name, TalonFX motor, Config cfg, Runnable onHomed,
                                 Subsystem... requirements) {
        this.name = name;
        this.motor = motor;
        this.cfg = cfg;
        this.onHomed = onHomed;
        addRequirements(requirements);
        setName(name + " Homing");
    }

    @Override
    public void initialize() {
        stallDebouncer = new Debouncer(cfg.stallTimeSec());
        state = State.SEEK;
        zeroed = false;
        peakAmps = 0;
        failReason = "";
        startRot = motor.getPosition().getValueAsDouble();
        timer.restart();
        SmartDashboard.putBoolean("Homing/" + name + "/Homed", false);
    }

    @Override
    public void execute() {
        double amps = Math.abs(motor.getStatorCurrent().getValueAsDouble());
        double vel = Math.abs(motor.getVelocity().getValueAsDouble());
        double pos = motor.getPosition().getValueAsDouble();
        double seekDir = Math.signum(cfg.seekVolts());

        switch (state) {
            case SEEK -> {
                motor.setControl(voltage.withOutput(cfg.seekVolts()));
                double travel = (pos - startRot) * seekDir;   // + = moved toward the stop
                SmartDashboard.putNumber("Homing/" + name + "/TravelRot", round(travel));
                if (timer.get() > STARTUP_IGNORE_SEC) {
                    peakAmps = Math.max(peakAmps, amps);
                    boolean onStop = amps > cfg.stallAmps() && vel < cfg.stallVelocityRps();
                    if (stallDebouncer.calculate(onStop)) {
                        motor.setPosition(0);                  // THE hard stop = 0
                        zeroed = true;
                        state = State.BACKOFF;
                        backoffTimer.restart();
                    } else if (Math.abs(travel) > cfg.maxTravelRotations()) {
                        fail("moved " + round(travel) + " rot without finding the stop (direction? slipping?)");
                    } else if (timer.get() > cfg.timeoutSec()) {
                        fail("timeout, peak current " + round(peakAmps) + " A (stallAmps too high?)");
                    }
                }
            }
            case BACKOFF -> {
                // away from the stop, a small fixed distance
                motor.setControl(voltage.withOutput(-seekDir * Math.abs(cfg.backoffVolts())));
                double movedAway = Math.abs(pos);              // position is 0 at the stop
                boolean farEnough = movedAway >= cfg.backoffRotations();
                boolean freeEarly = movedAway >= cfg.backoffRotations() / 2 && amps < cfg.releaseAmps();
                if (farEnough || freeEarly || backoffTimer.get() > MAX_BACKOFF_SEC) {
                    motor.stopMotor();
                    state = State.DONE;
                }
            }
            case DONE, FAILED -> motor.stopMotor();
        }

        SmartDashboard.putString("Homing/" + name + "/State", state.name());
        SmartDashboard.putNumber("Homing/" + name + "/Amps", round(amps));
        SmartDashboard.putNumber("Homing/" + name + "/VelocityRps", round(vel));
        SmartDashboard.putNumber("Homing/" + name + "/PeakAmps", round(peakAmps));
    }

    private void fail(String why) {
        motor.stopMotor();
        failReason = why;
        state = State.FAILED;
    }

    @Override
    public boolean isFinished() {
        return state == State.DONE || state == State.FAILED;
    }

    @Override
    public void end(boolean interrupted) {
        motor.stopMotor();
        SmartDashboard.putBoolean("Homing/" + name + "/Homed", zeroed);

        String result;
        if (!zeroed) {
            result = "FAILED: " + (interrupted ? "interrupted before reaching the stop" : failReason);
            DriverStation.reportWarning(name + " homing " + result + " - NOT re-zeroed", false);
        } else {
            result = interrupted ? "ZEROED (interrupted during back-off)" : "HOMED";
            if (!interrupted && onHomed != null) {
                onHomed.run();
            }
        }
        SmartDashboard.putString("Homing/" + name + "/State", zeroed ? "HOMED" : "FAILED");
        SmartDashboard.putString("Homing/" + name + "/Result", result);
    }

    private static double round(double v) {
        return Math.round(v * 100.0) / 100.0;
    }
}
