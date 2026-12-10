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
 *                (the motor is now pushing on the stop and the slack is squeezed out)
 *   2. RELEASE : drive slowly the OTHER way until the current spike is gone
 *                (current below releaseAmps). That is the point where the mechanism just touches
 *                the stop without pushing on it = its natural resting point.
 *                -> stop the motor there and call it 0.
 *   3. DONE    : run onHomed (may be null). The mechanism is NOT moved anywhere else.
 *
 * Safety:
 *   - The first STARTUP_IGNORE_SEC of each phase are ignored (current transients when starting/reversing).
 *   - maxTravelRotations: seeking further than this = something is wrong (direction, slipping, no stop)
 *     -> stop, NOT re-zeroed.
 *   - timeoutSec: stop not found in time -> stop, NOT re-zeroed.
 *   - maxBackoffRotations: if the current never drops while backing off, it stops there and uses the
 *     hard stop (stall point) as 0 instead, and says so in Result.
 *   - Voltage requests ignore soft limits on purpose (the soft limit would block reaching the stop).
 *
 * Dashboard (Homing/<name>/...): State, Amps, VelocityRps, PeakAmps,
 *   TravelRot   how far it moved while seeking,
 *   ReleaseRot  how far from the stall point the current spike stopped (= the squeeze / slack),
 *   Result.
 *
 * All rotations / velocities are MOTOR rotations (the TalonFX's own units), not mechanism degrees.
 */
public class HardStopHomingCommand extends Command {

    public record Config(
            double seekVolts,            // SIGN = direction toward the stop. Small: -0.4 .. -1.0
            double stallAmps,            // current while pushing on the stop must be ABOVE this
            double stallVelocityRps,     // motor speed while on the stop must be BELOW this
            double stallTimeSec,         // both must hold this long
            double backoffVolts,         // size of the release voltage (direction is automatic). Small!
            double releaseAmps,          // "spike gone" = current BELOW this
            double maxBackoffRotations,  // safety: never back off further than this
            double maxTravelRotations,   // safety: never seek further than this
            double timeoutSec) {         // safety: give up after this

        /** Safe starting values for a small geared mechanism (hood, wrist, small arm). */
        public static final Config GENTLE = new Config(-0.5, 10.0, 0.3, 0.10, 0.3, 6.0, 0.6, 10.0, 4.0);

        public Config withSeekVolts(double v)        { return new Config(v, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, releaseAmps, maxBackoffRotations, maxTravelRotations, timeoutSec); }
        public Config withStallAmps(double a)        { return new Config(seekVolts, a, stallVelocityRps, stallTimeSec, backoffVolts, releaseAmps, maxBackoffRotations, maxTravelRotations, timeoutSec); }
        public Config withStallVelocity(double rps)  { return new Config(seekVolts, stallAmps, rps, stallTimeSec, backoffVolts, releaseAmps, maxBackoffRotations, maxTravelRotations, timeoutSec); }
        public Config withBackoffVolts(double v)     { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, v, releaseAmps, maxBackoffRotations, maxTravelRotations, timeoutSec); }
        public Config withReleaseAmps(double a)      { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, a, maxBackoffRotations, maxTravelRotations, timeoutSec); }
        public Config withMaxBackoff(double rot)     { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, releaseAmps, rot, maxTravelRotations, timeoutSec); }
        public Config withMaxTravel(double rot)      { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, releaseAmps, maxBackoffRotations, rot, timeoutSec); }
        public Config withTimeout(double s)          { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, backoffVolts, releaseAmps, maxBackoffRotations, maxTravelRotations, s); }
    }

    private enum State { SEEK, RELEASE, DONE, FAILED }

    private static final double STARTUP_IGNORE_SEC = 0.25;  // seek: motor starting from rest
    private static final double REVERSE_IGNORE_SEC = 0.06;  // release: current flips when reversing
    private static final double RELEASE_DEBOUNCE_SEC = 0.04;
    private static final double MAX_RELEASE_SEC = 1.5;

    private final String name;
    private final TalonFX motor;
    private final Config cfg;
    private final Runnable onHomed;
    private final VoltageOut voltage = new VoltageOut(0).withIgnoreSoftwareLimits(true).withEnableFOC(false);

    private final Timer timer = new Timer();
    private final Timer releaseTimer = new Timer();
    private Debouncer stallDebouncer;
    private Debouncer releaseDebouncer;
    private State state;
    private boolean zeroed;
    private double startRot;
    private double stallRot;
    private double peakAmps;
    private String result;

    /**
     * @param name         shown on the dashboard (Homing/<name>/...)
     * @param motor        the TalonFX to home (its position becomes 0 where the current spike stops)
     * @param cfg          tuning numbers (start with Config.GENTLE)
     * @param onHomed      runs once after a successful homing; may be null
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
        releaseDebouncer = new Debouncer(RELEASE_DEBOUNCE_SEC);
        state = State.SEEK;
        zeroed = false;
        peakAmps = 0;
        result = "";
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
                        stallRot = pos;                        // remember where the stop is
                        state = State.RELEASE;
                        releaseTimer.restart();
                    } else if (Math.abs(travel) > cfg.maxTravelRotations()) {
                        fail("moved " + round(travel) + " rot without finding the stop (direction? slipping?)");
                    } else if (timer.get() > cfg.timeoutSec()) {
                        fail("timeout, peak current " + round(peakAmps) + " A (stallAmps too high?)");
                    }
                }
            }
            case RELEASE -> {
                // slowly away from the stop until the current spike is gone
                motor.setControl(voltage.withOutput(-seekDir * Math.abs(cfg.backoffVolts())));
                double away = Math.abs(pos - stallRot);
                SmartDashboard.putNumber("Homing/" + name + "/ReleaseRot", round(away));

                boolean spikeGone = releaseTimer.get() > REVERSE_IGNORE_SEC && amps < cfg.releaseAmps();
                if (releaseDebouncer.calculate(spikeGone)) {
                    motor.stopMotor();
                    motor.setPosition(0);                      // HERE = 0 (spike just stopped)
                    zeroed = true;
                    result = "HOMED (0 = where the spike stopped, " + round(away) + " rot off the stop)";
                    state = State.DONE;
                } else if (away > cfg.maxBackoffRotations() || releaseTimer.get() > MAX_RELEASE_SEC) {
                    // current never dropped: fall back to the hard stop itself as 0
                    motor.stopMotor();
                    motor.setPosition(pos - stallRot);          // 0 = stall point
                    zeroed = true;
                    result = "HOMED, spike never dropped below " + cfg.releaseAmps()
                        + " A -> 0 = hard stop (raise releaseAmps?)";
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
        result = "FAILED: " + why;
        state = State.FAILED;
    }

    @Override
    public boolean isFinished() {
        return state == State.DONE || state == State.FAILED;
    }

    @Override
    public void end(boolean interrupted) {
        motor.stopMotor();
        if (interrupted && !zeroed) {
            result = "FAILED: interrupted before homing finished";
        }
        SmartDashboard.putBoolean("Homing/" + name + "/Homed", zeroed);
        SmartDashboard.putString("Homing/" + name + "/State", zeroed ? "HOMED" : "FAILED");
        SmartDashboard.putString("Homing/" + name + "/Result", result);

        if (!zeroed) {
            DriverStation.reportWarning(name + " homing " + result + " - NOT re-zeroed", false);
        } else if (onHomed != null) {
            onHomed.run();
        }
    }

    private static double round(double v) {
        return Math.round(v * 100.0) / 100.0;
    }
}
