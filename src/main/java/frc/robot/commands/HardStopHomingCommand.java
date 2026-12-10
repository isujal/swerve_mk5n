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
 *   1. SEEK    : drive slowly toward the hard stop (small voltage).
 *                When the motor pushes on the stop it stops moving and the current jumps.
 *                Current above stallAmps for stallTimeSec = "we are on the stop"
 *                -> motor.setPosition(0)   (0 = exactly at the hard stop)
 *   2. BACKOFF : drive slowly the OTHER way until the current drops below releaseAmps
 *                for releaseTimeSec (the mechanism is free again, the noise stops),
 *                or maxBackoffSec has passed.
 *   3. DONE    : stop the motor, run onHomed (e.g. "go to the stowed angle").
 *
 * Safety:
 *   - The first STARTUP_IGNORE_SEC are ignored (a motor starting from rest briefly draws high current).
 *   - timeoutSec: if the stop is never found, the motor stops and is NOT re-zeroed (warning printed).
 *   - Voltage requests ignore soft limits on purpose (the soft limit would block reaching the stop).
 *
 * Dashboard: Homing/<name>/State, Homing/<name>/Amps, Homing/<name>/Homed
 *
 * Example:
 *   new HardStopHomingCommand("Hood", hoodMotor, HardStopHomingCommand.Config.GENTLE.withSeekVolts(-1.0),
 *                             hood::goHome, hood);
 */

public class HardStopHomingCommand extends Command {

    /**
     * All the tuning numbers. seekVolts SIGN = direction toward the stop (negative = reverse).
     * backoffVolts is a positive size; the command applies it in the opposite direction automatically.
     */
    public record Config(
            double seekVolts,       // e.g. -1.0  (slow, toward the stop)
            double stallAmps,       // e.g. 15    (current when pushing on the stop)
            double stallTimeSec,    // e.g. 0.15  (must stay above stallAmps this long)
            double backoffVolts,    // e.g. 0.8   (slow, away from the stop)
            double releaseAmps,     // e.g. 6     (current when moving freely)
            double releaseTimeSec,  // e.g. 0.10  (must stay below releaseAmps this long)
            double maxBackoffSec,   // e.g. 0.5   (never back off longer than this)
            double timeoutSec) {    // e.g. 3.0   (give up if the stop is not found)

        /** Safe starting values for a small geared mechanism (hood, wrist, small arm). */
        public static final Config GENTLE = new Config(-1.0, 15.0, 0.15, 0.8, 6.0, 0.10, 0.5, 3.0);

        public Config withSeekVolts(double v)  { return new Config(v, stallAmps, stallTimeSec, backoffVolts, releaseAmps, releaseTimeSec, maxBackoffSec, timeoutSec); }
        public Config withStallAmps(double a)  { return new Config(seekVolts, a, stallTimeSec, backoffVolts, releaseAmps, releaseTimeSec, maxBackoffSec, timeoutSec); }
        public Config withReleaseAmps(double a){ return new Config(seekVolts, stallAmps, stallTimeSec, backoffVolts, a, releaseTimeSec, maxBackoffSec, timeoutSec); }
        public Config withTimeout(double s)    { return new Config(seekVolts, stallAmps, stallTimeSec, backoffVolts, releaseAmps, releaseTimeSec, maxBackoffSec, s); }
    }

    private enum State { SEEK, BACKOFF, DONE }

    private static final double STARTUP_IGNORE_SEC = 0.2;

    private final String name;
    private final TalonFX motor;
    private final Config cfg;
    private final Runnable onHomed;
    private final VoltageOut voltage = new VoltageOut(0).withIgnoreSoftwareLimits(true);

    private final Timer timer = new Timer();         // total time
    private final Timer backoffTimer = new Timer();  // time spent backing off
    private Debouncer stallDebouncer;
    private Debouncer releaseDebouncer;
    private State state;
    private boolean zeroed;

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
        releaseDebouncer = new Debouncer(cfg.releaseTimeSec());
        state = State.SEEK;
        zeroed = false;
        timer.restart();
        SmartDashboard.putBoolean("Homing/" + name + "/Homed", false);
    }

    @Override
    public void execute() {
        double amps = Math.abs(motor.getStatorCurrent().getValueAsDouble());

        switch (state) {
            case SEEK -> {
                motor.setControl(voltage.withOutput(cfg.seekVolts()));
                boolean pushing = timer.get() > STARTUP_IGNORE_SEC && amps > cfg.stallAmps();
                if (stallDebouncer.calculate(pushing)) {
                    motor.setPosition(0);          // THE hard stop = 0
                    zeroed = true;
                    state = State.BACKOFF;
                    backoffTimer.restart();
                }
            }
            case BACKOFF -> {
                // opposite direction of the seek, gentle
                motor.setControl(voltage.withOutput(-Math.signum(cfg.seekVolts()) * Math.abs(cfg.backoffVolts())));
                boolean free = amps < cfg.releaseAmps();
                if (releaseDebouncer.calculate(free) || backoffTimer.get() > cfg.maxBackoffSec()) {
                    state = State.DONE;
                }
            }
            case DONE -> motor.stopMotor();
        }

        SmartDashboard.putString("Homing/" + name + "/State", state.name());
        SmartDashboard.putNumber("Homing/" + name + "/Amps", Math.round(amps * 10.0) / 10.0);
    }

    @Override
    public boolean isFinished() {
        return state == State.DONE || (state == State.SEEK && timer.get() > cfg.timeoutSec());
    }

    @Override
    public void end(boolean interrupted) {
        motor.stopMotor();
        SmartDashboard.putBoolean("Homing/" + name + "/Homed", zeroed);
        SmartDashboard.putString("Homing/" + name + "/State",
            zeroed ? (interrupted ? "ZEROED (interrupted)" : "HOMED") : "FAILED");

        if (!zeroed) {
            DriverStation.reportWarning(name + " homing: hard stop NOT found in " + cfg.timeoutSec()
                + " s - NOT re-zeroed. Check seekVolts direction / stallAmps.", false);
            return;
        }
        if (!interrupted && onHomed != null) {
            onHomed.run();
        }
    }
}
