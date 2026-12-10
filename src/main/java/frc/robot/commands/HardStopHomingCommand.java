package frc.robot.commands;

import com.ctre.phoenix6.controls.CoastOut;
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
 *   2. RELAX   : stop pushing (motor in COAST, 0 V) and let the mechanism spring back out of the
 *                squeeze (and settle on the stop under gravity) until it stops moving.
 *                That is the point where it just touches the stop without pushing = its natural
 *                resting point. -> call it 0.
 *                (Why not "reverse until the current drops"? A motor held still at a small voltage
 *                 draws the SAME current whether it touches the stop or holds the hood against gravity,
 *                 so current cannot tell the two apart. Letting it relax needs no current threshold.)
 *   3. DONE    : brake again, run onHomed (may be null). The mechanism is NOT moved anywhere else.
 *
 * Safety:
 *   - The first STARTUP_IGNORE_SEC of the seek are ignored (a motor starting from rest draws high current).
 *   - maxTravelRotations: seeking further than this = something is wrong (direction, slipping, no stop)
 *     -> stop, NOT re-zeroed.
 *   - timeoutSec: stop not found in time -> stop, NOT re-zeroed.
 *   - Relax lasts at most MAX_RELAX_SEC, then zeroes wherever it is.
 *   - Voltage requests ignore soft limits on purpose (the soft limit would block reaching the stop).
 *   - Use RELAX only when the stop is DOWN (gravity holds it on the stop) or there is no gravity load.
 *     For a stop that is UP against gravity the mechanism would fall away while relaxing.
 *
 * Dashboard (Homing/<name>/...): State, Amps, VelocityRps, PeakAmps,
 *   TravelRot   how far it moved while seeking,
 *   RelaxRot    how far it sprang back from the pushed-in point (= the squeeze / slack),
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
            double settleVelocityRps,    // relax: "stopped moving" = speed below this
            double settleTimeSec,        // ... for this long
            double maxTravelRotations,   // safety: never seek further than this
            double timeoutSec) {         // safety: give up after this

        /** Safe starting values for a small geared mechanism (hood, wrist, small arm). */
        public static final Config GENTLE = new Config(-0.5, 10.0, 0.3, 0.10, 0.05, 0.25, 10.0, 4.0);

        public Config withSeekVolts(double v)        { return new Config(v, stallAmps, stallVelocityRps, stallTimeSec, settleVelocityRps, settleTimeSec, maxTravelRotations, timeoutSec); }
        public Config withStallAmps(double a)        { return new Config(seekVolts, a, stallVelocityRps, stallTimeSec, settleVelocityRps, settleTimeSec, maxTravelRotations, timeoutSec); }
        public Config withStallVelocity(double rps)  { return new Config(seekVolts, stallAmps, rps, stallTimeSec, settleVelocityRps, settleTimeSec, maxTravelRotations, timeoutSec); }
        public Config withSettle(double rps, double sec) { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, rps, sec, maxTravelRotations, timeoutSec); }
        public Config withMaxTravel(double rot)      { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, settleVelocityRps, settleTimeSec, rot, timeoutSec); }
        public Config withTimeout(double s)          { return new Config(seekVolts, stallAmps, stallVelocityRps, stallTimeSec, settleVelocityRps, settleTimeSec, maxTravelRotations, s); }
    }

    private enum State { SEEK, RELAX, DONE, FAILED }

    private static final double STARTUP_IGNORE_SEC = 0.25;  // seek: motor starting from rest
    private static final double MIN_RELAX_SEC = 0.2;        // always let it relax at least this long
    private static final double MAX_RELAX_SEC = 1.5;

    private final String name;
    private final TalonFX motor;
    private final Config cfg;
    private final Runnable onHomed;
    private final VoltageOut voltage = new VoltageOut(0).withIgnoreSoftwareLimits(true).withEnableFOC(false);
    private final CoastOut coast = new CoastOut();

    private final Timer timer = new Timer();
    private final Timer relaxTimer = new Timer();
    private Debouncer stallDebouncer;
    private Debouncer settleDebouncer;
    private State state;
    private boolean zeroed;
    private double startRot;
    private double stallRot;
    private double peakAmps;
    private String result;

    /**
     * @param name         shown on the dashboard (Homing/<name>/...)
     * @param motor        the TalonFX to home (its position becomes 0 at its relaxed resting point on the stop)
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
        settleDebouncer = new Debouncer(cfg.settleTimeSec());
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
                        state = State.RELAX;
                        relaxTimer.restart();
                    } else if (Math.abs(travel) > cfg.maxTravelRotations()) {
                        fail("moved " + round(travel) + " rot without finding the stop (direction? slipping?)");
                    } else if (timer.get() > cfg.timeoutSec()) {
                        fail("timeout, peak current " + round(peakAmps) + " A (stallAmps too high?)");
                    }
                }
            }
            case RELAX -> {
                // stop pushing: coast, let it spring back / settle on the stop by itself
                motor.setControl(coast);
                double relaxed = Math.abs(pos - stallRot);
                SmartDashboard.putNumber("Homing/" + name + "/RelaxRot", round(relaxed));

                boolean still = relaxTimer.get() > MIN_RELAX_SEC && vel < cfg.settleVelocityRps();
                if (settleDebouncer.calculate(still) || relaxTimer.get() > MAX_RELAX_SEC) {
                    motor.stopMotor();                         // brake again
                    motor.setPosition(0);                      // HERE = 0 (touching, not pushing)
                    zeroed = true;
                    result = "HOMED (0 = relaxed on the stop, sprang back " + round(relaxed) + " rot"
                        + (relaxTimer.get() > MAX_RELAX_SEC ? ", relax timed out" : "") + ")";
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
