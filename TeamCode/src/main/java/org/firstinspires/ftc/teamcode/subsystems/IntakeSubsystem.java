package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.util.ServoSettings;

import static org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.byVersion;

import java.util.function.BooleanSupplier;

/**
 * Collect and transfer: intake motor, gate servo and transfer motor, with four slot sensors.
 *
 *   - the intake motor pulls balls in at the mouth
 *   - the transfer moves the whole column toward the gate / shooter
 *   - the gate servo keeps balls out of the shooter until we shoot
 *   - four digital sensors, one per ball position (slot1 nearest the intake, slot4 at the gate)
 *
 * The ball count is simply the number of sensors that see a ball (briefly debounced).  No sensor
 * seeing a ball is "empty", all four is "full".  Nothing is inferred from a ball passing a sensor.
 *
 * During init (until START) the gate is closed; after that the mode sets it.
 *
 * The mode is worked out every loop from what the driver is holding and the ball count, highest
 * priority first:
 *
 *   SHOOTING   shoot held and the shooter is up to speed.  Gate open, then (GATE_OPEN_LEAD_MS
 *              after it opens) intake in, transfer feeds: full power until the first ball hits the flywheel (see
 *              TRANSFER_START_PUSH), then TRANSFER_MID_POWER, then TRANSFER_LAST_POWER with TRANSFER_FAST_BALLS or
 *              fewer left (once the flywheel has recovered, see TRANSFER_LAST_WAITS) and for TRANSFER_LAST_HOLD_MS after the count reads empty.  The only mode with the gate open.
 *              V2 shooter: no start push and no speed-up for the last balls, TRANSFER_MID_POWER for the whole volley.
 *   SPINUP     shoot held but the shooter isn't up to speed (yet, or again after a shot slowed it):
 *              gate closed; while not full, intake and transfer as INTAKING (keeps collecting),
 *              else (or in a transfer-only volley) both stopped.  While shoot is held (SHOOTING or SPINUP), pass and eject are ignored.
 *   PASS       pass held: intake out, transfer reversed, every ball goes out the intake.
 *   EJECTING   eject held: intake out, transfer holds the column.  (AUTO EJECT does NOT use this mode.)
 *   FULL       four balls (see isFull()): intake holds gently (INTAKE_HOLD_POWER), transfer at TRANSFER_PACKED_POWER.
 *   INTAKING   otherwise: intake in.  With no balls the transfer runs slowly (TRANSFER_EMPTY_POWER);
 *              with balls it runs at TRANSFER_POWER until they are
 *              packed (stacked from slot4 down with no gaps, see isPacked()), then TRANSFER_PACKED_POWER so
 *              it doesn't stall against the closed gate.  A new ball at slot1 makes a gap and
 *              starts it again.  Packing stops after TRANSFER_PACK_MAX_MS with no change in the
 *              pattern even if it never reads packed (2026-12-10, Mr Phil: a middle sensor sometimes
 *              misses a ball, e.g. "X X - X", and the transfer kept pushing against the gate).
 *
 * AUTO EJECT (2026-12-09; first robot run 17:47 that day, as an EJECTING mode: 15 ejects in one
 * teleop, one jam needed three in a row, the rest one each): a nectar jammed in the intake stalls it.  While the mode is INTAKING,
 * SPINUP or SHOOTING (any ball count from 0 to 3; at 4 the mode is FULL and it never arms; not in
 * CLEARING, PASS, EJECTING or a transfer-only volley), if the intake is commanded in
 * (> AUTO_EJECT_MIN_POWER) but turns slower than AUTO_EJECT_MAX_TPS while drawing more than
 * AUTO_EJECT_MIN_AMPS for AUTO_EJECT_HOLD_MS, the intake runs out at INTAKE_REJECT_POWER for
 * AUTO_EJECT_RUN_MS.  It overrides ONLY the intake power (in set()): the mode, gate and transfer stay
 * as the mode sets them, so a volley carries on with the gate open (Mr Phil, 2026-12-09: don't close
 * the gate when rejecting; the first version switched to EJECTING, which closed the gate, so it was
 * kept out of SPINUP and SHOOTING).  Shoot no longer cancels it; pass and the manual eject do.
 * False-trigger check for SPINUP / SHOOTING (2026-12-09, 13 logs with intake current, 87 SHOOTING and
 * 71 SPINUP stretches, about 51 s and 18 s, mostly Shooter Calibration one-ball shots, 14 teleop
 * volleys): no stall of 350 ms or more in either; the longest in SHOOTING was 0.11 s, none in SPINUP.  It
 * ignores the first AUTO_EJECT_START_IGNORE_MS after the intake starts pulling in (spin-up, including
 * after any eject or pass), and won't fire again for AUTO_EJECT_COOLDOWN_MS after one ends.
 * Why 200 ms (2026-12-10, was 350): normal pickups stall at most 75 ms (2026-12-10 autos); the 4th-ball
 * stall is hidden by AUTO_EJECT_START_IGNORE_MS (the intake restarts after FULL); nectars 0.30 s+.
 * Known false eject at any hold time: right after CLEARING the transfer runs at TRANSFER_EMPTY_POWER
 * while the count reads 0, and a pollen jammed against it for 0.35 s (auto 2026-12-10 15:49:27).
 * Earlier (350 ms): in the 2026-12-09 teleop logs the longest stall that was NOT a jam was 0.19 s, picking up
 * the 4th ball (the intake pushes into a full transfer while the count still reads 3, until the 4-ball
 * pattern passes COUNT_DEBOUNCE_MS, so raising that debounce lengthens this stall); the shortest real
 * jam before the driver ejected by hand was 0.44 s (they were 0.44 to 1.64 s).  There is deliberately
 * no ball-count cutoff: the hold time is what rides out the 4th-ball pickup.  Known risk: a 4th ball
 * that stops just short of slot1's sensor stalls like a jam and would be ejected.
 *
 * SIMULATE_TRANSFER_SENSORS swaps the slot sensors for SimulatedSlots.  SIMULATE_INTAKE_MOTORS goes
 * further: no intake hardware at all (motors, gate and sensors), with SimulatedSlots for the balls.
 */
public class IntakeSubsystem extends SubsystemBase {

    // #########################################################################
    // ##  FEATURE SWITCHES - true / false settings to change in a hurry
    // ##  Search the project for "FEATURE SWITCHES" to find them all.
    // ##  Re-deploy after changing one.  "Match" = the setting for a match.
    // #########################################################################

    // ---- SIMULATE_TRANSFER_SENSORS ----------------------------- Match: false
    //  true  : the ball count comes from SimulatedSlots instead of the four
    //          slot sensors (telemetry warns).  TEST ONLY.
    //  false : the real slot sensors are used.
    public static final boolean SIMULATE_TRANSFER_SENSORS = false;

    // ---- SIMULATE_INTAKE_MOTORS -------------------------------- Match: false
    //  true  : no intake hardware is used at all (motors, gate and sensors may
    //          be missing from the config); the balls come from SimulatedSlots.
    //          TEST ONLY.
    //  false : the real intake, transfer, gate and sensors are used.
    public static final boolean SIMULATE_INTAKE_MOTORS = false;

    // ---- READ_INTAKE_CURRENT ----------------------------------- Match: false
    //  true  : read the intake motor's current (amps) every loop, for the
    //          shooter log's intake_amps column and the "Intake speed"
    //          telemetry line (looking for nectar jams, 2026-12-09).  Current
    //          is NOT in the hub bulk read, so this is one extra hub command
    //          per loop (roughly 1 to 2 ms; not measured).
    //  false : intake_amps is logged as -1.  The intake and transfer encoder
    //          speeds are still logged (they come free with the bulk read).
    public static final boolean READ_INTAKE_CURRENT = true;

    // ---- AUTO_EJECT -------------------------------------------- Match: true
    //  true  : a stalled intake (a jammed nectar) is reversed automatically
    //          for a moment, also while spinning up or shooting; only the
    //          intake power changes, never the gate or transfer (see AUTO EJECT
    //          in the class comment and the AUTO_EJECT_* constants).
    //  false : only the driver's manual eject.
    public static final boolean AUTO_EJECT = true;

    // ---- TRANSFER_BOOST_OPEN_LOOP ------------------------------ Match: true
    //  true  : the full-speed push (TRANSFER_LAST_POWER: the last
    //          TRANSFER_FAST_BALLS balls, and CLEARING) runs the transfer on plain
    //          power (RUN_WITHOUT_ENCODER, full voltage, no speed loop), and every
    //          other transfer power runs RUN_USING_ENCODER as before.  The mode is
    //          switched only when it changes, once per volley (2026-12-27, tested on
    //          the robot; with the speed loop 1.0 topped out near 2300 ticks/s
    //          and took ~0.5 s to get there).
    //  false : the transfer always runs RUN_USING_ENCODER.
    public static final boolean TRANSFER_BOOST_OPEN_LOOP = true;

    // ---- TRANSFER_START_PUSH ------------------ Match: V1 true, V2 experiment
    //  true  : each volley starts with the transfer at TRANSFER_LAST_POWER, until
    //          the first ball reaches the flywheel (START_PUSH_TICKS of travel
    //          or a START_PUSH_DIP_RPM speed drop), to cut the ~0.45 s from
    //          gate open to the first shot (2026-12-28, Mr Phil).  Once per
    //          shoot press: it does not repeat when the gate reopens after a
    //          flywheel dip.
    //  false : the volley starts at TRANSFER_MID_POWER.
    //  byVersion(V1, V2): one setting per shooter.
    public static final boolean TRANSFER_START_PUSH = byVersion(true, false);

    // ---- TRANSFER_LAST_WAITS ----------------------------------- Match: true
    //  true  : EXPERIMENT (2026-12-29, Mr Phil; NOT yet run on the robot).  With
    //          TRANSFER_FAST_BALLS or fewer left, the full-speed push waits at
    //          TRANSFER_MID_POWER until the flywheel has recovered (see
    //          LAST_WAIT_STEADY_MS), so the last balls aren't rushed into a
    //          slowed flywheel.  Set it false if the last ball floats more.
    //  false : the push starts as soon as the count is that low.
    public static final boolean TRANSFER_LAST_WAITS = true;

    // #########################################################################
    // ##  END OF FEATURE SWITCHES
    // #########################################################################

    // == Sensors =============================================================
    private static final int    SIM_PRELOAD      = 4;

    // Sensor reading when a ball is in the slot (most digital sensors are active-low).
    private static final boolean BALL_SEEN_STATE = false;
    private static final String[] SLOT_NAMES = { "slot1", "slot2", "slot3", "slot4" };

    // == Tuning (all placeholders) ===========================================
    // Intake motor
    private static final double INTAKE_POWER          = 1.0;   // in             (INTAKING, SHOOTING)
    private static final double INTAKE_HOLD_POWER     = 0.0;   // hold           (FULL)
    private static final double INTAKE_REJECT_POWER   =-0.9;   // out            (EJECTING)
    private static final double INTAKE_EJECT_POWER    =-1.0;   // out, full speed (PASS)
    // byVersion(V1, V2): one value per shooter (ShooterSubsystem.FLYWHEEL_VERSION).  V2's started as V1's (2026-12-30).
    // Transfer motor.  It runs RUN_USING_ENCODER (see init), so these are fractions of its top SPEED, not power.
    // TRANSFER_POWER 0.4 chosen 2026-12-07 from teleop logs: 11 volleys all emptied, median 1.07 s, median
    // flywheel drop 220 RPM.  On plain power 0.8 emptied in 0.93 s but dropped 301; 0.5 was slow to empty.
    // Not yet checked on a low battery.
    private static final double TRANSFER_POWER        = byVersion(0.5, 0.5);   // up             (INTAKING while not packed)
    private static final double TRANSFER_MID_POWER    = byVersion(0.4, 0.4);   // up             (SHOOTING, between the start push and the last balls; was TRANSFER_POWER until 2026-12-28)
    private static final double TRANSFER_LAST_POWER   = 1.0;   // up, full speed (SHOOTING with TRANSFER_FAST_BALLS or fewer left, and TRANSFER_LAST_HOLD_MS after it's gone)
    // TRANSFER_FAST_BALLS: SHOOTING runs TRANSFER_LAST_POWER once this many balls or fewer are left.  2 again since
    // 2026-12-28 (Mr Phil): with 1 the last ball more often floated between the transfer and the flywheel (it has
    // no ball behind it, so it must jump the gap on its own speed).  The cost: on 2026-12-27, with 0.5 before it, 2
    // gave the flywheel 350-440 RPM low at the last ball in auto.
    // V2: 0 = no speed-up at the end of the volley (2026-12-30, Mr Phil's experiment, run on the robot that day from
    // 15:39 with the start push still on; TRANSFER_START_PUSH off for V2 later that day, NOT yet run): the transfer stays
    // at TRANSFER_MID_POWER until the count reads empty, so the last-ball wait never runs either.  CLEARING still follows, at TRANSFER_MID_POWER too (see CLEAR_PUSH_POWER).  To get the speed-up back:
    // 2 here and 200 in TRANSFER_LAST_HOLD_MS.
    private static final int    TRANSFER_FAST_BALLS   = byVersion(2, 0);
    // Start push (TRANSFER_START_PUSH): ends at the first of: the transfer has moved START_PUSH_TICKS, the flywheel falls
    // more than START_PUSH_DIP_RPM below target (the first ball has hit it), or START_PUSH_MAX_MS after it started.
    // Not the ball count: it flickers 4-3-4 as the column starts to move, and drops too late.
    // 130 ticks until 2026-12-29: in the two filmed volleys two balls had left before it ended.  The first ball hit the
    // flywheel after about 8 ticks in one and 70 in the other, hence both tests.  Run on the robot 2026-12-29.
    // At a steady speed the reading stayed within about 100 RPM of target, so don't go lower.
    private static final double START_PUSH_TICKS      = byVersion(70, 70);
    public  static final double START_PUSH_DIP_RPM    = 100;
    private static final double START_PUSH_MAX_MS     = byVersion(300, 300);
    // Last-ball wait (TRANSFER_LAST_WAITS): the push starts once the flywheel has stayed within START_PUSH_DIP_RPM of
    // target for LAST_WAIT_STEADY_MS, or LAST_WAIT_MAX_MS after the wait began.  It goes by the flywheel's encoder, not
    // the ball sensors: a count that reads low too early can't start the push early.  The steady time is there because
    // the count often gets to 2 before the speed drop shows (15 of 32 volleys, 2026-12-29 17:35).  The flywheel took
    // about 0.25 s to recover in that log, and a loaded transfer at 0.4 moved only ~260 ticks/s.
    private static final double LAST_WAIT_STEADY_MS   = byVersion(100, 100);
    private static final double LAST_WAIT_MAX_MS      = byVersion(500, 500);
    private static final double TRANSFER_LAST_HOLD_MS = byVersion(200, 0);   // keep TRANSFER_LAST_POWER this long after the count reads empty (V2: no speed-up, see TRANSFER_FAST_BALLS)
    private static final double TRANSFER_EMPTY_POWER  = 0.1;   // up, slow       (INTAKING with no balls)
    private static final double TRANSFER_PACKED_POWER = 0.0;   // packed         (INTAKING while packed, FULL), balls stacked against the closed gate
    private static final double TRANSFER_HOLD_POWER   = 0.2;   // hold           (EJECTING), keeps the column in place
    private static final double TRANSFER_EJECT_POWER  =-1.0;   // down           (PASS)
    // Clearing after the last ball (2026-12-07, because the last ball sometimes stayed in the transfer, unseen,
    // above the last sensor, without reaching the shooter).  Reworked 2026-12-27 (Mr Phil, tested on the
    // robot): once the count reads empty after shooting, the gate stays open and
    //   PUSH    the transfer carries on forward at CLEAR_PUSH_POWER for CLEAR_PUSH_MS;
    //   BACK    then runs backwards at CLEAR_BACK_POWER (open loop) for CLEAR_BACK_MS, or until any sensor sees
    //           a ball (the RAW sensors, so there is no debounce delay): a ball left above the last sensor is
    //           pulled back into view;
    //   no ball seen: the cycle ends (transfer stops, gate closes).  A ball seen while shoot is held:
    //   REPUSH  forward at CLEAR_PUSH_POWER until no sensor sees a ball, and CLEAR_PUSH_MS after,
    //           at most CLEAR_REPUSH_MAX_MS, then the cycle ends.  A ball seen with shoot released just ends it
    //           (the ball stays in the transfer, collecting).
    // It finishes even if shoot has been released, except for that last case.  Pass and eject cancel it.
    // V2 (2026-12-30, Mr Phil's experiment, run on the robot that day): no full-power push here either, so the last ball
    // isn't sped up as it leaves.  The push is longer to move the transfer about as far as V1's (~370-400 ticks in the
    // 2026-12-29 logs; 400 ms is an estimate from ~1000 ticks/s at 0.4): cut short, BACK would pull a ball that is
    // still on its way out back down.  BACK is unchanged: it runs away from the flywheel.
    private static final double CLEAR_PUSH_POWER       = byVersion(TRANSFER_LAST_POWER, TRANSFER_MID_POWER);   // up (CLEARING push and re-push)
    private static final double CLEAR_PUSH_MS          = byVersion(150, 400);
    private static final double CLEAR_BACK_POWER       = byVersion(-0.8, -0.8);  // down, open loop (CLEARING back-up)
    private static final double CLEAR_BACK_MS          = byVersion(250, 250);
    private static final double CLEAR_REPUSH_MAX_MS    = byVersion(1000, 1500);
    private static final int    CLEAR_PUSH = 0, CLEAR_BACK = 1, CLEAR_REPUSH = 2;
    private static final double CLEAR_SETTLE_MS        = 150;  // auto volley: after backing up, time to see a ball
    // Shoot released with balls still seen this long afterwards: no clearing for them, so a ball shifting
    // between sensors while collecting can't open the gate and get shot.
    private static final double CLEAR_DISARM_MS        = 300;
    

    // Servo positions: GATE_CLOSED / GATE_OPEN and FLOWER_UP / FLOWER_DOWN are only the defaults.  Values saved
    // on the hub with the Servo Tune opmode (ServoSettings) replace them, loaded in init().
    public static final double GATE_CLOSED         = 0.33;
    public static final double GATE_OPEN           = 0.44;
    // SHOOTING: each time the gate opens, intake and transfer wait this long so the servo is
    // out of the way before the first ball is pushed into it.
    private static final double GATE_OPEN_LEAD_MS  = 75;

    // Flower Intake servo ("flower"): UP from init, each teleop L1 press toggles UP / DOWN.
    public static final double FLOWER_UP           = 0.035;
    public static final double FLOWER_DOWN         = 0.50;
    public static final long   FLOWER_MOVE_MS      = 200;   // flowerUp/DownCommand wait this long for the servo

    public enum FlowerPosition {
        UP(ServoSettings.Item.FLOWER_UP, "UP"), DOWN(ServoSettings.Item.FLOWER_DOWN, "DN");
        public final ServoSettings.Item setting;   // its servo position
        public final String shortName;
        FlowerPosition(ServoSettings.Item setting, String shortName) { this.setting = setting; this.shortName = shortName; }
    }

    public  static final double COUNT_DEBOUNCE_MS  =  100;   // sensor pattern must hold this long
    // 2026-12-27, tested on the robot: while SHOOTING the column moves fast and the pattern keeps
    // changing, so the 100 ms debounce never settled: the count read 4 until it read 0 (teleop logs
    // 155935 and 160417), and the "one ball left" full-speed push (TRANSFER_LAST_POWER) never fired.  A
    // short debounce while SHOOTING lets the count step down.  0 = raw sensors.  The raw pattern is
    // logged (`slots_raw`) to check it.
    public  static final double SHOOT_COUNT_DEBOUNCE_MS = 20;
    // Packing limit and inferred FULL (2026-12-10, Mr Phil): once the debounced pattern has not changed
    // for this long, the transfer stops packing (even if not packed), and slot1 + slot4 both seeing a
    // ball counts as FULL (balls stack down from the gate, so a ball at slot1 means four are there even
    // if a middle sensor misses one).
    public  static final double TRANSFER_PACK_MAX_MS = 1000;

    // Auto eject (2026-12-09, see AUTO EJECT in the class comment; since the 2026-12-09 evening change an
    // intake-only override, also in SPINUP and SHOOTING; that version tested on the robot)
    private static final double AUTO_EJECT_HOLD_MS         = 200;  // the stall must last this long (was 350 until 2026-12-10; pickup stalls <= 75 ms, jams 300 ms+)
    private static final double AUTO_EJECT_START_IGNORE_MS = 300;  // ignore this long after the intake starts pulling in
    // How long the eject runs.  First guess was 500; 250 at Mr Phil's request 2026-12-09 (the manual L2
    // ejects in that day's logs ran 0.21 to 1.2 s, median 0.42 s).  Raise it if a nectar comes back in.
    private static final double AUTO_EJECT_RUN_MS          = 250;
    private static final double AUTO_EJECT_COOLDOWN_MS     = 500;  // after an auto eject ends, no new one for this long
    private static final double AUTO_EJECT_MIN_POWER       = 0.5;  // intake commanded in at more than this
    private static final double AUTO_EJECT_MAX_TPS         = 300;  // and turning slower than this (ticks/s; free ~2300)
    private static final double AUTO_EJECT_MIN_AMPS        = 7.0;  // and drawing more than this (only checked with READ_INTAKE_CURRENT)
    private static final double VOLLEY_TIMEOUT_MS  = 2000;  // auto volley: stop this long after feeding first starts
    private static final double SHOT_CLEAR_MS      =  300;   // auto volley: last ball leaves the flywheel

    public enum Mode { INTAKING, FULL, EJECTING, PASS, SPINUP, SHOOTING, CLEARING }

    private final OpMode          opMode;
    private final BooleanSupplier shooterReady;
    private DcMotorEx        intake;
    private DcMotorEx        transfer;
    private Servo            gate;
    private Servo            flower;
    private FlowerPosition   flowerPosition = FlowerPosition.UP;
    private DigitalChannel[] slotSensors    = new DigitalChannel[SLOT_NAMES.length];
    private SimulatedSlots   sim;

    // Sensors
    private boolean[] slots         = new boolean[SLOT_NAMES.length];   // debounced, slot1 first
    private boolean[] pendingSlots  = new boolean[SLOT_NAMES.length];   // raw, waiting to hold steady
    private String    pattern       = "";
    private int       ballCount     = 0;      // balls in the debounced pattern

    // Driver requests
    private boolean  shootHeld       = false;
    private boolean  passHeld        = false;
    private boolean  ejectHeld       = false;
    // Auto eject
    private boolean  autoEjecting    = false;
    private int      autoEjectCount  = 0;      // auto ejects this opmode
    private boolean  shootIntakeOff  = false;  // SHOOTING runs the transfer only: no intake (auto transfer-only volley)
    private boolean  manualPressPending = false;   // a driver's trigger pull not yet looked at (see startShootManual())
    private boolean  fedThisPress    = false;  // SHOOTING has been reached since shoot was pressed
    private long     minShootMs      = 0;      // this auto volley's minimum: no clearing before it
    // Start push (TRANSFER_START_PUSH), once per shoot press
    private boolean  startPushBegun  = false;
    private boolean  startPushDone   = false;
    private double   startPushFrom   = 0;      // transferTicks when it began
    private boolean  startPushDipArmed = false; // the flywheel has been near its target during this push
    private BooleanSupplier flywheelDipped = () -> false;   // see setFlywheelDipSupplier()
    // Last-ball wait (TRANSFER_LAST_WAITS), started again each time the gate reopens
    private boolean  lastPushReleased = false;
    private final ElapsedTime lastWaitTimer = new ElapsedTime();   // time since the wait began
    private final ElapsedTime dipTimer      = new ElapsedTime();   // time since the flywheel was last dipped
    // Clearing after the last ball
    private boolean  clearArmed      = false;  // a ball has been fed and the column hasn't been cleared since
    private boolean  clearing        = false;
    private int      clearPhase      = CLEAR_PUSH;   // PUSH, BACK or REPUSH while clearing
    private final ElapsedTime repushSeenTimer = new ElapsedTime();   // time since a sensor last saw a ball in REPUSH
    private boolean  cleared         = false;  // cleared while shoot is held: gate stays closed until a ball shows

    // State
    private Mode     mode          = Mode.INTAKING;

    // Outputs (also what the simulation reacts to)
    private double  intakePower    = 0;
    private double  transferPower  = 0;
    private boolean transferOpenLoop = false;   // the transfer is in RUN_WITHOUT_ENCODER (TRANSFER_BOOST_OPEN_LOOP)
    private double  gatePosition   = GATE_CLOSED;

    // Servo positions in use: saved on the hub, else the defaults above (loaded in init)
    private final ServoSettings servoSettings = new ServoSettings();
    private double  gateClosed     = GATE_CLOSED;
    private double  gateOpen       = GATE_OPEN;

    // Measured (read each loop in readSensors, for the shooter log and telemetry; jam detection, 2026-12-09)
    private double  intakeTps      = 0;    // intake motor encoder ticks/s (+ = pulling in, same sign as intakePower)
    private double  transferTps    = 0;    // transfer motor encoder ticks/s (+ = up toward the gate)
    private double  transferTicks  = 0;    // transfer motor encoder position (+ = up), for the start push
    private double  intakeAmps     = -1;   // intake motor current; -1 = not read (READ_INTAKE_CURRENT false)

    private final ElapsedTime countTimer = new ElapsedTime();   // time the raw pattern has been stable
    private final ElapsedTime packTimer = new ElapsedTime();    // time the debounced pattern (slots) has been unchanged
    private final ElapsedTime volleyTimer = new ElapsedTime();  // time since this press first reached SHOOTING
    private final ElapsedTime emptyTimer = new ElapsedTime();   // time the count has read empty
    private final ElapsedTime gateOpenTimer = new ElapsedTime(); // time since the gate was last commanded open
    private final ElapsedTime startPushTimer = new ElapsedTime(); // time since the start push began
    private final ElapsedTime clearTimer = new ElapsedTime();    // time into CLEARING
    private final ElapsedTime clearedTimer = new ElapsedTime();  // time since CLEARING ended
    private final ElapsedTime releaseTimer = new ElapsedTime();  // time since shoot was released
    private final ElapsedTime intakeInTimer = new ElapsedTime(); // time since the intake was last commanded from out / stopped to in
    private final ElapsedTime stallTimer = new ElapsedTime();    // time the auto eject stall condition has held
    private final ElapsedTime autoEjectTimer = new ElapsedTime(); // time into the auto eject, then since it ended (cooldown)

    // == standard Methods ===================================
    /** shooterReady: true when the shooter can take a ball (normally ShooterSubsystem::isReady). */
    public IntakeSubsystem(OpMode myOpMode, BooleanSupplier shooterReady) {
        opMode = myOpMode;
        this.shooterReady = shooterReady;
    }

    /** dipped: true while the flywheel is more than START_PUSH_DIP_RPM below its target (ends the start push, holds the last-ball push). */
    public void setFlywheelDipSupplier(BooleanSupplier dipped) {
        flywheelDipped = dipped;
    }

    public void init() {
        servoSettings.load();
        gateClosed = servoSettings.get(ServoSettings.Item.GATE_CLOSED);
        gateOpen   = servoSettings.get(ServoSettings.Item.GATE_OPEN);

        if (!SIMULATE_INTAKE_MOTORS) {
            intake = opMode.hardwareMap.get(DcMotorEx.class, "intake");
            transfer = opMode.hardwareMap.get(DcMotorEx.class, "transfer");
            gate   = opMode.hardwareMap.tryGet(Servo.class, "gate");
            flower = opMode.hardwareMap.get(Servo.class, "flower");

            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            transfer.setDirection(DcMotorSimple.Direction.REVERSE);   // REVERSE: positive power moves balls up toward the gate (confirmed on the robot 2026-11-14)
            transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            // The transfer holds its speed with the encoder (since 2026-12-07; its cable must be plugged in), so it
            // keeps feeding when a ball resists or the battery sags.  The intake runs on plain power: stronger,
            // but its speed drops as the battery sags.
        }

        if (SIMULATE_TRANSFER_SENSORS || SIMULATE_INTAKE_MOTORS) {
            sim = new SimulatedSlots(SIM_PRELOAD);
        } else {
            for (int i = 0; i < SLOT_NAMES.length; i++) {
                slotSensors[i] = opMode.hardwareMap.get(DigitalChannel.class, SLOT_NAMES[i]);
                slotSensors[i].setMode(DigitalChannel.Mode.INPUT);
            }
        }

        readSensors();
        slots = pendingSlots.clone();               // trust the first reading (preload)
        ballCount = countBalls(slots);

        // Motors off and gate closed until the first loop after START (the scheduler doesn't run
        // during init); from then on the mode decides.
        set(0, 0, gateClosed);
        setFlower(FlowerPosition.UP);   // flower UP from init
    }

    @Override
    public void periodic() {
        long profStart = System.nanoTime();
        try {
            periodicInner();
        } finally {
            org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                    org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.INTAKE, profStart);
        }
    }

    private void periodicInner() {
        long readStart = System.nanoTime();
        readSensors();
        org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.IN_READ, readStart);
        updateAutoEject();
        updateMode();
        applyOutputs();
        showTelemetry();
    }

    void showTelemetry() {
        if (SIMULATE_INTAKE_MOTORS) {
            opMode.telemetry.addLine("SIMULATED INTAKE (no hardware)");
        } else if (sim != null) {
            opMode.telemetry.addLine("SIMULATED BALL SENSORS");
        }
        // Balls : 3  [ - X X X ]  INTAKING  PACKED  flwr UP   (UP / DN)
        opMode.telemetry.addData("Balls", "%d  [ %s]  %s%s  flwr %s", ballCount, pattern,
                (autoEjecting ? mode + " +AUTO EJECT" : mode.toString()) + (isInferredFull() ? "(1+4)" : ""),
                isPacked() ? "  PACKED" : "", flowerPosition.shortName);
        if (showPowers) {
            opMode.telemetry.addData("Intake : Transfer : Gate", "%4.2f : %4.2f : %4.2f",
                    intakePower, transferPower, gatePosition);
        }
        if (READ_INTAKE_CURRENT && !SIMULATE_INTAKE_MOTORS) {
            // Intake speed : pwr 1.00  1840 t/s  2.31 A  auto ej 2   (looking for nectar jams)
            opMode.telemetry.addData("Intake speed", "pwr %4.2f  %5.0f t/s  %4.2f A%s",
                    intakePower, intakeTps, intakeAmps,
                    AUTO_EJECT ? String.format("  auto ej %d%s", autoEjectCount, autoEjecting ? " NOW" : "") : "");
        }
    }

    private boolean showPowers = false;

    // == Flower Intake ========================================================

    /** Move the flower servo to UP or DOWN. */
    public void setFlower(FlowerPosition position) {
        flowerPosition = position;
        if (flower != null) flower.setPosition(servoSettings.get(position.setting));
    }

    /** Flower servo DOWN (true) or UP (false). */
    public void setFlowerDown(boolean down) { setFlower(down ? FlowerPosition.DOWN : FlowerPosition.UP); }

    /** DOWN goes UP; UP goes DOWN. */
    public void toggleFlower()       { setFlowerDown(flowerPosition != FlowerPosition.DOWN); }
    public FlowerPosition getFlower() { return flowerPosition; }

    /** Which servo positions are in use, hood included (saved or code defaults), for init telemetry. */
    public String servoStatus() { return servoSettings.status(); }

    /** Also show the motor powers and gate position in telemetry (test opmodes). */
    public void setShowPowers(boolean show) { showPowers = show; }

    /** Read the sensors without running anything else (e.g. to show the preload during init). */
    public void refreshSensors() {
        readSensors();
    }

    // == Requests =============================================================

    public void startShoot() { shootHeld = true; }

    /** A driver's trigger pull (teleop): as startShoot(), and with an empty count it starts a manual clear (CLEAR_BACK). */
    public void startShootManual() {
        shootHeld = true;
        manualPressPending = true;
    }

    public void stopShoot() {
        if (shootHeld) releaseTimer.reset();
        shootHeld = false;
        manualPressPending = false;
        shootIntakeOff = false;
        fedThisPress = false;
        startPushBegun = false;
        startPushDone = false;
        minShootMs = 0;
        cleared = false;
    }

    public void startPass() { passHeld = true; }
    public void stopPass()  { passHeld = false; }

    public void startEject() { ejectHeld = true; }
    public void stopEject()  { ejectHeld = false; }

    // Simulation helpers (do nothing with real sensors).
    public void simAddBall()     { if (sim != null) sim.addBall(); }
    public void simRemoveBall()  { if (sim != null) sim.removeBall(); }
    public boolean isSimulated() { return sim != null; }

    // == Queries ==============================================================

    public Mode     getMode()     { return mode; }
    public int      ballCount()   { return ballCount; }
    /**
     * Four balls: all four sensors see one (at once), or slot1 and slot4 both do and the pattern
     * has held for TRANSFER_PACK_MAX_MS (a middle sensor missed one; see isInferredFull()).
     */
    public boolean  isFull()      { return ballCount == slots.length || isInferredFull(); }
    /** Full by the slot1 + slot4 rule only (not all four sensors see a ball). */
    public boolean  isInferredFull() {
        return ballCount < slots.length && slots[0] && slots[slots.length - 1] && packTimedOut();
    }
    /** The debounced pattern has not changed for TRANSFER_PACK_MAX_MS. */
    private boolean packTimedOut() { return packTimer.milliseconds() >= TRANSFER_PACK_MAX_MS; }
    public boolean  isEmpty()     { return ballCount == 0; }

    /**
     * The balls are stacked at the top with no gaps: from slot4 down it's balls, then only empty
     * slots (e.g. "- - X X").  Empty is not packed.
     */
    public boolean isPacked() {
        if (isEmpty()) return false;
        int i = slots.length - 1;
        while (i >= 0 && slots[i]) i--;     // the stack of balls under the gate
        while (i >= 0 && !slots[i]) i--;    // then nothing below it
        return i < 0;
    }
    /** True while shoot is requested (SPINUP or SHOOTING). */
    public boolean  isShooting()  { return shootHeld; }
    public String   slotPattern() { return pattern; }

    public double getGatePosition() { return gatePosition; }

    // For the shooter log (jam detection data, 2026-12-09)
    public double getIntakePower()    { return intakePower; }
    public double getTransferPower()  { return transferPower; }
    /** Intake motor encoder ticks/s, + = pulling in (0 when simulated). */
    public double getIntakeTps()      { return intakeTps; }
    /** Transfer motor encoder ticks/s, + = up toward the gate (0 when simulated). */
    public double getTransferTps()    { return transferTps; }
    /** Intake motor current in amps; -1 when not read (READ_INTAKE_CURRENT false, or simulated). */
    public double getIntakeAmps()     { return intakeAmps; }
    /** True while an auto eject (stalled intake) is running. */
    public boolean isAutoEjecting()   { return autoEjecting; }

    /** The latest raw (undebounced) sensor pattern as digits, slot1 first, e.g. "1110" (for the log). */
    public String rawPattern() {
        StringBuilder sb = new StringBuilder();
        for (boolean b : pendingSlots) sb.append(b ? '1' : '0');
        return sb.toString();
    }
    /** Auto ejects since this opmode started. */
    public int getAutoEjectCount()    { return autoEjectCount; }

    /**
     * An auto volley is done: the volley has run at least minShootTimeMs since feeding first
     * started, and the column has read empty long enough or we've fed too long.
     */
    private boolean volleyDone(long minShootTimeMs) {
        if (!fedThisPress || volleyTimer.milliseconds() < minShootTimeMs) {
            return false;
        }
        return (isEmpty() && emptyTimer.milliseconds() > SHOT_CLEAR_MS
                        && !clearing && clearedTimer.milliseconds() > CLEAR_SETTLE_MS)
                || volleyTimer.milliseconds() > VOLLEY_TIMEOUT_MS;
    }

    // == Sensors ==============================================================

    private void readSensors() {
        // Motor speeds and position come from the hub bulk read (cheap); current is an extra hub command.
        if (intake != null) {
            intakeTps   = intake.getVelocity();
            transferTps = transfer.getVelocity();
            transferTicks = transfer.getCurrentPosition();
            intakeAmps  = READ_INTAKE_CURRENT ? intake.getCurrent(CurrentUnit.AMPS) : -1;
        }

        boolean[] raw;
        if (sim != null) {
            sim.update(intakePower, transferPower, isGateOpen());
            raw = sim.read();
        } else {
            raw = new boolean[SLOT_NAMES.length];
            for (int i = 0; i < raw.length; i++) {
                raw[i] = slotSensors[i].getState() == BALL_SEEN_STATE;
            }
        }

        boolean changed = !java.util.Arrays.equals(raw, pendingSlots);
        if (changed || pattern.isEmpty()) {   // rebuild the telemetry string only when it changes
            StringBuilder sb = new StringBuilder();
            for (boolean ball : raw) {
                sb.append(ball ? "X " : "- ");
            }
            pattern = sb.toString();
        }

        // Use the pattern once it has held steady, so a ball rolling between sensors doesn't
        // flicker the count or the packed state.
        if (changed) {
            pendingSlots = raw;
            countTimer.reset();
        } else if (countTimer.milliseconds() > (mode == Mode.SHOOTING ? SHOOT_COUNT_DEBOUNCE_MS : COUNT_DEBOUNCE_MS)) {
            if (!java.util.Arrays.equals(slots, raw)) packTimer.reset();
            slots = raw;
            ballCount = countBalls(slots);
        }

        if (!isEmpty()) {
            emptyTimer.reset();
        }
    }

    private static int countBalls(boolean[] seen) {
        int count = 0;
        for (boolean ball : seen) {
            if (ball) count++;
        }
        return count;
    }

    /** The gate is commanded open (nearer its open position than its closed one). */
    public boolean isGateOpen() {
        return Math.abs(gatePosition - gateOpen) < Math.abs(gatePosition - gateClosed);
    }

    // == Auto eject ===========================================================

    /**
     * Start or end an auto eject (see AUTO EJECT in the class comment).  Runs after readSensors() and
     * before updateMode(), on this loop's intake speed and current and the power commanded last loop.
     */
    private void updateAutoEject() {
        if (autoEjecting) {
            // Pass and the driver's own eject take over.  Otherwise it runs AUTO_EJECT_RUN_MS, whatever
            // shoot does (it only reverses the intake, so a volley carries on around it).
            if (passHeld || ejectHeld || autoEjectTimer.milliseconds() >= AUTO_EJECT_RUN_MS) {
                autoEjecting = false;
                autoEjectTimer.reset();   // now the cooldown
                stallTimer.reset();
            }
            return;
        }
        boolean stalled = AUTO_EJECT && intake != null
                // last loop's mode: collecting, spinning up or shooting (not CLEARING, PASS, EJECTING, FULL)
                && (mode == Mode.INTAKING || mode == Mode.SPINUP || mode == Mode.SHOOTING)
                && !passHeld && !ejectHeld && !isFull() && !shootIntakeOff
                && autoEjectTimer.milliseconds() >= AUTO_EJECT_COOLDOWN_MS
                && intakeInTimer.milliseconds() > AUTO_EJECT_START_IGNORE_MS
                && intakePower > AUTO_EJECT_MIN_POWER
                && intakeTps < AUTO_EJECT_MAX_TPS
                && (!READ_INTAKE_CURRENT || intakeAmps > AUTO_EJECT_MIN_AMPS);
        if (!stalled) {
            stallTimer.reset();
        } else if (stallTimer.milliseconds() >= AUTO_EJECT_HOLD_MS) {
            autoEjecting = true;
            autoEjectCount++;
            autoEjectTimer.reset();
            stallTimer.reset();
        }
    }

    // == Mode =================================================================

    /** Pick the mode from the driver's requests and the ball count, highest priority first. */
    private void updateMode() {
        Mode newMode;
        if (shootHeld) {
            // Shoot overrides pass and eject.  Feed only while the shooter is up to speed.
            newMode = shooterReady.getAsBoolean() ? Mode.SHOOTING : Mode.SPINUP;
        } else if (passHeld) {
            newMode = Mode.PASS;
        } else if (ejectHeld) {
            newMode = Mode.EJECTING;
        } else if (isFull()) {
            newMode = Mode.FULL;
        } else {
            newMode = Mode.INTAKING;
        }

        if (newMode == Mode.SHOOTING && !fedThisPress) {
            fedThisPress = true;
            volleyTimer.reset();
        }

        // Clearing after the last ball (see CLEAR_PUSH_MS).  Pass and eject cancel it.
        if (newMode == Mode.PASS || newMode == Mode.EJECTING) {
            clearArmed = false;
            clearing = false;
        } else {
            if (!isEmpty()) cleared = false;
            if (!shootHeld && !isEmpty() && releaseTimer.milliseconds() > CLEAR_DISARM_MS) clearArmed = false;
            if (clearing && clearPhase == CLEAR_PUSH && !isEmpty() && clearTimer.milliseconds() < CLEAR_PUSH_MS) {
                clearing = false;   // a ball showed while still pushing up: carry on feeding it
                clearArmed = true;
            }
            if (!clearing && clearArmed && isEmpty()
                    && (!shootHeld || volleyTimer.milliseconds() >= minShootMs)) {
                clearing = true;
                clearArmed = false;
                clearPhase = CLEAR_PUSH;
                clearTimer.reset();
            }
            // Manual clear (teleop, 2026-12-27, Mr Phil, tested on the robot): a trigger pull with an empty count
            // skips the push and starts at the back-up: a ball floating above the last sensor is pulled back into
            // view and, if a sensor sees it, re-pushed out (CLEAR_REPUSH).  Nothing seen: the cycle ends.
            if (manualPressPending) {
                manualPressPending = false;
                if (shootHeld && !clearing && isEmpty() && shooterReady.getAsBoolean()) {
                    clearing = true;
                    clearArmed = false;
                    clearPhase = CLEAR_BACK;
                    clearTimer.reset();
                }
            }
            if (clearing) advanceClearing(shootHeld);
            if (clearing) {
                newMode = Mode.CLEARING;
            } else if (shootHeld && cleared && isEmpty()) {
                newMode = Mode.SPINUP;   // nothing to feed: gate closed, keep collecting
            }
            if (newMode == Mode.SHOOTING && !isEmpty()) clearArmed = true;
        }
        mode = newMode;
    }

    /** True when any slot sensor sees a ball right now (raw, no debounce). */
    private boolean rawBallSeen() {
        for (boolean b : pendingSlots) if (b) return true;
        return false;
    }

    private void endClearing(boolean shootHeld) {
        clearing = false;
        clearPhase = CLEAR_PUSH;
        cleared = shootHeld;
        clearedTimer.reset();
    }

    /** Clearing phases (see CLEAR_PUSH_MS): PUSH, then BACK, then (a ball seen, shoot held) REPUSH. */
    private void advanceClearing(boolean shootHeld) {
        switch (clearPhase) {
            case CLEAR_PUSH:
                if (clearTimer.milliseconds() >= CLEAR_PUSH_MS) { clearPhase = CLEAR_BACK; clearTimer.reset(); }
                break;
            case CLEAR_BACK:
                if (rawBallSeen()) {
                    if (shootHeld) { clearPhase = CLEAR_REPUSH; clearTimer.reset(); repushSeenTimer.reset(); }
                    else endClearing(shootHeld);
                } else if (clearTimer.milliseconds() >= CLEAR_BACK_MS) {
                    endClearing(shootHeld);
                }
                break;
            default:   // CLEAR_REPUSH
                if (rawBallSeen()) repushSeenTimer.reset();
                if (clearTimer.milliseconds() >= CLEAR_REPUSH_MAX_MS
                        || repushSeenTimer.milliseconds() >= CLEAR_PUSH_MS) endClearing(shootHeld);
                break;
        }
    }

    private void applyOutputs() {
        if (flywheelDipped.getAsBoolean()) dipTimer.reset();
        if (mode != Mode.SHOOTING) {
            lastPushReleased = false;
            lastWaitTimer.reset();
        }
        switch (mode) {
            case SHOOTING:
                // Open the gate first; feed only once it has had GATE_OPEN_LEAD_MS to move.
                // (Restarts whenever the gate was closed last loop, e.g. after a SPINUP dip.)
                if (!isGateOpen()) gateOpenTimer.reset();
                if (gateOpenTimer.milliseconds() < GATE_OPEN_LEAD_MS) {
                    set(0, 0, gateOpen);
                    break;
                }
                // Last balls: full speed so the last one doesn't hang at the gate, and keep it up for a
                // moment after the count reads empty to push it all the way out.  (emptyTimer
                // is reset whenever there's a ball, so a column that was already empty long
                // ago runs at the normal speed.)
                boolean startPush = startPushing();
                boolean lastBalls = ballCount >= 1 && ballCount <= TRANSFER_FAST_BALLS;
                boolean lastPush  = (lastBalls && lastPushReady(startPush))
                        || (isEmpty() && emptyTimer.milliseconds() < TRANSFER_LAST_HOLD_MS);
                if (!lastBalls) lastWaitTimer.reset();
                set(shootIntakeOff ? 0 : INTAKE_POWER,
                        startPush || lastPush ? TRANSFER_LAST_POWER : TRANSFER_MID_POWER, gateOpen);
                break;
            case CLEARING:
                // If a dip had closed the gate, let it open before the push is timed
                if (!isGateOpen()) gateOpenTimer.reset();
                if (gateOpenTimer.milliseconds() < GATE_OPEN_LEAD_MS) {
                    clearTimer.reset();
                    set(0, 0, gateOpen);
                } else if (clearPhase == CLEAR_BACK) {
                    set(0, CLEAR_BACK_POWER, gateOpen, true);
                } else {   // PUSH and REPUSH: forward (V1 full speed, V2 TRANSFER_MID_POWER)
                    set(shootIntakeOff ? 0 : INTAKE_POWER, CLEAR_PUSH_POWER, gateOpen);
                }
                break;
            case SPINUP:
                // Keep collecting while we wait for the shooter, as INTAKING does (gate closed),
                // unless full, or in a transfer-only volley (nothing new may be taken in).
                if (isFull() || shootIntakeOff) set(0, 0, gateClosed);
                else                            intakingOutputs();
                break;
            case PASS:
                set(INTAKE_EJECT_POWER, TRANSFER_EJECT_POWER, gateClosed);
                break;
            case EJECTING:
                set(INTAKE_REJECT_POWER, TRANSFER_HOLD_POWER, gateClosed);
                break;
            case FULL:
                set(INTAKE_HOLD_POWER, TRANSFER_PACKED_POWER, gateClosed);
                break;
            case INTAKING:
            default:
                intakingOutputs();
                break;
        }
    }

    /**
     * True while the volley's start push (TRANSFER_START_PUSH) should run; call it only when SHOOTING is about to
     * feed.  The first call of a shoot press starts it.  If a dip closes the gate during the push, it carries on
     * afterwards only if START_PUSH_MAX_MS hasn't run out.  A flywheel dip counts only once the speed has been near
     * its target during the push: SHOOTING can start with it up to 200 RPM low, before any ball has hit it.
     */
    private boolean startPushing() {
        if (!TRANSFER_START_PUSH || startPushDone) return false;
        if (!startPushBegun) {
            startPushBegun = true;
            startPushFrom = transferTicks;
            startPushDipArmed = false;
            startPushTimer.reset();
        }
        boolean dipped = flywheelDipped.getAsBoolean();
        if (!dipped) startPushDipArmed = true;
        startPushDone = transferTicks - startPushFrom >= START_PUSH_TICKS
                || (dipped && startPushDipArmed)
                || startPushTimer.milliseconds() >= START_PUSH_MAX_MS;
        return !startPushDone;
    }

    /**
     * True once the last balls may be pushed at full speed (TRANSFER_LAST_WAITS); call it only while SHOOTING is
     * feeding with TRANSFER_FAST_BALLS or fewer left.  The wait begins after the start push.  Once released it stays
     * released until the gate closes, so the ball's own hit on the flywheel doesn't cut its push short.
     */
    private boolean lastPushReady(boolean startPush) {
        if (!TRANSFER_LAST_WAITS || lastPushReleased) return true;
        if (startPush) {
            lastWaitTimer.reset();
            return false;   // the start push is already at full speed
        }
        double waited = lastWaitTimer.milliseconds();
        lastPushReleased = waited >= LAST_WAIT_MAX_MS
                || (waited >= LAST_WAIT_STEADY_MS && dipTimer.milliseconds() >= LAST_WAIT_STEADY_MS);
        return lastPushReleased;
    }

    /** INTAKING (also SPINUP while not full): intake in, gate closed. */
    private void intakingOutputs() {
        // Move balls up until they're stacked under the gate, then ease off so the
        // transfer doesn't stall against the closed gate.  Also ease off once the pattern hasn't
        // changed for TRANSFER_PACK_MAX_MS, in case a sensor missed a ball and it never reads packed.
        double transferPower = isEmpty()                      ? TRANSFER_EMPTY_POWER
                             : isPacked() || packTimedOut()   ? TRANSFER_PACKED_POWER
                             :                                  TRANSFER_POWER;
        set(INTAKE_POWER, transferPower, gateClosed);
    }

    private void set(double intakePower, double transferPower, double gatePosition) {
        set(intakePower, transferPower, gatePosition, transferPower >= TRANSFER_LAST_POWER);
    }

    /** openLoop: run the transfer on plain power (TRANSFER_BOOST_OPEN_LOOP permitting) instead of its speed loop. */
    private void set(double intakePower, double transferPower, double gatePosition, boolean openLoop) {
        // Auto eject: only the intake is reversed; the gate and transfer stay as the mode set them.
        if (autoEjecting) intakePower = INTAKE_REJECT_POWER;
        // Auto eject: the intake is starting to pull in (from stopped or out, e.g. after an eject), so
        // the stall check waits AUTO_EJECT_START_IGNORE_MS while it spins up.
        if (intakePower > AUTO_EJECT_MIN_POWER && this.intakePower <= AUTO_EJECT_MIN_POWER) intakeInTimer.reset();
        this.intakePower  = intakePower;
        this.transferPower = transferPower;
        this.gatePosition = gatePosition;
        long outStart = System.nanoTime();
        if (intake != null)   intake.setPower(intakePower);
        if (transfer != null) {
            boolean open = TRANSFER_BOOST_OPEN_LOOP && openLoop;
            if (open != transferOpenLoop) {   // a mode change is a hub command: only when it changes
                transfer.setMode(open ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER);
                transferOpenLoop = open;
            }
            transfer.setPower(transferPower);
        }
        if (gate != null) gate.setPosition(gatePosition);
        org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.IN_OUT, outStart);
    }

    // == Command methods  ==========================================
    // These don't require the subsystem, so holding shoot and pass together doesn't cancel one
    // of them; updateMode() picks the winner.

    /**
     * Wait until full (intaking is always on), for auto.  Gives up after timeoutMs (and auto moves
     * on with whatever it has); 0 = no timeout (waits for full, however long that takes).
     */
    public Command intakeUntilFullCommand(long timeoutMs) {
        Command wait = new WaitUntilCommand(this::isFull);
        return timeoutMs > 0 ? wait.withTimeout(timeoutMs) : wait;
    }

    /** Fire every ball in one volley (auto); finishes when the last one has left. */
    public Command shootAllCommand() {
        return shootAllCommand(0);
    }

    /**
     * Same, but the volley lasts at least minShootTimeMs from when feeding first starts (the
     * intake and transfer keep running, with the gate open), even if the column reads empty.  Gives
     * pollen released from the flower time to reach the transfer and be shot.  The usual end
     * conditions (empty for SHOT_CLEAR_MS, or VOLLEY_TIMEOUT_MS) still apply after that.
     */
    public Command shootAllCommand(long minShootTimeMs) {
        return shootAllCommand(minShootTimeMs, false);
    }

    /**
     * Fire only the balls already in the transfer (auto): the intake stays off from the moment
     * feeding starts until the volley is done, so nothing new is taken in.  Finishes when the last
     * one has left (the count can only fall, so it always finishes).
     */
    public Command shootTransferOnlyCommand() {
        return shootAllCommand(0, true);
    }

    private Command shootAllCommand(long minShootTimeMs, boolean intakeOff) {
        // Shoot is released in isFinished as well as in end(): SolversLib 0.3.6's withTimeout()
        // (a ParallelRaceGroup) never calls end() on a command that finished by itself, so
        // relying on end() left shoot held after every auto volley (intake stuck in SPINUP).
        return new FunctionalCommand(
                () -> {
                    startShoot();
                    shootIntakeOff = intakeOff;
                    minShootMs = minShootTimeMs;
                },
                () -> {},
                interrupted -> stopShoot(),
                () -> {
                    if (!volleyDone(minShootTimeMs)) return false;
                    stopShoot();
                    return true;
                });
    }

    /** Fire while scheduled (e.g. while a button is held). */
    public Command shootWhileHeldCommand() {
        return new StartEndCommand(this::startShootManual, this::stopShoot);
    }

    /** Intake out while scheduled; the transfer holds its balls. */
    public Command ejectCommand() {
        return new StartEndCommand(this::startEject, this::stopEject);
    }

    /** Pass: every ball out the intake (intake and transfer reversed) while scheduled. */
    /** Flip the flower between UP and DOWN (bind with whenPressed). */
    public Command toggleFlowerCommand() {
        return new InstantCommand(this::toggleFlower);
    }

    /** Flower UP (auto); ends FLOWER_MOVE_MS later, once the servo has had time to get there. */
    public Command flowerUpCommand() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> setFlowerDown(false)), new WaitCommand(FLOWER_MOVE_MS));
    }

    /** Flower DOWN (auto); ends FLOWER_MOVE_MS later, once the servo has had time to get there. */
    public Command flowerDownCommand() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> setFlowerDown(true)), new WaitCommand(FLOWER_MOVE_MS));
    }

    public Command passCommand() {
        return new StartEndCommand(this::startPass, this::stopPass);
    }
}
