/*******************************************************************************
 *
 * File        : SequenceRunner.java (v2.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Chained autonomous routine: a list of steps (PathPlanner FTC paths, trajectories generated
 *               on the fly to a target pose, waits, mechanism actions) executed in order, each move ending
 *               with a precise stop (GO_TO_POSE).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Execution engine of an autonomous routine. Built by {@link SequenceSpec} (text or PathPlanner .auto), driven by
 * the OpMode exactly like a single {@link PathFollowRunner}: call {@link #step} every loop and apply the powers.
 *
 * <h2>Rules</h2>
 * <ul>
 *   <li>Only ONE re-localization, at the start pose (START, otherwise the start of the FIRST move); never between
 *       steps. Re-localizing in the middle would hide the odometry drift instead of measuring it.</li>
 *   <li>Each path must start where the previous move ends (2 mm, 0.5 deg): checked at init ({@link #checkChain}).
 *       A GOTO always starts from the end of the previous move (by construction).</li>
 *   <li>A move ending in TIMEOUT, a safety trip or an operator input stops the WHOLE sequence: continuing from an
 *       unknown position would be dangerous.</li>
 *   <li>During an action or a wait the motors are at zero and any operator input stops the sequence.</li>
 * </ul>
 *
 * <h2>"Control" runner vs "live" runner</h2>
 * At build time each move gets a runner used for the CHECKS (chain, power feasibility) on the PLANNED trajectory.
 * At run time: a PATH reuses it the first time and gets a fresh one for later laps (a runner holds state); a GOTO is
 * RE-PLANNED from the ACTUAL pose, so the small residual error of the previous move is not carried over.
 *
 * <p>G1: each step carries a LAP number (0 = outside the loop) for REPEAT; results are suffixed "#lap".</p>
 */
public final class SequenceRunner
{
    /** Sequence state. */
    public enum Phase { READY, RUNNING, DONE, STOPPED }
    /** Step kind (WAIT is an ACTION, see {@link #waitSeconds}). */
    public enum Kind { PATH, GOTO, ACTION }

    /** Non-driving action (mechanism, wait). update() returns true when it is finished. */
    public interface Action
    {
        String name();
        void start(double now);
        boolean update(double now);
    }

    /** Creates one PathFollowRunner per move (same settings, same SafetyMonitor). */
    public interface RunnerFactory
    {
        PathFollowRunner make(FtcTrajectory traj);
    }

    /** G1: on-the-fly generation of a trajectory 'from' -&gt; 'to' (must be feasible). */
    public interface GotoPlanner
    {
        FtcTrajectory plan(Pose2d from, Pose2d to) throws IOException;
    }

    /** One step of the sequence. */
    public static final class Step
    {
        public final String name;
        public final Kind kind;
        public final int lap;               // G1: 0 = outside the loop, 1..n = lap
        public final PathFollowRunner path; // PATH and GOTO: CONTROL runner (planned); null otherwise
        public final Action action;         // ACTION; null otherwise
        public final Pose2d target;         // GOTO: target pose
        final FtcTrajectory traj;           // PATH: trajectory (shared between laps)
        PathFollowRunner live;              // runner actually executed
        boolean templateUsed;               // control runner already consumed by a lap

        private Step(String name, Kind kind, int lap, PathFollowRunner path, FtcTrajectory traj, Action action, Pose2d target)
        {
            this.name = name; this.kind = kind; this.lap = lap; this.path = path; this.traj = traj; this.action = action;
            this.target = target;
        }

        public boolean isMotion() { return kind == Kind.PATH || kind == Kind.GOTO; }
    }

    /** Result of one move, for the campaign report (reports/campagne.csv). */
    public static final class PathResult
    {
        public String name, result;
        public int lap;
        public double durationS, maxErrMm, maxCrossMm, maxHeadingDeg, finalMm, finalDeg;
        public double endX, endY, endHeadingDeg; // estimated pose at the end (EP3: arrival dispersion)
    }

    /** WAIT step: an action that finishes after s seconds. */
    public static Action waitSeconds(final double s)
    {
        return new Action()
        {
            private double t0;
            public String name() { return String.format(Locale.ROOT, "WAIT %.2f", s); }
            public void start(double now) { t0 = now; }
            public boolean update(double now) { return now - t0 >= s; }
        };
    }

    private final List<Step> steps = new ArrayList<>();
    private final RunnerFactory factory;
    private final RealtimeLogger log;
    private final List<PathResult> results = new ArrayList<>();
    private GotoPlanner planner;
    private Phase phase = Phase.READY;
    private int index = -1, currentLap = 0, lapCount = 0;
    private String msg = "pret";
    private final double tolPos, tolHeading;
    private Pose2d startPose = null;     // explicit START
    private Pose2d plannedEnd = null;    // planned end of the last move added
    private int addLap = 0;              // lap assigned to the steps being added

    /** @param tolPos chaining tolerance (m) @param tolHeading chaining tolerance (rad) */
    public SequenceRunner(RunnerFactory factory, RealtimeLogger log, double tolPos, double tolHeading)
    {
        this.factory = factory; this.log = log; this.tolPos = tolPos; this.tolHeading = tolHeading;
    }

    public SequenceRunner setGotoPlanner(GotoPlanner p) { this.planner = p; return this; }

    /** G1: explicit start pose (required if the first move is a GOTO). */
    public SequenceRunner setStartPose(Pose2d p) { startPose = p.copy(); if (plannedEnd == null) plannedEnd = p.copy(); return this; }

    /** G1: lap number of the steps added next (0 = outside the loop). */
    public SequenceRunner setLap(int lap) { addLap = lap; lapCount = Math.max(lapCount, lap); return this; }

    /** Adds a PathPlanner path step. */
    public SequenceRunner addPath(String name, FtcTrajectory traj)
    {
        PathFollowRunner r = factory.make(traj);
        steps.add(new Step(name, Kind.PATH, addLap, r, traj, null, null));
        plannedEnd = r.getEndPose();
        return this;
    }

    /** G1: move generated on the fly to 'target'. Its control runner starts from the planned end of the previous move. */
    public SequenceRunner addGoto(String name, Pose2d target) throws IOException
    {
        if (planner == null) throw new IOException("GOTO : pas de generateur de trajectoire configure");
        if (plannedEnd == null) throw new IOException("GOTO '" + name + "' sans pose de depart : commencer la sequence par START x y cap ou par un chemin");
        PathFollowRunner r = factory.make(planner.plan(plannedEnd, target));
        steps.add(new Step(name, Kind.GOTO, addLap, r, null, null, target.copy()));
        plannedEnd = target.copy();
        return this;
    }

    /** Adds a non-driving action (named command or wait). */
    public SequenceRunner addAction(Action a)
    {
        steps.add(new Step(a.name(), Kind.ACTION, addLap, null, null, a, null));
        return this;
    }

    /** @return null if consecutive moves are chained within tolerance, otherwise the reason. */
    public String checkChain()
    {
        if (firstPath() == null) return "la sequence ne contient aucun deplacement";
        Pose2d prev = startPose;
        for (Step s : steps)
        {
            if (!s.isMotion()) continue;
            if (prev != null)
            {
                Pose2d b = s.path.getStartPose();
                double dp = Math.hypot(prev.xMeters - b.xMeters, prev.yMeters - b.yMeters);
                double dh = Math.abs(FtcTrajectory.angleDiff(prev.headingRadians, b.headingRadians));
                if (dp > tolPos || dh > tolHeading)
                    return String.format(Locale.ROOT, "'%s' commence a %.1f mm / %.2f deg de la fin de l'etape precedente : corriger dans PathPlanner (le depart doit etre l'arrivee du precedent)",
                            s.name, dp * 1000, Math.toDegrees(dh));
            }
            prev = s.path.getEndPose();
        }
        return null;
    }

    /** Pre-start checks: chaining, robot on the start pose, power feasibility of EVERY move. */
    public String precheck(Pose2d pose, double battery, boolean sensorOk)
    {
        String c = checkChain();
        if (c != null) return c;
        String first = firstPath().precheck(pose, battery, sensorOk);
        if (first != null) return first;
        for (Step s : steps)
            if (s.isMotion())
            {
                String p = s.path.powerCheck(battery);
                if (p != null) return "'" + s.name + "' : " + p;
            }
        return null;
    }

    /** Control runner of the first move. */
    public PathFollowRunner firstPath()
    {
        for (Step s : steps) if (s.isMotion()) return s.path;
        return null;
    }

    /** G1: re-localization pose (START if given, otherwise the start of the first move). */
    public Pose2d getStartPose()
    {
        if (startPose != null) return startPose.copy();
        PathFollowRunner f = firstPath();
        return f == null ? new Pose2d() : f.getStartPose();
    }

    /** Starts the sequence at step 0. */
    public void start(double now, Pose2d pose)
    {
        phase = Phase.RUNNING;
        index = 0;
        currentLap = -1;
        begin(now, pose);
    }

    /** Starts step {@code index}. */
    private void begin(double now, Pose2d pose)
    {
        Step s = steps.get(index);
        if (s.lap != currentLap)
        {
            currentLap = s.lap;
            if (s.lap > 0) log.event("Sequence", String.format(Locale.ROOT, "TOUR %d/%d", s.lap, lapCount));
        }
        msg = (s.lap > 0 ? "tour " + s.lap + "/" + lapCount + " - " : "") + "etape " + (index + 1) + "/" + steps.size() + " : " + s.name;
        log.event("Sequence", "debut " + msg);
        switch (s.kind)
        {
            case PATH:
                s.live = s.templateUsed ? factory.make(s.traj) : s.path;
                s.templateUsed = true;
                s.live.start(now, pose);
                break;
            case GOTO:
                try
                {
                    s.live = factory.make(planner.plan(pose, s.target)); // on the fly, from the ACTUAL pose
                }
                catch (IOException e)
                {
                    s.live = null;
                    stop("GOTO '" + s.name + "' impossible : " + e.getMessage());
                    if (skipToNext) { skipToNext = false; advance(now, pose); } // C1: skip the impossible GOTO
                    return;
                }
                s.live.start(now, pose);
                break;
            case ACTION:
                s.action.start(now);
                break;
        }
    }

    /** One loop; same contract as {@link PathFollowRunner#step}. @return powers FL, FR, RL, RR */
    public double[] step(double now, Pose2d pose, double battery, boolean anyInput, boolean sensorOk, double loopMs)
    {
        double[] p = new double[4];
        if (phase != Phase.RUNNING) return p;
        Step s = steps.get(index);
        boolean finished;
        if (s.isMotion())
        {
            PathFollowRunner r = s.live;
            p = r.step(now, pose, battery, anyInput, sensorOk, loopMs);
            PathFollowRunner.Phase ph = r.getPhase();
            if (ph == PathFollowRunner.Phase.STOPPED || (ph == PathFollowRunner.Phase.DONE && !r.isArrived()))
            {
                record(s, pose);
                stop("'" + s.name + "' : " + r.getMessage());
                if (!skipToNext) return new double[4];
            }
            finished = ph == PathFollowRunner.Phase.DONE || ph == PathFollowRunner.Phase.STOPPED;
            if (finished && !skipToNext) record(s, pose); // a failed step was already recorded above
        }
        else
        {
            if (anyInput && !continueOnFailure) { stop("ARRET MANETTE pendant " + s.name); return p; }
            finished = s.action.update(now);
        }
        if (skipToNext) { skipToNext = false; finished = true; p = new double[4]; }
        if (finished) advance(now, pose);
        log.logInt("Sequence/Step", index);
        log.logInt("Sequence/Lap", currentLap);
        log.log("Sequence/Phase", phase.name());
        return phase == Phase.STOPPED ? new double[4] : p;
    }

    /** Goes to the next step, or ends the sequence after the last one. */
    private void advance(double now, Pose2d pose)
    {
        index++;
        if (index >= steps.size())
        {
            phase = Phase.DONE;
            msg = "SEQUENCE TERMINEE (" + results.size() + " deplacement(s)" + (lapCount > 0 ? ", " + lapCount + " tour(s)" : "")
                    + (warnings.isEmpty() ? "" : ", " + warnings.size() + " avertissement(s)") + ")";
            log.event("Sequence", msg);
        }
        else begin(now, pose);
    }

    // ---- C1: competition mode (continue after a failed step) ----
    private boolean skipToNext = false;
    private boolean continueOnFailure = false;
    private final List<String> warnings = new ArrayList<>();

    /**
     * C1: when true, a move that ends in TIMEOUT or STOPPED, a GOTO that cannot be planned, or an operator input during
     * an action no longer stops the sequence: the problem is recorded as a warning and the NEXT step starts. Used by the
     * competition autonomous, where stopping means losing every remaining point. The next move starts from the ACTUAL
     * pose (GOTO) or follows its path with the follower correcting the residual error (PATH).
     */
    public void setContinueOnFailure(boolean c) { continueOnFailure = c; }

    /** C1: warnings recorded in continue-on-failure mode, oldest first. */
    public List<String> getWarnings() { return warnings; }

    private void warn(String w)
    {
        warnings.add(w);
        log.event("Warning", "Sequence : " + w);
        log.log("Sequence/Warning", w);
    }

    private void stop(String why)
    {
        if (continueOnFailure && phase == Phase.RUNNING)
        {
            // C1: never stop in competition mode; skipped step recorded and the sequence goes on at the next step
            warn(why + " -> etape suivante");
            skipToNext = true;
            return;
        }
        phase = Phase.STOPPED;
        msg = "ARRET : " + why;
        log.event("Sequence", msg);
    }

    /** Stores the result of a finished move. */
    private void record(Step s, Pose2d pose)
    {
        PathFollowRunner r = s.live;
        PathResult pr = new PathResult();
        pr.name = s.lap > 0 ? s.name + " #" + s.lap : s.name;
        pr.lap = s.lap;
        pr.result = r.getPhase() == PathFollowRunner.Phase.STOPPED ? "ARRET" : r.isArrived() ? "ARRIVE" : "EXPIRATION";
        pr.durationS = r.getDuration();
        pr.maxErrMm = r.getMaxPositionError() * 1000;
        pr.maxCrossMm = r.getMaxCrossTrack() * 1000;
        pr.maxHeadingDeg = Math.toDegrees(r.getMaxHeadingError());
        pr.finalMm = r.getGoTo().getDistance() * 1000;
        pr.finalDeg = Math.toDegrees(r.getGoTo().getHeadingError());
        pr.endX = pose.xMeters; pr.endY = pose.yMeters; pr.endHeadingDeg = Math.toDegrees(pose.headingRadians);
        results.add(pr);
    }

    public Phase getPhase() { return phase; }
    public String getMessage() { return msg; }
    public List<PathResult> getResults() { return results; }
    public List<Step> getSteps() { return steps; }
    public int getIndex() { return index; }
    public int getLap() { return currentLap; }
    public int getLapCount() { return lapCount; }
    /** Runner currently executing (null outside a move). */
    public PathFollowRunner getLive() { return phase == Phase.RUNNING && index >= 0 && steps.get(index).isMotion() ? steps.get(index).live : null; }
}
