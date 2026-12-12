/*******************************************************************************
 *
 * File        : AutoBuilder.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Builds an autonomous routine from a catalog choice (PathPlanner .auto, configured
 *               sequence, single path) with ALL the pre-match checks. Used by the competition
 *               autonomous, AutoSequence (tests) and the verification tool.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.LyonLib.FIRST.trajectory.NamedActions;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.control.GoToPoseController;
import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.LyonLib.FIRST.safety.SafetyMonitor;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.FtcTrajectory;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.MecanumTrajectoryFollower;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.PathFollowRunner;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.PathPlannerAuto;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.PoseTrajectoryGenerator;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceCatalog;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;
import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceSpec;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.safety.SafetyKit;
import org.firstinspires.ftc.LyonLib.FTC.trajectory.FtcTrajectoryAssets;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Single construction point of an autonomous routine, so that the match OpMode, the test OpMode and the
 * "Tool - Verifier autos et chemins" apply EXACTLY the same checks: a routine that passes the tool in the pits
 * passes the INIT of the match.
 *
 * <p>Checks: steps resolvable (paths present, named commands known), CRC of every export (stale file refused),
 * PathPlanner geometry equal to the robot's (+/- 2 mm), mecanum flag, chaining of consecutive moves, and power
 * feasibility of EVERY move at the battery voltage under load (PathFollowRunner.powerCheck).</p>
 *
 * <p>C1: with {@code competition = true}, every check that does not make the routine impossible to run (stale CRC,
 * geometry, mecanum flag, chaining, power) becomes a WARNING in {@link Built#warnings} instead of a refusal: the routine
 * still runs and the warnings are displayed at INIT. Only a missing file, an unknown named command or an unreadable
 * routine still prevents it (there is nothing to run).</p>
 */
public final class AutoBuilder
{
    /** Routine ready to run (or the reason why it is not). */
    public static final class Built
    {
        public SequenceCatalog.Entry entry;
        public SequenceRunner seq;
        public SafetyMonitor safety;
        public Pose2d startPose = new Pose2d();
        public String problem;                       // null = built (it can run)
        public final List<String> notes = new ArrayList<>();
        /** C1 (competition): problems that would refuse a test run but are only displayed in a match. */
        public final List<String> warnings = new ArrayList<>();
    }

    private final HardwareMap hw;
    private final RobotConfig cfg;
    private final RealtimeLogger log;
    private final boolean competition;
    public final double lever;

    /** @param competition true: start battery judged against the UNDER-LOAD threshold (a match is not refused for 11.9 V) */
    public AutoBuilder(HardwareMap hw, RobotConfig cfg, RealtimeLogger log, boolean competition)
    {
        this.hw = hw; this.cfg = cfg; this.log = log; this.competition = competition;
        this.lever = (cfg.trackWidth + cfg.wheelBase) / 2.0;
    }

    /** PathPlanner autos, then configured sequences, then single paths. */
    public List<SequenceCatalog.Entry> catalog()
    {
        return SequenceCatalog.build(FtcTrajectoryAssets.listAutos(hw), cfg.autoSequences, FtcTrajectoryAssets.listPaths(hw));
    }

    /** Steps of a catalog choice. */
    public List<SequenceSpec.Item> items(SequenceCatalog.Entry e) throws IOException
    {
        switch (e.kind)
        {
            case AUTO:
            {
                PathPlannerAuto.Result r = PathPlannerAuto.parse(FtcTrajectoryAssets.loadAutoText(hw, e.label));
                log.event("Auto", "autonome " + e.label + " (PathPlanner " + r.version + ") depuis " + FtcTrajectoryAssets.lastSource());
                return r.items;
            }
            case SEQUENCE:
                return SequenceSpec.parse(e.steps);
            default:
            {
                List<SequenceSpec.Item> one = new ArrayList<>();
                one.add(new SequenceSpec.Item(SequenceSpec.Type.PATH, e.label, new double[0]));
                return one;
            }
        }
    }

    /** Path loaded (CRC checked by FtcTrajectoryAssets) and geometry check against the robot. */
    private List<String> pending; // C1: warnings of the routine being built (competition only)

    /** Throws in test mode; records a warning in competition mode (C1). */
    private void fail(String why) throws IOException
    {
        if (competition && pending != null) pending.add(why);
        else throw new IOException(why);
    }

    public FtcTrajectory loadPath(String name) throws IOException
    {
        FtcTrajectory traj = FtcTrajectoryAssets.load(hw, name, competition ? pending : null);
        if (!traj.isMecanum()) fail("'" + name + "' : trajectoire non mecanum (cocher Mecanum dans les reglages PathPlanner)");
        double[] w = traj.getWheels();
        if (w != null)
            for (int i = 0; i < 4; i++)
                if (Math.abs(Math.abs(w[2 * i]) - cfg.wheelBase / 2) > 0.002 || Math.abs(Math.abs(w[2 * i + 1]) - cfg.trackWidth / 2) > 0.002)
                {
                    fail(String.format(Locale.ROOT, "'%s' : modules PathPlanner (%.4f ; %.4f) != robot (+-%.4f ; +-%.4f) : corriger les reglages robot de PathPlanner (X = empattement/2, Y = voie/2) et reexporter",
                            name, w[2 * i], w[2 * i + 1], cfg.wheelBase / 2, cfg.trackWidth / 2));
                    break;
                }
        log.event("Auto", "chemin " + name + " depuis " + FtcTrajectoryAssets.lastSource() + " | path_crc32 " + traj.header("path_crc32"));
        return traj;
    }

    /** Runner with the configured settings (identical for paths and GOTO). */
    public PathFollowRunner makeRunner(FtcTrajectory traj, SafetyMonitor safety)
    {
        MecanumTrajectoryFollower.Settings fs = new MecanumTrajectoryFollower.Settings();
        fs.kPxy = cfg.followKPxy; fs.strafeGain = cfg.followStrafeGain; fs.kPtheta = cfg.followKPtheta; fs.maxWheelSpeed = cfg.followMaxWheelSpeed;
        fs.kS = cfg.ffKS; fs.kV = cfg.ffKV; fs.kA = cfg.ffKA; fs.nominalVoltage = cfg.nominalVoltage; fs.lever = lever;
        GoToPoseController.Settings gs = new GoToPoseController.Settings();
        gs.vMax = cfg.gotoMaxSpeed; gs.aMax = cfg.gotoMaxAccel; gs.omegaMax = cfg.gotoMaxOmega; gs.alphaMax = cfg.gotoMaxAngularAccel;
        gs.kP = cfg.distanceKP; gs.kI = cfg.distanceKI; gs.kD = cfg.distanceKD; gs.kPh = cfg.headingKP; gs.kDh = cfg.headingKD;
        gs.frictionDistance = cfg.gotoStaticFrictionDistance;
        gs.vFriction = cfg.gotoStaticFrictionFraction * cfg.maxLinearSpeed;
        gs.omegaFriction = cfg.gotoStaticFrictionFraction * cfg.maxAngularSpeed;
        gs.tolPos = cfg.gotoTolPosition; gs.tolHeading = cfg.gotoTolHeadingRad; gs.settleTime = cfg.gotoSettleTime; gs.timeout = cfg.gotoTimeout;
        PathFollowRunner.Settings rs = new PathFollowRunner.Settings();
        rs.alpha = cfg.followTimeScale; rs.maxPositionError = cfg.followMaxPositionError; rs.maxHeadingError = cfg.followMaxHeadingErrorRad;
        rs.powerCap = cfg.safetyTestMaxPower; rs.batteryMin = competition ? cfg.followBatteryMinUnderLoadV : cfg.safetyBatteryMinRun;
        rs.powerMargin = cfg.followPowerMargin; rs.planningBattery = cfg.followPlanningBatteryV;
        rs.accelFilterS = cfg.followAccelFilterS; rs.maxAccel = cfg.followMaxAccel; rs.maxAlpha = cfg.followMaxAlpha;
        return new PathFollowRunner(traj, new MecanumTrajectoryFollower(fs), new GoToPoseController(gs), safety, rs, log);
    }

    /** Builds and checks (chaining, geometry, CRC, feasibility of EVERY move at the voltage under load). */
    public Built build(SequenceCatalog.Entry e)
    {
        Built b = new Built();
        b.entry = e;
        final SafetyMonitor safety = SafetyKit.monitor(cfg, log);
        safety.getLimits().batteryMinRunV = cfg.followBatteryMinUnderLoadV; // chute normale sous charge
        b.safety = safety;
        SequenceRunner seq = new SequenceRunner(traj -> makeRunner(traj, safety), log, 0.002, Math.toRadians(0.5));
        final PoseTrajectoryGenerator.Limits gl = new PoseTrajectoryGenerator.Limits();
        gl.maxSpeed = cfg.genMaxSpeed; gl.maxAccel = cfg.genMaxAccel; gl.maxOmega = cfg.genMaxOmegaRad; gl.maxAlpha = cfg.genMaxAlphaRad;
        seq.setGotoPlanner((from, to) -> PoseTrajectoryGenerator.generateFeasible(from, to, gl,
                t -> makeRunner(t, safety).powerCheck(cfg.followPlanningBatteryV)));
        b.seq = seq;
        if (competition)
        {
            safety.getLimits().reportOnly = true;   // C1: never stop the robot during a match
            seq.setContinueOnFailure(true);         // C1: a failed step does not cancel the rest of the routine
        }
        pending = b.warnings;
        try
        {
            SequenceSpec.build(items(e), seq, this::loadPath, NamedActions::resolve);
            String chain = seq.checkChain();
            if (chain != null) fail(chain);
            for (SequenceRunner.Step s : seq.getSteps())
                if (s.path != null)
                {
                    String p = s.path.powerCheck(cfg.followPlanningBatteryV);
                    if (p != null) fail("'" + s.name + "' : " + p);
                    b.notes.add(String.format(Locale.ROOT, "%s : %.1f s, roue %.2f / %.2f m/s", s.name, s.path.getTrajectory().getTotalTime() / cfg.followTimeScale,
                            s.path.pathPeakWheelSpeed(), s.path.maxFeasibleWheelSpeed()));
                }
                else b.notes.add(s.name);
            b.startPose = seq.getStartPose();
        }
        catch (Exception ex)
        {
            b.problem = ex.getMessage() == null ? ex.toString() : ex.getMessage();
        }
        pending = null;
        log.event("Auto", "choix : " + e.display() + (b.problem == null ? " | OK" : " | " + b.problem));
        for (String w : b.warnings) log.event("Warning", "Auto : " + w);
        return b;
    }

    /** Planned total duration (paths at the time scale + waits), without GO_TO_POSE. */
    public static double plannedDuration(Built b, double alpha)
    {
        double t = 0;
        if (b.seq == null) return 0;
        for (SequenceRunner.Step s : b.seq.getSteps())
            if (s.path != null) t += s.path.getTrajectory().getTotalTime() / alpha;
        return t;
    }
}
