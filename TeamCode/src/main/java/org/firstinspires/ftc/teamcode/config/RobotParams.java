/*******************************************************************************
 *
 * File        : RobotParams.java (v2.8)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Registry of EVERY setting of the base, backed by the single
 *               file /sdcard/FIRST/lyonlib/robot.properties.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.LyonLib.FIRST.config.Param.BooleanParam;
import org.firstinspires.ftc.LyonLib.FIRST.config.Param.DoubleParam;
import org.firstinspires.ftc.LyonLib.FIRST.config.Param.IntParam;
import org.firstinspires.ftc.LyonLib.FIRST.config.Param.TextParam;
import org.firstinspires.ftc.LyonLib.FIRST.config.ParamStore;

import java.io.File;

/**
 * The ONLY place where setting values exist in the code: as compiled DEFAULTS,
 * used when the file is absent or a key is missing/invalid. Runtime code never
 * reads this class directly: it reads the immutable {@link RobotConfig} snapshot.
 *
 * <p>Origin of the defaults: at T2 every default was the value of the former
 * DrivetrainConstants (version provided by the project lead), proven bit-for-bit by a
 * NeutralityTest (historical, no longer in pc_tests). Since then, defaults measured on robot
 * 5553 (calibration sessions S1-S4, F-campaign) replaced some of them; the robot always uses
 * robot.properties, the defaults only fill missing keys.
 *
 * <p>Parameters tagged "[RESERVE Tx]" are not read by the code yet: they are kept
 * because they were requested in the file (thresholds) and will be consumed by
 * task Tx. ConfigCheck lists them separately.
 *
 * <p>Vocabulary: FORWARD_POD = forwardPod = "Forward" ; STRAF_POD = strafPod = "Straf".
 * No Android / FTC SDK import: testable on a PC.
 */
public final class RobotParams
{
    public static final String DEFAULT_DIR = "/sdcard/FIRST/lyonlib";
    public static final String FILE_NAME = "robot.properties";
    public static final int SCHEMA_VERSION = 1;
    public static final String RESERVED = "[RESERVE";

    // ---- Former DrivetrainConstants values, same expressions (neutrality) ----
    static final double LEGACY_WHEEL_RADIUS = 0.052;
    static final double LEGACY_WHEEL_CIRCUMFERENCE = 2.0 * Math.PI * LEGACY_WHEEL_RADIUS;
    static final double LEGACY_TRACK_WIDTH = 0.4137;
    static final double LEGACY_WHEEL_BASE = 0.336;
    static final double LEGACY_MAX_WHEEL_SPEED = (3.9) * LEGACY_WHEEL_CIRCUMFERENCE; // 75 % of 312 RPM
    static final double LEGACY_MAX_ANGULAR_SPEED =
            LEGACY_MAX_WHEEL_SPEED / ((LEGACY_TRACK_WIDTH / 2.0) + (LEGACY_WHEEL_BASE / 2.0));
    static final double LEGACY_WHEEL_KV = 1.0 / LEGACY_MAX_WHEEL_SPEED;

    public final ParamStore store;
    public final File baseDir;

    // ---- Identity ----
    public final IntParam schemaVersion;
    public final TextParam robotId, calibDate;

    // ---- Hardware names ----
    public final TextParam frontLeftName, frontRightName, rearLeftName, rearRightName;
    public final TextParam pinpointName, otosName, voltageSensorName;

    // ---- Drive motors ----
    public final BooleanParam frontLeftReversed, frontRightReversed, rearLeftReversed, rearRightReversed;
    public final BooleanParam zeroPowerBrake, useClosedLoop, hasMotorEncoders;

    // ---- Geometry ----
    public final DoubleParam wheelTicksPerRev, wheelRadius, trackWidth, wheelBase;

    // ---- Limits ----
    public final DoubleParam maxWheelSpeed, maxLinearSpeed, maxAngularSpeed;

    // ---- Feedforward ----
    public final DoubleParam ffKS, ffKV, ffKA, ffNominalVoltage;

    // ---- Control ----
    public final DoubleParam distanceKP, distanceKI, distanceKD, headingKP, headingKI, headingKD;
    public final DoubleParam gotoStaticFrictionDistance, gotoStaticFrictionFraction;
    public final DoubleParam teleopDeadband, teleopAutoPoseMaxAgeS, teleopDriverForwardDeg; // G2

    // ---- Odometry ----
    public final DoubleParam pinpointYawScalar;
    public final TextParam pinpointYawScalarMode;
    public final DoubleParam forwardPodXOffset, forwardPodYOffset, forwardPodMountAngleDeg, forwardPodWheelRadius, forwardPodEncoderResolution;
    public final BooleanParam forwardPodReversed;
    public final DoubleParam strafPodXOffset, strafPodYOffset, strafPodMountAngleDeg, strafPodWheelRadius, strafPodEncoderResolution;
    public final BooleanParam strafPodReversed;

    // ---- OTOS ----
    public final DoubleParam otosXOffset, otosYOffset, otosHeadingOffsetDeg, otosAngularScalar;

    // ---- Fusion (CURRENT semantics, replaced in T8) ----
    public final TextParam fusionMode;
    public final DoubleParam processNoiseX, processNoiseY, processNoiseHeading;
    public final DoubleParam p0Position, p0HeadingDeg;
    public final DoubleParam odometryStdDevX, odometryStdDevY, odometryStdDevHeading;
    public final DoubleParam otosStdDevX, otosStdDevY, otosStdDevHeading;
    public final TextParam fusionEstimator; // G2 : DEADWHEEL | EKF

    // ---- Reserved (requested in the file, consumed later) ----
    public final DoubleParam otosLinearScalar, otosScalarMin, otosScalarMax, otosHeightMm;
    public final DoubleParam maxLinearAccel, maxAngularAccel;
    public final DoubleParam gotoTolPosition, gotoTolHeadingDeg, gotoSettleTime, gotoTimeout;
    public final DoubleParam safetyTestMaxPower, safetyMotorTestPower, safetyTestMaxDuration, safetySpinMaxDuration;
    public final DoubleParam safetyGeofenceRadius, safetyPoseJumpMax, safetyLoopMaxMs;
    public final DoubleParam safetyBatteryMinCalib, safetyBatteryMinRun, safetyTestAreaLength, safetyTestAreaWidth;
    public final DoubleParam safetyScalarFinderMaxDuration, safetyInputAbortThreshold, safetyBatteryLowHoldS;
    public final DoubleParam calibReferenceDistance;
    public final DoubleParam cal03Turns, cal03MaxDuration, cal03HeadingTolDeg, cal03MaxOffsetChange, cal03Power;
    public final BooleanParam logOtosWhenNotFused;
    public final DoubleParam fusionOtosWeight, monitorWindowDistance, monitorTolAbs, monitorTolRel;
    public final DoubleParam gotoMaxSpeed, gotoMaxOmega;
    public final TextParam followPathName;
    public final BooleanParam followSimulate;
    public final TextParam autoSequence, autoSequences;
    // G1: on-the-fly generation (GOTO)
    public final DoubleParam genMaxSpeed, genMaxAccel, genMaxOmegaDeg, genMaxAlphaDeg;
    public final DoubleParam followAccelFilterS, followMaxAccel, followMaxAlpha;
    public final DoubleParam followPowerMargin, followPlanningBatteryV, followBatteryMinUnderLoadV;
    public final DoubleParam followStrafeGain;
    public final DoubleParam followKPxy, followKPtheta, followTimeScale, followMaxWheelSpeed, followMaxPositionError, followMaxHeadingErrorDeg;
    public final DoubleParam cal05Rate, cal05MaxPower, cal05MaxDistance, cal05StepPower, cal05StepMaxS;
    public final DoubleParam cal01Power, cal01PulseS; // G2

    // ---- Logging (consumed by T-LOG) ----
    public final BooleanParam logEnabled, logPoseAsDoubleArray;
    public final TextParam logDir;

    public static RobotParams create(String baseDir)
    {
        return new RobotParams(new File(baseDir));
    }

    /** Registry on the robot's default directory, already loaded. Call at init only. */
    public static RobotParams loadDefault()
    {
        RobotParams p = create(DEFAULT_DIR);
        p.load();
        return p;
    }

    public void load()
    {
        store.load();
    }

    public File reportDir()
    {
        return new File(baseDir, "reports");
    }

    /** True for a parameter not read by the code yet. */
    public static boolean isReserved(org.firstinspires.ftc.LyonLib.FIRST.config.Param<?> p)
    {
        return p.getDescription().startsWith(RESERVED);
    }

    private RobotParams(File dir)
    {
        baseDir = dir;
        store = new ParamStore(new File(dir, FILE_NAME), new File(dir, "history"));
        ParamStore s = store;

        s.section("Identite");
        schemaVersion = s.register(new IntParam("schema.version", "", SCHEMA_VERSION, SCHEMA_VERSION, SCHEMA_VERSION, "Version du format de ce fichier (ne pas modifier)"));
        robotId = s.register(new TextParam("robot.id", "base1", "Identifiant de la base (2 bases prevues)"));
        calibDate = s.register(new TextParam("calib.date", "jamais", "Date de la derniere calibration acceptee (ecrite automatiquement)"));

        s.section("Noms du materiel (doivent correspondre a la configuration du Control Hub, par robot)");
        frontLeftName = s.register(new TextParam("hw.frontLeft", "frontLeft", "Moteur avant gauche"));
        frontRightName = s.register(new TextParam("hw.frontRight", "frontRight", "Moteur avant droit"));
        rearLeftName = s.register(new TextParam("hw.rearLeft", "rearLeft", "Moteur arriere gauche"));
        rearRightName = s.register(new TextParam("hw.rearRight", "rearRight", "Moteur arriere droit"));
        pinpointName = s.register(new TextParam("hw.pinpoint", "pinpoint", "Ordinateur d'odometrie goBILDA Pinpoint"));
        otosName = s.register(new TextParam("hw.otos", "otos", "Capteur SparkFun OTOS"));
        voltageSensorName = s.register(new TextParam("hw.voltageSensor", "Control Hub", "Capteur de tension lu par UserStory1"));

        s.section("Moteurs de propulsion [Cal01]");
        frontLeftReversed = s.register(new BooleanParam("drive.frontLeft.reversed", true, "Sens inverse (puissance > 0 => roue vers l'avant)"));
        frontRightReversed = s.register(new BooleanParam("drive.frontRight.reversed", false, "Sens inverse"));
        rearLeftReversed = s.register(new BooleanParam("drive.rearLeft.reversed", true, "Sens inverse"));
        rearRightReversed = s.register(new BooleanParam("drive.rearRight.reversed", false, "Sens inverse"));
        zeroPowerBrake = s.register(new BooleanParam("drive.zeroPowerBrake", true, "Frein moteur a puissance nulle (BRAKE), sinon roue libre"));
        useClosedLoop = s.register(new BooleanParam("drive.useClosedLoop", false, "Vitesse roue en boucle fermee du Hub (true) ou feedforward (false). EXIGE drive.hasMotorEncoders=true"));
        hasMotorEncoders = s.register(new BooleanParam("drive.hasMotorEncoders", false, "Cables d'encodeur des moteurs branches sur le hub (base 1 : NON, constate le 19/10)"));

        s.section("Geometrie et roues");
        wheelTicksPerRev = s.register(new DoubleParam("drive.wheel.ticksPerRev", "ticks/tour", 537.7, 100, 5000, "Comptes encodeur par tour de roue (5203 19,2:1 : 537,7 datasheet)"));
        wheelRadius = s.register(new DoubleParam("drive.wheel.radius", "m", LEGACY_WHEEL_RADIUS, 0.03, 0.08, "Rayon effectif des roues mecanum (104 mm nominal)"));
        trackWidth = s.register(new DoubleParam("drive.trackWidth", "m", LEGACY_TRACK_WIDTH, 0.15, 0.80, "Voie : distance gauche-droite entre centres de roues"));
        wheelBase = s.register(new DoubleParam("drive.wheelBase", "m", LEGACY_WHEEL_BASE, 0.15, 0.80, "Empattement : distance avant-arriere entre centres de roues"));

        s.section("Limites de vitesse (valeurs explicites : plus recalculees depuis la geometrie)");
        maxWheelSpeed = s.register(new DoubleParam("limit.maxWheelSpeed", "m/s", LEGACY_MAX_WHEEL_SPEED, 0.1, 1.75, "Vitesse roue max (defaut = 3,9 tr/s x circonference = 75 % de 312 RPM ; theorique a vide 1,70)"));
        maxLinearSpeed = s.register(new DoubleParam("limit.maxLinearSpeed", "m/s", LEGACY_MAX_WHEEL_SPEED, 0.1, 1.75, "Vitesse lineaire max du chassis"));
        maxAngularSpeed = s.register(new DoubleParam("limit.maxAngularSpeed", "rad/s", LEGACY_MAX_ANGULAR_SPEED, 0.2, 8.0, "Vitesse de rotation max (defaut = vitesse roue / (voie/2 + empattement/2))"));

        s.section("Feedforward roues [Cal05]");
        ffKS = s.register(new DoubleParam("ff.kS", "duty", 0.0, 0.0, 0.2, "Puissance pour vaincre le frottement statique"));
        ffKV = s.register(new DoubleParam("ff.kV", "duty.s/m", LEGACY_WHEEL_KV, 0.2, 3.0, "Puissance par m/s de vitesse roue (defaut = 1 / limit.maxWheelSpeed d'origine)"));
        ffKA = s.register(new DoubleParam("ff.kA", "duty.s2/m", 0.0, 0.0, 1.0, "Puissance par m/s2 d'acceleration"));
        ffNominalVoltage = s.register(new DoubleParam("ff.nominalVoltage", "V", 12.0, 10.0, 14.0, "Tension de reference (estimation de la tension appliquee)"));

        s.section("Asservissement GO_TO_POSE [Cal06]");
        distanceKP = s.register(new DoubleParam("pid.distance.kP", "(m/s)/m", 1.15, 0, 20, "Gain P distance"));
        distanceKI = s.register(new DoubleParam("pid.distance.kI", "", 0.0, 0, 10, "Gain I distance"));
        distanceKD = s.register(new DoubleParam("pid.distance.kD", "", 0.0, 0, 5, "Gain D distance"));
        headingKP = s.register(new DoubleParam("pid.heading.kP", "(rad/s)/rad", 3.0, 0, 30, "Gain P cap"));
        headingKI = s.register(new DoubleParam("pid.heading.kI", "", 0.0, 0, 10, "Gain I cap"));
        headingKD = s.register(new DoubleParam("pid.heading.kD", "", 1.0, 0, 5, "Gain D cap"));
        gotoStaticFrictionDistance = s.register(new DoubleParam("goto.staticFrictionDistance", "m", 0.012, 0.0, 0.1, "Distance au-dela de laquelle la compensation de frottement s'applique"));
        gotoStaticFrictionFraction = s.register(new DoubleParam("goto.staticFrictionFraction", "", 0.05, 0.0, 0.3, "Fraction de limit.maxLinearSpeed ajoutee contre le frottement"));

        s.section("TeleOp");
        teleopDeadband = s.register(new DoubleParam("teleop.deadband", "", 0.1, 0.0, 0.3, "Zone morte des joysticks"));
        teleopAutoPoseMaxAgeS = s.register(new DoubleParam("teleop.autoPoseMaxAgeS", "s", 120.0, 0.0, 600.0, "G2 : le TeleOp reprend la pose de fin d'autonome si elle a moins de N s (0 = jamais : pose (0,0,0) comme avant)"));
        teleopDriverForwardDeg = s.register(new DoubleParam("teleop.driverForwardDeg", "deg", 0.0, -180.0, 180.0, "G2 : direction TERRAIN de 'joystick vers l'avant' quand la pose vient de l'autonome (changeable a l'INIT au D-pad gauche/droite)"));

        s.section("Odometrie Pinpoint : FORWARD_POD / STRAF_POD [Cal02, Cal03, T-PIN]");
        pinpointYawScalarMode = s.register(new TextParam("odometry.pinpoint.yawScalarMode", "FACTORY",
                "FACTORY = garder l'etalonnage d'usine du capteur (recommande, guide goBILDA) ; CONFIG = ecrire odometry.pinpoint.yawScalar, relire, arreter si ecart", "FACTORY", "CONFIG"));
        pinpointYawScalar = s.register(new DoubleParam("odometry.pinpoint.yawScalar", "", 0.9997, 0.9, 1.1, "Scalaire de cap, ECRIT SEULEMENT en mode CONFIG (hors [0,9;1,1] anormal : guide goBILDA)"));
        forwardPodXOffset = s.register(new DoubleParam("odometry.forwardPod.xOffset", "m", -9.910294566e-2, -0.3, 0.3, "FORWARD_POD : position avant/arriere (+ avant)"));
        forwardPodYOffset = s.register(new DoubleParam("odometry.forwardPod.yOffset", "m", 9.2582817561e-2, -0.3, 0.3, "FORWARD_POD : position laterale (+ gauche)"));
        forwardPodMountAngleDeg = s.register(new DoubleParam("odometry.forwardPod.mountAngleDeg", "deg", -1.0, -15, 15, "FORWARD_POD : angle de montage (0 = parallele a l'avant)"));
        forwardPodWheelRadius = s.register(new DoubleParam("odometry.forwardPod.wheelRadius", "m", 16e-3, 0.012, 0.020, "FORWARD_POD : rayon effectif de la roue (4-bar 32 mm => 0,016)"));
        forwardPodEncoderResolution = s.register(new DoubleParam("odometry.forwardPod.encoderResolution", "comptes/tour", 2000, 100, 20000, "FORWARD_POD : resolution de l'encodeur (4-bar : 2000)"));
        forwardPodReversed = s.register(new BooleanParam("odometry.forwardPod.reversed", false, "FORWARD_POD : negation logicielle du compte brut (seul mecanisme de sens) - MESURE 17/10 : false"));
        strafPodXOffset = s.register(new DoubleParam("odometry.strafPod.xOffset", "m", 9.304043255e-2, -0.3, 0.3, "STRAF_POD : position avant/arriere (+ avant)"));
        strafPodYOffset = s.register(new DoubleParam("odometry.strafPod.yOffset", "m", -9.854043255e-2, -0.3, 0.3, "STRAF_POD : position laterale (+ gauche)"));
        strafPodMountAngleDeg = s.register(new DoubleParam("odometry.strafPod.mountAngleDeg", "deg", 90.0, 75, 105, "STRAF_POD : angle de montage (90 = lateral)"));
        strafPodWheelRadius = s.register(new DoubleParam("odometry.strafPod.wheelRadius", "m", 16e-3, 0.012, 0.020, "STRAF_POD : rayon effectif de la roue"));
        strafPodEncoderResolution = s.register(new DoubleParam("odometry.strafPod.encoderResolution", "comptes/tour", 2000, 100, 20000, "STRAF_POD : resolution de l'encodeur (4-bar : 2000)"));
        strafPodReversed = s.register(new BooleanParam("odometry.strafPod.reversed", true, "STRAF_POD : negation logicielle du compte brut - MESURE 17/10 : true (brut decroit vers la gauche)"));

        s.section("OTOS");
        otosXOffset = s.register(new DoubleParam("otos.xOffset", "m", 0.0, -0.3, 0.3, "Position avant/arriere du capteur OTOS [Cal03]"));
        otosYOffset = s.register(new DoubleParam("otos.yOffset", "m", 0.0, -0.3, 0.3, "Position laterale du capteur OTOS [Cal03]"));
        otosHeadingOffsetDeg = s.register(new DoubleParam("otos.headingOffsetDeg", "deg", 0.0, -180, 180, "Orientation de montage de l'OTOS [Cal02]"));
        otosAngularScalar = s.register(new DoubleParam("otos.angularScalar", "", 0.995, 0.8, 1.2, "Echelle angulaire OTOS ecrite a l'init (AngularScalarFinder peut l'enregistrer)"));

        s.section("Fusion - semantique ACTUELLE (defauts connus C2/C3/M1, remplacee en T8)");
        fusionMode = s.register(new TextParam("fusion.mode", "PINPOINT_OTOS", "Capteurs fusionnes (defaut = comportement actuel)", "PINPOINT_ONLY", "PINPOINT_OTOS"));
        processNoiseX = s.register(new DoubleParam("fusion.processNoise.x", "m2/boucle", 0.01, 0.0, 1.0, "Bruit de modele ajoute par boucle sur x (defaut M1 : ordre de grandeur faux)"));
        processNoiseY = s.register(new DoubleParam("fusion.processNoise.y", "m2/boucle", 0.01, 0.0, 1.0, "Bruit de modele ajoute par boucle sur y"));
        processNoiseHeading = s.register(new DoubleParam("fusion.processNoise.heading", "rad2/boucle", Math.PI / 180, 0.0, 1.0, "Bruit de modele ajoute par boucle sur le cap"));
        p0Position = s.register(new DoubleParam("fusion.p0Position", "m", 0.02, 1e-4, 1.0, "Incertitude initiale de position (ecart-type)"));
        p0HeadingDeg = s.register(new DoubleParam("fusion.p0HeadingDeg", "deg", 2.0, 0.01, 45.0, "Incertitude initiale de cap (ecart-type)"));
        odometryStdDevX = s.register(new DoubleParam("fusion.odometry.stdDevX", "m", 0.01, 0.0, 1.0, "Ecart-type Pinpoint en x (valeur du TeleOp)"));
        odometryStdDevY = s.register(new DoubleParam("fusion.odometry.stdDevY", "m", 0.01, 0.0, 1.0, "Ecart-type Pinpoint en y"));
        odometryStdDevHeading = s.register(new DoubleParam("fusion.odometry.stdDevHeading", "rad", 1e-3, 0.0, 1.0, "Ecart-type Pinpoint en cap"));
        otosStdDevX = s.register(new DoubleParam("fusion.otos.stdDevX", "m", 0.0, 0.0, 1.0, "Ecart-type OTOS en x (0 = confiance totale : defaut C3, corrige en T8)"));
        otosStdDevY = s.register(new DoubleParam("fusion.otos.stdDevY", "m", 0.0, 0.0, 1.0, "Ecart-type OTOS en y (idem)"));
        otosStdDevHeading = s.register(new DoubleParam("fusion.otos.stdDevHeading", "rad", 0.0, 0.0, 1.0, "Ecart-type OTOS en cap (idem)"));
        // A7: incremental localization (DeadWheelLocalizer) - OTOS as monitor, optional weighted fusion
        fusionOtosWeight = s.register(new DoubleParam("fusion.otosWeight", "", 0.0, 0.0, 0.5,
                "Poids de l'increment OTOS (tourne au cap du Pinpoint) dans la translation. 0 = surveillance seule ; a fixer par le critere du 20/10"));
        monitorWindowDistance = s.register(new DoubleParam("monitor.windowDistance", "m", 0.5, 0.2, 2.0, "Longueur d'une fenetre de comparaison Pinpoint/OTOS"));
        monitorTolAbs = s.register(new DoubleParam("monitor.tolAbs", "m", 0.02, 0.005, 0.2, "Ecart absolu tolere par fenetre avant DEFAUT"));
        monitorTolRel = s.register(new DoubleParam("monitor.tolRel", "", 0.10, 0.02, 0.5, "Ecart relatif tolere (part de la distance de la fenetre) avant DEFAUT"));
        fusionEstimator = s.register(new TextParam("fusion.estimator", "DEADWHEEL", "G2 : DEADWHEEL = Pinpoint principal + OTOS surveille/pondere (livrable) ; EKF = filtre de Kalman etendu (EXPERIMENTAL, non teste, ecarts-types fusion.* a mesurer, encodeurs moteurs requis)", "DEADWHEEL", "EKF"));

        s.section("Securite des mouvements automatiques [T2]");
        safetyTestMaxPower = s.register(new DoubleParam("safety.testMaxPower", "duty", 0.30, 0.05, 1.0, "Puissance max de tout test automatique (moteurs bornes a cette valeur)"));
        safetyTestMaxDuration = s.register(new DoubleParam("safety.testMaxDuration", "s", 5.0, 1.0, 30.0, "Duree max d'un segment de test automatique"));
        safetyGeofenceRadius = s.register(new DoubleParam("safety.geofenceRadius", "m", 3.0, 0.5, 10.0, "Distance max autorisee depuis le debut du segment"));
        safetyPoseJumpMax = s.register(new DoubleParam("safety.poseJumpMax", "m", 0.10, 0.01, 1.0, "Saut de pose max en une boucle avant arret"));
        safetyLoopMaxMs = s.register(new DoubleParam("safety.loopMaxMs", "ms", 100.0, 20.0, 500.0, "Duree de boucle max avant arret (LogCheck : depassements comptes)"));
        safetyBatteryMinCalib = s.register(new DoubleParam("safety.batteryMinCalib", "V", 12.5, 11.0, 14.0, "Tension min pour lancer une calibration ou un test [H6]"));
        safetyBatteryMinRun = s.register(new DoubleParam("safety.batteryMinRun", "V", 12.0, 10.0, 14.0, "Tension min pendant un mouvement automatique [H6]"));
        safetyBatteryLowHoldS = s.register(new DoubleParam("safety.batteryLowHoldS", "s", 1.0, 0.1, 5.0, "Duree sous safety.batteryMinRun avant arret (tolere les chutes breves en acceleration)"));
        safetyInputAbortThreshold = s.register(new DoubleParam("safety.inputAbortThreshold", "", 0.5, 0.2, 0.9, "Seuil stick/gachette au-dela duquel une commande operateur arrete le mouvement"));
        safetyScalarFinderMaxDuration = s.register(new DoubleParam("safety.scalarFinderMaxDuration", "s", 60.0, 10.0, 120.0, "Duree max de la rotation d'AngularScalarFinder (10 tours a 0,30 de puissance)"));

        s.section("RESERVE - seuils demandes dans le fichier, lus a partir de la tache indiquee");
        otosLinearScalar = s.register(new DoubleParam("otos.linearScalar", "", 1.0, 0.8, 1.2, "Echelle lineaire OTOS, ecrite a l'init avec relecture (S3) ; mesuree par Cal02 sur la surface d'utilisation"));
        otosScalarMin = s.register(new DoubleParam("otos.scalarMin", "", 0.872, 0.8, 1.0, RESERVED + " Cal02] Borne basse des echelles OTOS [D, H9]"));
        otosScalarMax = s.register(new DoubleParam("otos.scalarMax", "", 1.127, 1.0, 1.2, RESERVED + " Cal02] Borne haute des echelles OTOS [D, H9]"));
        otosHeightMm = s.register(new DoubleParam("otos.heightMm", "mm", 10.0, 10.0, 27.0, RESERVED + " Cal00] Hauteur mesuree de l'OTOS (puce : 10-27 mm datasheet)"));
        maxLinearAccel = s.register(new DoubleParam("limit.maxLinearAccel", "m/s2", 1.5, 0.2, 6.0, "[B1] Acceleration lineaire max [D]"));
        maxAngularAccel = s.register(new DoubleParam("limit.maxAngularAccel", "rad/s2", 6.0, 0.5, 30.0, "[B1] Acceleration angulaire max [D]"));
        gotoTolPosition = s.register(new DoubleParam("goto.tolPosition", "m", 0.005, 0.001, 0.02, "[B1] Tolerance d'arrivee en position [D]"));
        gotoTolHeadingDeg = s.register(new DoubleParam("goto.tolHeadingDeg", "deg", 1.0, 0.1, 5.0, "[B1] Tolerance d'arrivee en cap [D]"));
        gotoSettleTime = s.register(new DoubleParam("goto.settleTime", "s", 0.3, 0.0, 2.0, "[B1] Duree dans la tolerance pour declarer l'arrivee [D]"));
        gotoTimeout = s.register(new DoubleParam("goto.timeout", "s", 4.0, 0.5, 30.0, "[B1] Abandon du deplacement au-dela [D]"));
        gotoMaxSpeed = s.register(new DoubleParam("goto.maxSpeed", "m/s", 0.5, 0.1, 1.27, "[B1] Vitesse max d'un GO_TO_POSE (P1 : lente)"));
        gotoMaxOmega = s.register(new DoubleParam("goto.maxOmega", "rad/s", 1.5, 0.3, 3.4, "[B1] Vitesse angulaire max d'un GO_TO_POSE"));

        s.section("Suivi de trajectoire PathPlanner FTC [F1]");
        followPathName = s.register(new TextParam("follow.pathName", "carre", "Nom du chemin (assets pathplanner/ftc/<nom>.csv)"));
        followPowerMargin = s.register(new DoubleParam("follow.powerMargin", "duty", 0.10, 0.0, 0.3, "Marge de puissance gardee pour la correction de pose (F4 : baisser pour aller plus vite, au prix de la precision)"));
        followPlanningBatteryV = s.register(new DoubleParam("follow.planningBatteryV", "V", 11.5, 10.5, 13.0, "Tension SOUS CHARGE utilisee pour juger qu'un chemin est faisable (chute mesuree a 11,3 V)"));
        followBatteryMinUnderLoadV = s.register(new DoubleParam("follow.batteryMinUnderLoadV", "V", 10.8, 10.0, 12.5,
                "PathFollowTest : tension min PENDANT le mouvement (au-dela de safety.batteryLowHoldS). La chute a 11,3 V a pleine puissance est normale ; safety.batteryMinRun reste le seuil AU REPOS"));
        autoSequence = s.register(new TextParam("auto.sequence", "Square", "AutoSequence : choix PRESELECTIONNE a l INIT (nom d une sequence de auto.sequences ou d un chemin) ; le D-pad le change"));
        autoSequences = s.register(new TextParam("auto.sequences", "M2=M1_aller; WAIT 1; M1_retour",
                "AutoSequence (F6) : sequences NOMMEES proposees a l'INIT, separees par '|' : NOM=etape; etape | NOM2=... (les chemins seuls sont ajoutes automatiquement)"));
        followAccelFilterS = s.register(new DoubleParam("follow.accelFilterS", "s", 0.10, 0.0, 0.5, "F7 : lissage des accelerations du chemin (pics des virages serres)"));
        followMaxAccel = s.register(new DoubleParam("follow.maxAccel", "m/s2", 4.0, 0.5, 10.0, "F7 : ecretage de l'acceleration du chemin utilisee par le feedforward kA"));
        followMaxAlpha = s.register(new DoubleParam("follow.maxAngularAccel", "rad/s2", 20.0, 1.0, 100.0, "F7 : ecretage de l'acceleration angulaire du chemin"));
        followSimulate = s.register(new BooleanParam("follow.simulate", false, "PathFollowTest : REPETITION A VIDE (moteurs coupes, pose simulee)"));
        followKPxy = s.register(new DoubleParam("follow.kPxy", "1/s", 3.0, 0.0, 10.0, "Gain proportionnel sur la position (repere terrain)"));
        followStrafeGain = s.register(new DoubleParam("follow.strafeGain", "", 1.45, 1.0, 2.0,
                "P2 : gain sur la vitesse LATERALE (pas de cote) = 1 / rendement lateral mesure. Journaux du 21/11 : 0,69 -> 1,45. 1,0 = ancien comportement"));
        followKPtheta = s.register(new DoubleParam("follow.kPtheta", "1/s", 3.0, 0.0, 10.0, "Gain proportionnel sur le cap"));
        followTimeScale = s.register(new DoubleParam("follow.timeScale", "", 0.3, 0.05, 1.0, "Ralenti alpha : meme geometrie, vitesses x alpha, accelerations x alpha2"));
        followMaxWheelSpeed = s.register(new DoubleParam("follow.maxWheelSpeed", "m/s", 1.6, 0.5, 2.0, "Vitesse PHYSIQUE max des roues (desaturation du suiveur)"));
        followMaxPositionError = s.register(new DoubleParam("follow.maxPositionError", "m", 0.10, 0.02, 0.5, "Ecart de suivi en position au-dela duquel ARRET"));
        followMaxHeadingErrorDeg = s.register(new DoubleParam("follow.maxHeadingErrorDeg", "deg", 10.0, 2.0, 45.0, "Ecart de suivi en cap au-dela duquel ARRET"));
        s.section("Generation a la volee (GOTO) [G1]");
        genMaxSpeed = s.register(new DoubleParam("gen.maxSpeed", "m/s", 1.0, 0.1, 1.6, "G1 : vitesse max d'un GOTO genere a la volee (avant follow.timeScale ; reduite automatiquement si irrealisable)"));
        genMaxAccel = s.register(new DoubleParam("gen.maxAccel", "m/s2", 1.5, 0.2, 4.0, "G1 : acceleration max d'un GOTO genere"));
        genMaxOmegaDeg = s.register(new DoubleParam("gen.maxOmegaDeg", "deg/s", 180.0, 20.0, 360.0, "G1 : vitesse angulaire max d'un GOTO genere"));
        genMaxAlphaDeg = s.register(new DoubleParam("gen.maxAlphaDeg", "deg/s2", 360.0, 45.0, 1000.0, "G1 : acceleration angulaire max d'un GOTO genere"));
        s.section("Cal01 - sens des moteurs et des pods [G2]");
        cal01Power = s.register(new DoubleParam("cal01.power", "duty", 0.30, 0.10, 0.50, "G2 : puissance des impulsions une roue a la fois (au sol)"));
        cal01PulseS = s.register(new DoubleParam("cal01.pulseS", "s", 0.5, 0.2, 1.5, "G2 : duree d'une impulsion"));
        s.section("Cal05 - rampe feedforward [F1]");
        cal05Rate = s.register(new DoubleParam("cal05.rate", "duty/s", 0.10, 0.03, 0.3, "Pente de la rampe (lente : l'acceleration reste negligeable)"));
        cal05MaxPower = s.register(new DoubleParam("cal05.maxPower", "duty", 0.50, 0.2, 0.8, "Puissance max de la rampe (bornee aussi par safety.testMaxPower)"));
        cal05MaxDistance = s.register(new DoubleParam("cal05.maxDistance", "m", 1.8, 0.5, 2.8, "Distance max parcourue pendant une rampe"));
        cal05StepPower = s.register(new DoubleParam("cal05.stepPower", "duty", 0.60, 0.3, 1.0, "G2 : puissance des ECHELONS (identification de kA), bornee par safety.testMaxPower"));
        cal05StepMaxS = s.register(new DoubleParam("cal05.stepMaxS", "s", 1.2, 0.4, 3.0, "G2 : duree max d'un echelon (s'arrete aussi a cal05.maxDistance)"));
        safetyMotorTestPower = s.register(new DoubleParam("safety.motorTestPower", "duty", 0.15, 0.05, 0.3, RESERVED + " Cal01] Puissance du test des sens moteurs (sur cales)"));
        safetySpinMaxDuration = s.register(new DoubleParam("safety.spinMaxDuration", "s", 20.0, 5.0, 60.0, RESERVED + " Cal03] Duree max de la rotation sur place"));
        safetyTestAreaLength = s.register(new DoubleParam("safety.testAreaLength", "m", 3.0, 1.0, 10.0, RESERVED + " Cal05] Longueur de la zone de test degagee [H7]"));
        safetyTestAreaWidth = s.register(new DoubleParam("safety.testAreaWidth", "m", 2.0, 1.0, 10.0, RESERVED + " Cal05] Largeur de la zone de test degagee [H7]"));
        calibReferenceDistance = s.register(new DoubleParam("calib.referenceDistance", "m", 2.000, 0.5, 5.0, "Cal02 : distance de reference marquee au sol, mesuree au metre [H8]"));

        s.section("Cal03 - rotation sur place [T7]");
        cal03Turns = s.register(new DoubleParam("cal03.turns", "tours", 20, 3, 50, "Nombre de tours de la rotation motorisee (entier). Precision ~0,3 deg / N par tour"));
        cal03MaxDuration = s.register(new DoubleParam("cal03.maxDuration", "s", 120.0, 15.0, 300.0, "Duree max de la rotation motorisee (~4,8 s par tour a 0,30 mesure le 18/10)"));
        cal03Power = s.register(new DoubleParam("cal03.power", "duty", 0.30, 0.15, 0.6, "Puissance de rotation de Cal03 (bornee aussi par safety.testMaxPower) : tester plusieurs vitesses"));
        cal03HeadingTolDeg = s.register(new DoubleParam("cal03.headingTolDeg", "deg", 0.5, 0.1, 5.0, "Erreur de cap au retour au mur en dessous de laquelle le scalaire est garde"));
        cal03MaxOffsetChange = s.register(new DoubleParam("cal03.maxOffsetChange", "m", 0.02, 0.002, 0.05, "Ecart max accepte entre offset mesure au pivot et valeur actuelle (sinon refus : pivot mal place)"));

        s.section("Journalisation [T-LOG]");
        logOtosWhenNotFused = s.register(new BooleanParam("log.otosWhenNotFused", true,
                "TeleOp : lire et journaliser l'OTOS meme s'il n'est pas fusionne (collecte pour decider de la fusion ; +3,4 ms de boucle)"));
        logEnabled = s.register(new BooleanParam("log.enabled", true, "Ecrire les journaux WPILOG"));
        logDir = s.register(new TextParam("log.dir", DEFAULT_DIR + "/logs", "Repertoire des fichiers .wpilog"));
        logPoseAsDoubleArray = s.register(new BooleanParam("log.poseAsDoubleArray", false, "Logger aussi les poses en tableau [x,y,cap] (si AdvantageScope ne lit pas le format struct)"));

        // ---- Cross-checks ----
        s.addCrossCheck("safety.batteryMinRun <= safety.batteryMinCalib",
                () -> safetyBatteryMinRun.value() <= safetyBatteryMinCalib.value());
        s.addCrossCheck("otos.scalarMin < otos.scalarMax", () -> otosScalarMin.value() < otosScalarMax.value());
        s.addCrossCheck("otos.angularScalar dans [otos.scalarMin ; otos.scalarMax]",
                () -> otosAngularScalar.value() >= otosScalarMin.value() && otosAngularScalar.value() <= otosScalarMax.value());
        s.addCrossCheck("otos.linearScalar dans [otos.scalarMin ; otos.scalarMax]",
                () -> otosLinearScalar.value() >= otosScalarMin.value() && otosLinearScalar.value() <= otosScalarMax.value());
        s.addCrossCheck("limit.maxLinearSpeed <= limit.maxWheelSpeed", () -> maxLinearSpeed.value() <= maxWheelSpeed.value());
        s.addCrossCheck("limit.maxAngularSpeed <= limit.maxWheelSpeed / (voie/2 + empattement/2) (physiquement atteignable)",
                () -> maxAngularSpeed.value() <= maxWheelSpeed.value() / ((trackWidth.value() / 2.0) + (wheelBase.value() / 2.0)) * (1 + 1e-9));
        s.addCrossCheck("safety.motorTestPower <= safety.testMaxPower", () -> safetyMotorTestPower.value() <= safetyTestMaxPower.value());
        s.addCrossCheck("calib.referenceDistance <= safety.testAreaLength", () -> calibReferenceDistance.value() <= safetyTestAreaLength.value());
        s.addCrossCheck("noms de materiel tous differents", () -> distinctNames());
        s.addCrossCheck("goto.maxSpeed <= limit.maxLinearSpeed", () -> gotoMaxSpeed.value() <= maxLinearSpeed.value());
        s.addCrossCheck("goto.maxOmega <= limit.maxAngularSpeed", () -> gotoMaxOmega.value() <= maxAngularSpeed.value());
        // T4: SAFETY. Hub closed loop without encoder = measured speed always 0 = full power (runaway).
        s.addCrossCheck("drive.useClosedLoop=true exige drive.hasMotorEncoders=true (sinon emballement des moteurs)",
                () -> !useClosedLoop.value() || hasMotorEncoders.value());
        // G2: EKF = prediction by the wheel kinematics -> speeds read from the motor encoders
        s.addCrossCheck("fusion.estimator=EKF exige drive.hasMotorEncoders=true (prediction par les roues)",
                () -> !"EKF".equals(fusionEstimator.get()) || hasMotorEncoders.value());
        // G2 (old defect C3): a zero standard deviation = total trust in the sensor, the EKF no longer filters anything
        s.addCrossCheck("fusion.estimator=EKF exige des ecarts-types > 0 (fusion.odometry.* et, si OTOS, fusion.otos.*)",
                () -> !"EKF".equals(fusionEstimator.get())
                        || (odometryStdDevX.value() > 0 && odometryStdDevY.value() > 0 && odometryStdDevHeading.value() > 0
                            && (!"PINPOINT_OTOS".equals(fusionMode.get()) || (otosStdDevX.value() > 0 && otosStdDevY.value() > 0 && otosStdDevHeading.value() > 0))));

        // ---- Warnings (non-blocking) ----
        s.addWarningCheck("fusion.estimator=EKF : filtre de Kalman EXPERIMENTAL, non teste sur le robot, ecarts-types non mesures",
                () -> !"EKF".equals(fusionEstimator.get()));
        s.addWarningCheck("fusion.otosWeight > 0 : la translation OTOS est FUSIONNEE ; a justifier par le critere de fusion (journaux de retour au gabarit)",
                () -> !("PINPOINT_OTOS".equals(fusionMode.get()) && fusionOtosWeight.value() > 0.0));
    }

    private boolean distinctNames()
    {
        String[] n = {frontLeftName.get(), frontRightName.get(), rearLeftName.get(), rearRightName.get(),
                pinpointName.get(), otosName.get()};
        for (int i = 0; i < n.length; i++)
            for (int j = i + 1; j < n.length; j++)
                if (n[i].equals(n[j])) return false;
        return true;
    }
}
