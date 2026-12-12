/*******************************************************************************
 *
 * File        : AutoCompetition.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : MATCH AUTONOMOUS (Driver Station Autonomous menu, 30 s timer): routine chosen at INIT
 *               with the D-pad, X = re-localization on the jig, START. "Mecanum TeleOp" is preselected
 *               and takes over the end pose.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Differences with AutoSequence: never a dry run (follow.simulate ignored), start battery judged against the
 * under-load threshold (follow.batteryMinUnderLoadV) instead of safety.batteryMinRun, warning if the paths last
 * more than 30 s. Same checks otherwise (CRC, geometry, chaining, power of each move). All the logic is in
 * {@link AutoRunnerBase}.
 */
@Autonomous(name = "Auto - Competition", group = "LyonLib", preselectTeleOp = "Mecanum TeleOp")
public class AutoCompetition extends AutoRunnerBase
{
    @Override protected boolean competition() { return true; }
    @Override protected String title() { return "AutoCompetition"; }
}
