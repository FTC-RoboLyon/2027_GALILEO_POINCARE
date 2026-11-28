/*******************************************************************************
 *
 * File        : Mechanism.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Contract of a game mechanism (shooter, intake, arm...) so that the TeleOp and the
 *               autonomous drive every mechanism the same way, with the same logger.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 ******************************************************************************/
package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * A game mechanism. One class per mechanism (e.g. {@code Shooter}), registered once in {@link Mechanisms#create()}.
 *
 * <p>Life cycle, called by {@link MechanismSet} from BOTH the TeleOp and the competition autonomous:</p>
 * <ol>
 *   <li>{@link #init}: get the hardware, read the settings in {@code cfg}, keep {@code log}, and register the named
 *       commands the autonomous may call ({@code NamedActions.register("Tir", ...)}). Robot still.</li>
 *   <li>{@link #periodic}: every loop, in TeleOp AND in autonomous (closed loops, state machines, logging).</li>
 *   <li>{@link #teleop}: every TeleOp loop only, BEFORE periodic: read the gamepads and set targets.</li>
 *   <li>{@link #stop}: end of the OpMode: power to zero.</li>
 * </ol>
 *
 * <p><b>Logging</b>: use the {@code log} given to init, with keys {@code "Mech/<name>/<signal>"} (e.g.
 * {@code log.log("Mech/Shooter/SpeedRpm", rpm)}, {@code log.event("Mech", "Shooter : tir")}). It is the same WPILOG file as
 * the drivetrain, cycle-aligned, non-blocking: nothing else to set up.</p>
 *
 * <p><b>Robustness</b>: an exception thrown by a mechanism is caught by {@link MechanismSet}; it is displayed and
 * logged, the other mechanisms and the drivetrain keep running. A mechanism whose init fails is disabled for the
 * OpMode (it is never called again) but does not prevent the robot from driving.</p>
 */
public interface Mechanism
{
    /** Short name used in the log keys and on the Driver Station (e.g. "Shooter"). */
    String name();

    void init(HardwareMap hw, RobotConfig cfg, RealtimeLogger log);

    /** @param now time in seconds (System.nanoTime() * 1e-9) */
    void periodic(double now);

    /** TeleOp only: driver commands. Default: nothing. */
    default void teleop(Gamepad driver, Gamepad operator) {}

    void stop();

    /** One short line for the Driver Station (e.g. "Shooter 2950/3000 rpm"), or null. Default: nothing. */
    default String status() { return null; }
}
