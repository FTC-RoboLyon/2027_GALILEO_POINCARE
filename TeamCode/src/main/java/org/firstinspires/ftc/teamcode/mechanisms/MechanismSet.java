/*******************************************************************************
 *
 * File        : MechanismSet.java (v1.0)
 * Project     : Robo'Lyon FTC base - teamcode (robot-specific code)
 * Description : Runs every mechanism of the robot for one OpMode, and isolates their failures
 *               (an exception in one mechanism never stops the drivetrain or the match).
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

import java.util.ArrayList;
import java.util.List;

/**
 * The OpMode side of {@link Mechanism}. Every call to a mechanism is wrapped in a try/catch: a failure is logged once
 * per new message (event "Error", key "Mech/&lt;name&gt;/Error"), counted, and listed by {@link #problems()} for the
 * telemetry. A mechanism whose init throws is disabled for the rest of the OpMode.
 */
public final class MechanismSet
{
    private final List<Mechanism> list = new ArrayList<>();
    private final List<String> problems = new ArrayList<>();
    private final RealtimeLogger log;
    private final String[] lastError;
    private final boolean[] enabled;

    /** Creates (Mechanisms.create()) and initializes every mechanism of the robot (robot still). */
    public MechanismSet(HardwareMap hw, RobotConfig cfg, RealtimeLogger log)
    {
        this.log = log;
        list.addAll(Mechanisms.create());
        lastError = new String[list.size()];
        enabled = new boolean[list.size()];
        for (int i = 0; i < list.size(); i++)
        {
            Mechanism m = list.get(i);
            try { m.init(hw, cfg, log); enabled[i] = true; log.event("Mech", m.name() + " : init OK"); }
            catch (RuntimeException e) { fail(i, "init", e); problems.add(m.name() + " DESACTIVE (init) : " + e.getMessage()); }
        }
    }

    /** Every loop (TeleOp and autonomous). */
    public void periodic(double now)
    {
        for (int i = 0; i < list.size(); i++)
            if (enabled[i])
                try { list.get(i).periodic(now); } catch (RuntimeException e) { fail(i, "periodic", e); }
    }

    /** Every TeleOp loop, before {@link #periodic}. */
    public void teleop(Gamepad driver, Gamepad operator)
    {
        for (int i = 0; i < list.size(); i++)
            if (enabled[i])
                try { list.get(i).teleop(driver, operator); } catch (RuntimeException e) { fail(i, "teleop", e); }
    }

    /** End of OpMode (never throws). */
    public void stop()
    {
        for (int i = 0; i < list.size(); i++)
            try { list.get(i).stop(); } catch (RuntimeException e) { fail(i, "stop", e); }
    }

    /** Lines to display (disabled mechanisms, last error of each mechanism). Empty when all is well. */
    public List<String> problems()
    {
        List<String> out = new ArrayList<>(problems);
        for (int i = 0; i < list.size(); i++)
            if (enabled[i] && lastError[i] != null) out.add(list.get(i).name() + " : " + lastError[i]);
        return out;
    }

    public int count() { return list.size(); }

    /** Status line of every enabled mechanism that has one (for the telemetry). */
    public List<String> statusLines()
    {
        List<String> out = new ArrayList<>();
        for (int i = 0; i < list.size(); i++)
            if (enabled[i])
                try { String s = list.get(i).status(); if (s != null) out.add(s); } catch (RuntimeException e) { fail(i, "status", e); }
        return out;
    }

    private void fail(int i, String where, RuntimeException e)
    {
        String msg = where + " : " + e.getClass().getSimpleName() + " " + e.getMessage();
        if (!msg.equals(lastError[i]))
        {
            log.event("Error", "Mech " + list.get(i).name() + " " + msg);
            log.log("Mech/" + list.get(i).name() + "/Error", msg);
        }
        lastError[i] = msg;
    }
}
