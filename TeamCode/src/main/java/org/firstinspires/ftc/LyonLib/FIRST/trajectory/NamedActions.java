/*******************************************************************************
 *
 * File        : NamedActions.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Registry of the NAMED COMMANDS of autonomous routines (PathPlanner "Named Command"
 *               block, "ACTION name" sequence step). Empty in this release (drive base only): game
 *               mechanisms are added here, one line per command.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;

import java.util.Map;
import java.util.TreeMap;

/**
 * Example (in a mechanism's code, before the routine is built):
 * <pre>
 *   NamedActions.register("Claw", () -> new SequenceRunner.Action() {
 *       public String name() { return "Claw"; }
 *       public void start(double now) { claw.close(); }
 *       public boolean update(double now) { return claw.isClosed(); } // true = finished
 *   });
 * </pre>
 * The name must be EXACTLY the one of the PathPlanner block (case-sensitive). An unknown command makes the routine
 * REFUSED at INIT (never silently skipped: a skipped mechanism action would make the rest of the routine wrong).
 * During an action the wheels are stopped. Thread-safe (synchronized static registry).
 */
public final class NamedActions
{
    /** Creates a NEW action at each use (a routine may call the same command twice; an action holds state). */
    public interface Factory { SequenceRunner.Action make(); }

    private static final Map<String, Factory> REGISTRY = new TreeMap<>();

    private NamedActions() {}

    /** Registers (or replaces) a command. */
    public static synchronized void register(String name, Factory f) { REGISTRY.put(name, f); }

    /** New action for this name, or null if unknown. */
    public static synchronized SequenceRunner.Action resolve(String name)
    {
        Factory f = REGISTRY.get(name);
        return f == null ? null : f.make();
    }

    /** Sorted names of the registered commands (verification tool). */
    public static synchronized java.util.Set<String> names() { return new java.util.TreeSet<>(REGISTRY.keySet()); }
}
