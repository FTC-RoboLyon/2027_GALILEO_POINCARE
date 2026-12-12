/*******************************************************************************
 *
 * File        : SequenceCatalog.java (v2.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : List of the autonomous routines offered at INIT: PathPlanner autos (.auto) first,
 *               then the named sequences of the configuration, then every exported path alone.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.List;
import java.util.TreeSet;

public final class SequenceCatalog
{
    /** Origin of an entry (shown as a prefix: [auto], [seq], [chemin]). */
    public enum Kind { AUTO, SEQUENCE, PATH }

    /** One selectable routine: label and step text (or .auto name). */
    public static final class Entry
    {
        public final String label, steps;
        public final Kind kind;

        Entry(String label, String steps, Kind kind)
        {
            this.label = label; this.steps = steps; this.kind = kind;
        }

        /** Displayed label (prefixed by the kind). */
        public String display()
        {
            switch (kind)
            {
                case AUTO: return "[auto] " + label;
                case SEQUENCE: return "[seq] " + label + "  = " + steps;
                default: return "[chemin] " + label;
            }
        }
    }

    private SequenceCatalog() {}

    /** F6 compatibility: without PathPlanner autos. */
    public static List<Entry> build(String named, Collection<String> paths)
    {
        return build(Collections.<String>emptyList(), named, paths);
    }

    /**
     * Builds the menu in a fixed order (autos, sequences, paths) so the D-pad navigation is predictable.
     *
     * @param autos   names of the .auto files found (without extension)
     * @param named   auto.sequences key: "NAME=step; step | NAME2=..." (separator between sequences: '|')
     * @param paths   names of the paths found (assets + /sdcard), without extension
     */
    public static List<Entry> build(Collection<String> autos, String named, Collection<String> paths)
    {
        List<Entry> out = new ArrayList<>();
        for (String a : new TreeSet<>(autos)) out.add(new Entry(a, a, Kind.AUTO));
        if (named != null)
            for (String part : named.split("\\|"))
            {
                String p = part.trim();
                int eq = p.indexOf('=');
                if (eq <= 0 || eq == p.length() - 1) continue;
                out.add(new Entry(p.substring(0, eq).trim(), p.substring(eq + 1).trim(), Kind.SEQUENCE));
            }
        for (String path : new TreeSet<>(paths)) out.add(new Entry(path, path, Kind.PATH));
        return out;
    }

    /** Index of the initial choice: the entry whose name or steps equal 'preferred' (auto.sequence key), else 0. */
    public static int indexOf(List<Entry> entries, String preferred)
    {
        if (preferred != null)
            for (int i = 0; i < entries.size(); i++)
                if (entries.get(i).label.equalsIgnoreCase(preferred.trim()) || entries.get(i).steps.equalsIgnoreCase(preferred.trim())) return i;
        return 0;
    }
}
