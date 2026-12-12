/*******************************************************************************
 *
 * File        : SequenceSpec.java (v2.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Description of an autonomous routine (list of steps) and construction of its
 *               SequenceRunner. Two sources: a short text (auto.sequences key) or a PathPlanner .auto
 *               file (PathPlannerAuto). Outside the OpMode so that it is tested on PC.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.kinematics.Pose2d;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Text grammar of an autonomous sequence and builder of the {@link SequenceRunner}.
 *
 * <p>Steps are separated by ';' (keywords are case-insensitive):</p>
 * <pre>
 *   START x y heading    re-localization pose (m, m, deg); mandatory if the first move is a GOTO
 *   PathName             PathPlanner FTC exported path (APK assets or /sdcard)
 *   GOTO x y heading     trajectory generated ON THE FLY to the pose (m, m, deg), from the actual pose
 *   WAIT s               wait (motors stopped, robot still armed)
 *   ACTION name          named command (mechanism) registered in the code (teamcode NamedActions)
 *   REPEAT n             EVERYTHING before it (except START) runs n times; what follows runs once at the end
 * </pre>
 * Example US1: {@code SLALOM; REPEAT 3}.
 *
 * <p>Why a text format in addition to PathPlanner autos? It lets the team edit a routine in robot.properties on the
 * Control Hub (no rebuild), and express GOTO/REPEAT, which PathPlanner .auto files do not have. Both sources produce
 * the same {@link Item} list, so there is a single execution engine.</p>
 *
 * <p>Every error throws an IOException with an operator-readable (French) message at INIT, never during the
 * match. Coordinates are bounded to {@link #FIELD_LIMIT_M} from the field centre.</p>
 */
public final class SequenceSpec
{
    /** Step kind. */
    public enum Type { START, PATH, GOTO, WAIT, ACTION }

    /** One expanded step. */
    public static final class Item
    {
        public final Type type;
        public final String text;   // PATH: path name; ACTION: command name; otherwise the step text
        public final double[] num;  // numeric arguments (START/GOTO: x, y, heading deg; WAIT: s)
        public int lap; // lap number inside REPEAT (1..n), 0 = outside the loop

        public Item(Type type, String text, double[] num) { this.type = type; this.text = text; this.num = num; }
        Item copy(int lap) { Item i = new Item(type, text, num.clone()); i.lap = lap; return i; }
    }

    /** Loads a path by name (assets first, then /sdcard). */
    public interface PathLoader { FtcTrajectory load(String name) throws IOException; }

    /** Returns the action of a named command, or null if it does not exist (sequence then refused at INIT). */
    public interface ActionResolver { SequenceRunner.Action resolve(String name); }

    private SequenceSpec() {}

    /** Upper bound of REPEAT (guards against a typo such as REPEAT 300). */
    public static final int MAX_REPEAT = 20;
    /** FTC field 3.66 m, origin at the centre: robot centre must stay within |x|, |y| &lt;= 1.83 - 0.23 m (half the base width). */
    public static final double FIELD_LIMIT_M = 1.60;

    /** Expanded steps (REPEAT unrolled, lap numbers set). Throws a readable IOException if the text is wrong. */
    public static List<Item> parse(String text) throws IOException
    {
        List<Item> raw = new ArrayList<>();
        int repeat = 0, repeatAt = -1;
        if (text == null) text = "";
        for (String tok : text.split(";"))
        {
            String t = tok.trim();
            if (t.isEmpty()) continue;
            String[] w = t.split("\\s+");
            String k = w[0].toUpperCase(Locale.ROOT);
            switch (k)
            {
                case "START": raw.add(new Item(Type.START, t, onField(t, nums(t, w, 3)))); break;
                case "GOTO": raw.add(new Item(Type.GOTO, t, onField(t, nums(t, w, 3)))); break;
                case "WAIT": raw.add(new Item(Type.WAIT, t, nonNeg(t, nums(t, w, 1)))); break;
                case "ACTION":
                    if (w.length != 2) throw new IOException("'" + t + "' : ACTION suivi d'UN nom sans espace");
                    raw.add(new Item(Type.ACTION, w[1], new double[0]));
                    break;
                case "REPEAT":
                {
                    if (repeatAt >= 0) throw new IOException("'" + t + "' : un seul REPEAT par sequence");
                    double n = nums(t, w, 1)[0];
                    if (n != Math.rint(n) || n < 1 || n > MAX_REPEAT) throw new IOException("'" + t + "' : nombre de tours entier entre 1 et " + MAX_REPEAT);
                    repeat = (int) n;
                    repeatAt = raw.size();
                    break;
                }
                default:
                    if (w.length != 1) throw new IOException("etape '" + t + "' : mot-cle inconnu (START, GOTO, WAIT, ACTION, REPEAT) ou nom de chemin avec des espaces (utiliser un fichier .auto)");
                    raw.add(new Item(Type.PATH, t, new double[0]));
            }
        }
        return expand(raw, repeat, repeatAt);
    }

    /** Checks the order (START first, at least one move) and unrolls REPEAT. */
    public static List<Item> expand(List<Item> raw, int repeat, int repeatAt) throws IOException
    {
        List<Item> out = new ArrayList<>();
        for (int i = 0; i < raw.size(); i++)
            if (raw.get(i).type == Type.START)
            {
                if (i != 0) throw new IOException("START doit etre la PREMIERE etape");
                out.add(raw.get(i).copy(0));
            }
        int body0 = out.size();
        if (repeatAt < 0)
        {
            for (int i = body0; i < raw.size(); i++) out.add(raw.get(i).copy(0));
        }
        else
        {
            if (repeatAt <= body0) throw new IOException("REPEAT sans etape a repeter avant lui");
            for (int lap = 1; lap <= repeat; lap++)
                for (int i = body0; i < repeatAt; i++) out.add(raw.get(i).copy(lap));
            for (int i = repeatAt; i < raw.size(); i++) out.add(raw.get(i).copy(0));
        }
        boolean motion = false;
        for (Item it : out) motion |= it.type == Type.PATH || it.type == Type.GOTO;
        if (!motion) throw new IOException("la sequence ne contient aucun deplacement (chemin ou GOTO)");
        return out;
    }

    /** Builds the runner: loads the paths (each name loaded once and shared between laps), adds the steps. */
    public static SequenceRunner build(List<Item> items, SequenceRunner runner, PathLoader loader, ActionResolver actions) throws IOException
    {
        java.util.Map<String, FtcTrajectory> cache = new java.util.HashMap<>();
        for (Item it : items)
        {
            runner.setLap(it.lap);
            switch (it.type)
            {
                case START: runner.setStartPose(pose(it.num)); break;
                case PATH:
                {
                    FtcTrajectory t = cache.get(it.text);
                    if (t == null) { t = loader.load(it.text); cache.put(it.text, t); }
                    runner.addPath(it.text, t);
                    break;
                }
                case GOTO: runner.addGoto(String.format(Locale.ROOT, "GOTO %.3f %.3f %.1f", it.num[0], it.num[1], it.num[2]), pose(it.num)); break;
                case WAIT: runner.addAction(SequenceRunner.waitSeconds(it.num[0])); break;
                case ACTION:
                {
                    SequenceRunner.Action a = actions == null ? null : actions.resolve(it.text);
                    if (a == null) throw new IOException("commande nommee '" + it.text + "' inconnue : l'enregistrer dans NamedActions (ou la retirer de l'autonome)");
                    runner.addAction(a);
                    break;
                }
            }
        }
        runner.setLap(0);
        return runner;
    }

    /** Names of the paths used (for the pre-match check tool). */
    public static List<String> pathNames(List<Item> items)
    {
        List<String> out = new ArrayList<>();
        for (Item it : items) if (it.type == Type.PATH && !out.contains(it.text)) out.add(it.text);
        return out;
    }

    private static Pose2d pose(double[] n) { return new Pose2d(n[0], n[1], Math.toRadians(n[2])); }

    static double[] nums(String t, String[] w, int count) throws IOException
    {
        if (w.length - 1 != count) throw new IOException("'" + t + "' : " + count + " nombre(s) attendu(s) apres " + w[0].toUpperCase(Locale.ROOT));
        double[] d = new double[count];
        for (int i = 0; i < count; i++)
        {
            try { d[i] = Double.parseDouble(w[i + 1].replace(',', '.')); }
            catch (NumberFormatException e) { throw new IOException("'" + t + "' : nombre illisible '" + w[i + 1] + "' (separateur decimal : point)"); }
            if (Double.isNaN(d[i]) || Double.isInfinite(d[i])) throw new IOException("'" + t + "' : nombre invalide");
        }
        return d;
    }

    private static double[] onField(String t, double[] d) throws IOException
    {
        if (Math.abs(d[0]) > FIELD_LIMIT_M || Math.abs(d[1]) > FIELD_LIMIT_M)
            throw new IOException(String.format(Locale.ROOT, "'%s' : hors terrain (|x| et |y| <= %.2f m, origine au CENTRE du terrain)", t, FIELD_LIMIT_M));
        return d;
    }

    static double[] nonNeg(String t, double[] d) throws IOException { if (d[0] < 0) throw new IOException("'" + t + "' : duree negative"); return d; }
}
