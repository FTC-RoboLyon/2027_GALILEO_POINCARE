/*******************************************************************************
 *
 * File        : PathPlannerAuto.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Reader of an AUTONOMOUS routine drawn in the PathPlanner "Autos" tab
 *               (pathplanner/autos/<name>.auto), converted into SequenceSpec steps.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.utils.MiniJson;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * PathPlanner format (2024-2025) [D = from the PathPlanner documentation]:
 * <pre>
 * {"version": "2025.0",
 *  "command": {"type": "sequential", "data": {"commands": [
 *      {"type": "path",  "data": {"pathName": "Depart vers A"}},
 *      {"type": "wait",  "data": {"waitTime": 0.5}},
 *      {"type": "named", "data": {"name": "Pince"}} ]}},
 *  "resetOdom": true, "folder": null, "choreoAuto": false}
 * </pre>
 * Converts the PathPlanner command tree into the flat step list of {@link SequenceSpec}, so PathPlanner autos and
 * text sequences share the same engine ({@link SequenceRunner}) and the same checks.
 *
 * <p>Supported: sequential (nested), path, wait, named. parallel / race / deadline groups are accepted only when they
 * contain ONE command (no mechanism runs in parallel in this release); otherwise a readable refusal at INIT.
 * Re-localization is always done on the start of the first path (button X), whatever resetOdom says: the operator
 * physically places the robot on the jig, which is the only ground truth.</p>
 */
public final class PathPlannerAuto
{
    /** Parsed routine: flat steps, the resetOdom flag (informative) and the file version. */
    public static final class Result
    {
        public final List<SequenceSpec.Item> items;
        public final boolean resetOdom;
        public final String version;

        Result(List<SequenceSpec.Item> items, boolean resetOdom, String version)
        {
            this.items = items; this.resetOdom = resetOdom; this.version = version;
        }
    }

    private PathPlannerAuto() {}

    /** Parses the .auto JSON text. @throws IOException readable message on any unsupported or malformed command */
    public static Result parse(String json) throws IOException
    {
        Object root = MiniJson.parse(json);
        if (!(root instanceof Map)) throw new IOException("fichier .auto : objet JSON attendu");
        Map<?, ?> m = (Map<?, ?>) root;
        if (Boolean.TRUE.equals(m.get("choreoAuto"))) throw new IOException("autonome Choreo : non pris en charge (utiliser des chemins PathPlanner)");
        Object cmd = m.get("command");
        if (cmd == null) throw new IOException("fichier .auto sans cle \"command\"");
        List<SequenceSpec.Item> raw = new ArrayList<>();
        add(cmd, raw, "command");
        Object ro = m.get("resetOdom");
        Object v = m.get("version");
        return new Result(SequenceSpec.expand(raw, 0, -1), ro == null || Boolean.TRUE.equals(ro), v == null ? "?" : String.valueOf(v));
    }

    /** Recursively flattens one command node into {@code out}; {@code where} is a path used in error messages. */
    private static void add(Object c, List<SequenceSpec.Item> out, String where) throws IOException
    {
        if (!(c instanceof Map)) throw new IOException(where + " : commande invalide");
        Map<?, ?> m = (Map<?, ?>) c;
        String type = String.valueOf(m.get("type")).toLowerCase(Locale.ROOT);
        Object d = m.get("data");
        Map<?, ?> data = d instanceof Map ? (Map<?, ?>) d : null;
        switch (type)
        {
            case "sequential":
                for (Object sub : commands(data, where)) add(sub, out, where + "/sequential");
                break;
            case "parallel": case "race": case "deadline":
            {
                List<?> subs = commands(data, where);
                if (subs.size() != 1)
                    throw new IOException(where + " : groupe '" + type + "' de " + subs.size() + " commandes non pris en charge (pas de mecanisme en parallele dans ce livrable) : utiliser un groupe sequentiel");
                add(subs.get(0), out, where + "/" + type);
                break;
            }
            case "path":
            {
                Object n = data == null ? null : data.get("pathName");
                if (n == null || String.valueOf(n).trim().isEmpty()) throw new IOException(where + " : commande 'path' sans nom de chemin");
                out.add(new SequenceSpec.Item(SequenceSpec.Type.PATH, String.valueOf(n), new double[0]));
                break;
            }
            case "wait":
            {
                Object w = data == null ? null : data.get("waitTime");
                if (!(w instanceof Double) || (Double) w < 0) throw new IOException(where + " : 'wait' sans duree valide");
                out.add(new SequenceSpec.Item(SequenceSpec.Type.WAIT, String.format(Locale.ROOT, "WAIT %.2f", (Double) w), new double[] {(Double) w}));
                break;
            }
            case "named":
            {
                Object n = data == null ? null : data.get("name");
                if (n == null) throw new IOException(where + " : commande nommee sans nom");
                out.add(new SequenceSpec.Item(SequenceSpec.Type.ACTION, String.valueOf(n), new double[0]));
                break;
            }
            default:
                throw new IOException(where + " : type de commande '" + type + "' inconnu");
        }
    }

    /** Children of a group command. */
    private static List<?> commands(Map<?, ?> data, String where) throws IOException
    {
        Object l = data == null ? null : data.get("commands");
        if (!(l instanceof List)) throw new IOException(where + " : groupe sans liste de commandes");
        return (List<?>) l;
    }
}
