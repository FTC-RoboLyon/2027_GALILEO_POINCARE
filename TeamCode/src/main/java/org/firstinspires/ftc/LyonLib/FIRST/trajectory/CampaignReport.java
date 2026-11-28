/*******************************************************************************
 *
 * File        : CampaignReport.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Appends one line per executed move to reports/campagne.csv (measurement campaign).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.trajectory;

import org.firstinspires.ftc.LyonLib.FIRST.trajectory.SequenceRunner;

import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.Charset;
import java.util.Locale;

/**
 * F5: one line per executed move in reports/campagne.csv (separator ';', decimal point '.').
 * The mesure_* columns are left EMPTY: the team writes the ruler measurement there (protocol H1), because an
 * odometry estimate is not a measurement. Column names are French (team-facing file).
 */
public final class CampaignReport
{
    public static final String HEADER = "essai;date;sequence;etape;chemin;alpha;resultat;duree_s;ecart_max_mm;ecart_travers_max_mm;cap_max_deg;"
            + "final_estime_mm;final_estime_deg;batterie_V;mesure_dx_mm;mesure_dy_mm;mesure_cap_deg;remarque";

    private CampaignReport() {}

    /** @return the trial number assigned (lines already present + 1), or -1 if writing failed */
    public static int append(File dir, String date, String sequence, double alpha, double battery, SequenceRunner seq, String stopReason)
    {
        try
        {
            if (!dir.exists()) dir.mkdirs();
            File f = new File(dir, "campagne.csv");
            int run = 1;
            boolean fresh = !f.exists();
            if (!fresh)
            {
                java.io.BufferedReader r = new java.io.BufferedReader(new java.io.InputStreamReader(new java.io.FileInputStream(f), Charset.forName("UTF-8")));
                String last = null, l;
                while ((l = r.readLine()) != null) if (!l.startsWith("essai")) last = l;
                r.close();
                if (last != null) try { run = Integer.parseInt(last.substring(0, last.indexOf(';'))) + 1; } catch (Exception ignored) { }
            }
            try (Writer w = new OutputStreamWriter(new FileOutputStream(f, true), Charset.forName("UTF-8")))
            {
                if (fresh) w.write(HEADER + "\n");
                int k = 0;
                for (SequenceRunner.PathResult p : seq.getResults())
                {
                    k++;
                    w.write(String.format(Locale.ROOT, "%d;%s;%s;%d;%s;%.2f;%s;%s;%.0f;%.0f;%.2f;%.1f;%.2f;%.2f;;;;%s\n",
                            run, date, sequence.replace(';', '|'), k, p.name, alpha, p.result,
                            Double.isNaN(p.durationS) ? "" : String.format(Locale.ROOT, "%.2f", p.durationS), p.maxErrMm, p.maxCrossMm, p.maxHeadingDeg,
                            p.finalMm, p.finalDeg, battery, k == seq.getResults().size() && stopReason != null ? stopReason.replace(';', ',') : ""));
                }
                if (seq.getResults().isEmpty())
                    w.write(String.format(Locale.ROOT, "%d;%s;%s;0;-;%.2f;NON LANCE;;;;;;;%.2f;;;;%s\n", run, date, sequence.replace(';', '|'), alpha, battery,
                            stopReason == null ? "" : stopReason.replace(';', ',')));
            }
            return run;
        }
        catch (Exception e)
        {
            return -1;
        }
    }
}
