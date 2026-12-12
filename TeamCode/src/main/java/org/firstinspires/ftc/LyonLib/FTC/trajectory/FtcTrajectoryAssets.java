/*******************************************************************************
 *
 * File        : FtcTrajectoryAssets.java (v1.0)
 * Library     : LyonLib (RBL) - FTC edition (depends on the FTC SDK)
 * Description : Loads PathPlanner FTC exports and .auto files from the APK assets (or the /sdcard
 *               fallback) and refuses stale exports (CRC).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FTC.trajectory;

import android.content.res.AssetManager;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.LyonLib.FIRST.trajectory.FtcTrajectory;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;

/**
 * F1/F3: loads a PathPlanner FTC trajectory and checks that it is not stale (CRC).
 * 1) APK ASSETS: TeamCode/src/main/assets/pathplanner/{ftc/&lt;name&gt;.csv, paths/&lt;name&gt;.path, settings.json}
 * 2) FALLBACK (F3) if absent from the assets: /sdcard/FIRST/lyonlib/pathplanner/ (same tree, via adb push, without
 *    rebuilding the APK). The source actually used is returned by lastSource().
 * Priority to the assets: what was built and reviewed wins. A STALE file is refused, never silently replaced by the
 * other copy. Call in init() only (file I/O). Names are case-sensitive.
 */
public final class FtcTrajectoryAssets
{
    public static final String SDCARD_DIR = "/sdcard/FIRST/lyonlib/pathplanner/";
    private static String lastSource = "-";

    private FtcTrajectoryAssets() {}

    public static FtcTrajectory load(HardwareMap hw, String name) throws IOException
    {
        return load(hw, name, null);
    }

    /**
     * C1: same as {@link #load(HardwareMap, String)}, but when {@code warnings} is not null a STALE export (CRC of the
     * .path or settings.json changed since the export) is still loaded and the problem is added to {@code warnings}
     * instead of being refused. Used by the competition autonomous: running the last exported path is better than
     * not running at all. A missing or unreadable file is still an error (nothing to run).
     */
    public static FtcTrajectory load(HardwareMap hw, String name, java.util.List<String> warnings) throws IOException
    {
        AssetManager am = hw.appContext.getAssets();
        IOException assetError;
        try
        {
            FtcTrajectory t;
            try (InputStream in = am.open("pathplanner/ftc/" + name + ".csv")) { t = FtcTrajectory.parse(in); }
            try { t.verify(readAll(am.open("pathplanner/paths/" + name + ".path")), readAll(am.open("pathplanner/settings.json"))); }
            catch (IOException stale)
            {
                if (warnings == null) throw stale;
                warnings.add("'" + name + "' : " + stale.getMessage()); // C1: competition: warn, keep the export
            }
            lastSource = "assets de l'APK";
            return t;
        }
        catch (IOException e)
        {
            assetError = e;
            if (e.getMessage() != null && e.getMessage().startsWith("PERIME")) throw e; // file found but stale: do not hide it behind the fallback
        }
        File dir = new File(SDCARD_DIR);
        File csv = new File(dir, "ftc/" + name + ".csv");
        if (!csv.exists())
            throw new IOException("introuvable dans les assets (" + assetError.getMessage() + ") ni dans " + csv.getPath());
        FtcTrajectory t;
        try (InputStream in = new FileInputStream(csv)) { t = FtcTrajectory.parse(in); }
        try { t.verify(readAll(new FileInputStream(new File(dir, "paths/" + name + ".path"))), readAll(new FileInputStream(new File(dir, "settings.json")))); }
        catch (IOException stale)
        {
            if (warnings == null) throw stale;
            warnings.add("'" + name + "' : " + stale.getMessage()); // C1
        }
        lastSource = SDCARD_DIR;
        return t;
    }

    public static String lastSource() { return lastSource; }

    /** F6: names of the exported paths (without .csv), found in the assets AND in the fallback directory. */
    public static java.util.List<String> listPaths(HardwareMap hw)
    {
        java.util.TreeSet<String> names = new java.util.TreeSet<>();
        try
        {
            String[] a = hw.appContext.getAssets().list("pathplanner/ftc");
            if (a != null) for (String f : a) if (f.endsWith(".csv")) names.add(f.substring(0, f.length() - 4));
        }
        catch (IOException ignored) { }
        File[] files = new File(SDCARD_DIR, "ftc").listFiles();
        if (files != null) for (File f : files) if (f.getName().endsWith(".csv")) names.add(f.getName().substring(0, f.getName().length() - 4));
        return new java.util.ArrayList<>(names);
    }

    /** G2: names of the PathPlanner autos (pathplanner/autos/*.auto, without extension), assets AND fallback directory. */
    public static java.util.List<String> listAutos(HardwareMap hw)
    {
        java.util.TreeSet<String> names = new java.util.TreeSet<>();
        try
        {
            String[] a = hw.appContext.getAssets().list("pathplanner/autos");
            if (a != null) for (String f : a) if (f.endsWith(".auto")) names.add(f.substring(0, f.length() - 5));
        }
        catch (IOException ignored) { }
        File[] files = new File(SDCARD_DIR, "autos").listFiles();
        if (files != null) for (File f : files) if (f.getName().endsWith(".auto")) names.add(f.getName().substring(0, f.getName().length() - 5));
        return new java.util.ArrayList<>(names);
    }

    /** G2: text of a PathPlanner auto (assets first, then the fallback directory). */
    public static String loadAutoText(HardwareMap hw, String name) throws IOException
    {
        byte[] b;
        try
        {
            b = readAll(hw.appContext.getAssets().open("pathplanner/autos/" + name + ".auto"));
            lastSource = "assets de l'APK";
        }
        catch (IOException e)
        {
            File f = new File(SDCARD_DIR, "autos/" + name + ".auto");
            if (!f.exists()) throw new IOException("autonome '" + name + "' introuvable (assets pathplanner/autos ni " + f.getPath() + ")");
            b = readAll(new FileInputStream(f));
            lastSource = SDCARD_DIR;
        }
        return new String(b, java.nio.charset.Charset.forName("UTF-8"));
    }

    static byte[] readAll(InputStream in0) throws IOException
    {
        try (InputStream in = in0)
        {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buf = new byte[4096];
            for (int n; (n = in.read(buf)) > 0; ) out.write(buf, 0, n);
            return out.toByteArray();
        }
    }
}
