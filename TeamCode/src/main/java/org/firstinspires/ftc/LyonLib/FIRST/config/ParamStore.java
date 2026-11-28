/*******************************************************************************
 *
 * File        : ParamStore.java (v1.2)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Single configuration file: load, validate, save with history,
 *               human-readable report.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.config;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.Charset;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.function.BooleanSupplier;
import java.util.zip.CRC32;

/**
 * Owns the list of parameters and the single configuration file.
 *
 * <p>File format: {@code key=value} lines (java.util.Properties syntax), UTF-8,
 * '#' comments. Decimal point only. Unknown keys are reported (warning) and kept
 * as comments when saving, never silently deleted.
 *
 * <p>Validity ({@link #isValid()}) is false when: a value is unreadable or out
 * of bounds, a cross-check fails, or the file exists but cannot be read.
 * A missing file is VALID (all compiled defaults) but reported.
 *
 * <p>Saving: refused while the store is invalid (the operator must fix the file
 * first, nothing is overwritten). Before replacing the file, the previous version
 * is copied to the history directory. The write is atomic (temp file + rename).
 *
 * <p>Pure Java 8 (java.io, java.util). No Android / FTC SDK dependency.
 */
public final class ParamStore
{
    public enum FileState { NOT_LOADED, MISSING, READ_OK, READ_ERROR }

    private static final Charset UTF8 = Charset.forName("UTF-8");

    private final File file;
    private final File historyDir;
    private final Map<String, Param<?>> params = new LinkedHashMap<>();
    private final Map<String, String> sectionBefore = new LinkedHashMap<>();
    private final List<CrossCheck> crossChecks = new ArrayList<>();
    private final List<CrossCheck> warningChecks = new ArrayList<>();
    private final List<String> warningFailures = new ArrayList<>();
    private final Map<String, String> unknownKeys = new LinkedHashMap<>();
    private final List<String> crossCheckFailures = new ArrayList<>();

    private FileState fileState = FileState.NOT_LOADED;
    private String fileError = null;
    private String pendingSection = null;

    private static final class CrossCheck
    {
        final String description;
        final BooleanSupplier ok;

        CrossCheck(String description, BooleanSupplier ok)
        {
            this.description = description;
            this.ok = ok;
        }
    }

    /**
     * @param file       the configuration file (e.g. /sdcard/FIRST/lyonlib/robot.properties)
     * @param historyDir where previous versions are copied before each save
     */
    public ParamStore(File file, File historyDir)
    {
        this.file = file;
        this.historyDir = historyDir;
    }

    // ---- Registration ----------------------------------------------------------

    /** Starts a titled section (used for comments in the file and the report). */
    public void section(String title)
    {
        pendingSection = title;
    }

    /** Registers a parameter. Duplicate keys or invalid defaults are programming errors. */
    public <P extends Param<?>> P register(P p)
    {
        if (params.containsKey(p.getKey()))
        {
            throw new IllegalStateException("Duplicate parameter key: " + p.getKey());
        }
        String bad = p.checkDefault();
        if (bad != null)
        {
            throw new IllegalStateException("Default of " + p.getKey() + " is invalid: " + bad);
        }
        params.put(p.getKey(), p);
        if (pendingSection != null)
        {
            sectionBefore.put(p.getKey(), pendingSection);
            pendingSection = null;
        }
        return p;
    }

    /** Adds a rule involving several parameters (evaluated after each load / set). */
    public void addCrossCheck(String description, BooleanSupplier ok)
    {
        crossChecks.add(new CrossCheck(description, ok));
    }

    // ---- Load --------------------------------------------------------------------

    /** Reads the file (if any) and validates every parameter. Never throws. */
    public void load()
    {
        unknownKeys.clear();
        fileError = null;

        if (!file.exists())
        {
            for (Param<?> p : params.values()) p.resetToDefault(Param.Status.DEFAULT_FILE_MISSING);
            fileState = FileState.MISSING;
            runCrossChecks();
            return;
        }

        Properties props = new Properties();
        try (InputStreamReader r = new InputStreamReader(new FileInputStream(file), UTF8))
        {
            props.load(r);
        }
        catch (IOException | IllegalArgumentException e)
        {
            for (Param<?> p : params.values()) p.resetToDefault(Param.Status.DEFAULT_FILE_MISSING);
            fileState = FileState.READ_ERROR;
            fileError = e.getClass().getSimpleName() + ": " + e.getMessage();
            runCrossChecks();
            return;
        }

        for (Param<?> p : params.values())
        {
            String text = props.getProperty(p.getKey());
            if (text == null)
            {
                p.resetToDefault(Param.Status.DEFAULT_KEY_MISSING);
            }
            else
            {
                p.loadFromText(text);
            }
        }
        List<String> names = new ArrayList<>(props.stringPropertyNames());
        Collections.sort(names);
        for (String k : names)
        {
            if (!params.containsKey(k)) unknownKeys.put(k, props.getProperty(k));
        }
        fileState = FileState.READ_OK;
        runCrossChecks();
    }

    /**
     * Adds a rule whose violation is only a WARNING: reported in getIssues() ("AVERT"),
     * in the logs and on screen, but the configuration stays VALID (no lock).
     */
    public void addWarningCheck(String description, BooleanSupplier ok)
    {
        warningChecks.add(new CrossCheck(description, ok));
    }

    /** Re-evaluates the cross-checks (call after trySet on several parameters). */
    public void runCrossChecks()
    {
        crossCheckFailures.clear();
        for (CrossCheck c : crossChecks)
        {
            boolean ok;
            try
            {
                ok = c.ok.getAsBoolean();
            }
            catch (RuntimeException e)
            {
                ok = false;
            }
            if (!ok) crossCheckFailures.add(c.description);
        }
        warningFailures.clear();
        for (CrossCheck c : warningChecks)
        {
            boolean ok;
            try
            {
                ok = c.ok.getAsBoolean();
            }
            catch (RuntimeException e)
            {
                ok = false;
            }
            if (!ok) warningFailures.add(c.description);
        }
    }

    // ---- State -------------------------------------------------------------------

    public boolean isValid()
    {
        if (fileState == FileState.READ_ERROR || fileState == FileState.NOT_LOADED) return false;
        if (!crossCheckFailures.isEmpty()) return false;
        for (Param<?> p : params.values())
        {
            if (p.isError()) return false;
        }
        return true;
    }

    public FileState getFileState() { return fileState; }
    public File getFile() { return file; }
    public List<Param<?>> getParams() { return new ArrayList<>(params.values()); }
    public Param<?> find(String key) { return params.get(key); }
    public Map<String, String> getUnknownKeys() { return Collections.unmodifiableMap(unknownKeys); }

    /** Errors first (block autonomous use), then warnings. One line each. */
    public List<String> getIssues()
    {
        List<String> out = new ArrayList<>();
        if (fileState == FileState.NOT_LOADED) out.add("ERREUR: configuration non chargee");
        if (fileState == FileState.READ_ERROR) out.add("ERREUR: fichier illisible: " + fileError);
        for (Param<?> p : params.values())
        {
            if (p.isError()) out.add("ERREUR: " + p.getKey() + ": " + p.getIssue());
        }
        for (String c : crossCheckFailures) out.add("ERREUR: regle non respectee: " + c);
        if (fileState == FileState.MISSING) out.add("AVERT: fichier absent, valeurs par defaut compilees");
        for (String w : warningFailures) out.add("AVERT: " + w);
        int missing = count(Param.Status.DEFAULT_KEY_MISSING);
        if (missing > 0) out.add("AVERT: " + missing + " cle(s) absente(s) du fichier -> defaut");
        for (Map.Entry<String, String> e : unknownKeys.entrySet())
        {
            out.add("AVERT: cle inconnue ignoree: " + e.getKey() + "=" + e.getValue());
        }
        return out;
    }

    /** Active warnings (non-blocking rules), one line each. */
    public List<String> getWarnings()
    {
        return new ArrayList<>(warningFailures);
    }

    public int count(Param.Status s)
    {
        int n = 0;
        for (Param<?> p : params.values()) if (p.getStatus() == s) n++;
        return n;
    }

    public int errorCount()
    {
        int n = crossCheckFailures.size() + (fileState == FileState.READ_ERROR ? 1 : 0);
        for (Param<?> p : params.values()) if (p.isError()) n++;
        return n;
    }

    /** CRC32 of the active "key=value" set: identifies a configuration in logs and reports. */
    public String checksum()
    {
        CRC32 crc = new CRC32();
        for (Param<?> p : params.values())
        {
            crc.update((p.getKey() + "=" + formatValue(p) + "\n").getBytes(UTF8));
        }
        return String.format(Locale.ROOT, "%08X", crc.getValue());
    }

    @SuppressWarnings({"unchecked", "rawtypes"})
    public static String formatValue(Param p)
    {
        return p.format(p.get());
    }

    /** Parameters whose value in effect differs from the compiled default ("key: value (default d)"; the report text itself is French). */
    public List<String> differencesFromDefaults()
    {
        List<String> out = new ArrayList<>();
        for (Param<?> p : params.values())
        {
            String v = formatValue(p);
            String d = formatDefault(p);
            if (!v.equals(d)) out.add(p.getKey() + " = " + v + " (defaut " + d + ")");
        }
        return out;
    }

    // ---- Save --------------------------------------------------------------------

    /**
     * Writes the values in effect to the file.
     *
     * @return the history backup of the previous file, or null if there was none
     * @throws IllegalStateException if the store is invalid (fix the file first)
     * @throws IOException           on a write failure (the previous file is untouched)
     */
    public File save(String reason) throws IOException
    {
        if (!isValid() && fileState != FileState.MISSING)
        {
            throw new IllegalStateException("Sauvegarde refusee: configuration invalide (" + errorCount() + " erreur(s)).");
        }
        if (!isValid())
        {
            // File missing but a cross-check fails: defaults are inconsistent -> refuse too.
            throw new IllegalStateException("Sauvegarde refusee: valeurs par defaut incoherentes.");
        }
        File dir = file.getAbsoluteFile().getParentFile();
        if (dir != null && !dir.exists() && !dir.mkdirs())
        {
            throw new IOException("Impossible de creer " + dir);
        }

        File backup = null;
        if (file.exists())
        {
            if (!historyDir.exists() && !historyDir.mkdirs())
            {
                throw new IOException("Impossible de creer " + historyDir);
            }
            String base = file.getName().replace(".properties", "");
            backup = new File(historyDir, base + "_" + stamp() + ".properties");
            int n = 1;
            while (backup.exists())
            {
                backup = new File(historyDir, base + "_" + stamp() + "_" + (n++) + ".properties");
            }
            copy(file, backup);
        }

        File tmp = new File(file.getPath() + ".tmp");
        try (FileOutputStream fos = new FileOutputStream(tmp);
             Writer w = new OutputStreamWriter(fos, UTF8))
        {
            w.write(toFileText(reason));
            w.flush();
            fos.getFD().sync(); // the data is on the flash before the rename
        }
        if (!tmp.renameTo(file))
        {
            // Some filesystems refuse to rename over an existing file.
            if (!file.delete() || !tmp.renameTo(file))
            {
                throw new IOException("Echec du renommage " + tmp + " -> " + file);
            }
        }
        // After a successful save the file holds exactly the values in effect.
        load();
        return backup;
    }

    /** Full file content: ordered, commented (unit, bounds, description). */
    public String toFileText(String reason)
    {
        StringBuilder b = new StringBuilder();
        b.append("# LyonLib - configuration robot (fichier unique, modifiable sans recompiler)\n");
        b.append("# Ecrit le ").append(humanDate()).append(" - motif : ").append(oneLine(reason)).append('\n');
        b.append("# Regles : un parametre par ligne cle=valeur ; point decimal ; true/false ;\n");
        b.append("#          valeur hors bornes => valeur par defaut + configuration INVALIDE.\n");
        for (Param<?> p : params.values())
        {
            String title = sectionBefore.get(p.getKey());
            if (title != null)
            {
                b.append("\n# ==== ").append(title).append(" ====\n");
            }
            b.append("# ").append(p.getDescription());
            if (!p.getUnit().isEmpty()) b.append(" | unite: ").append(p.getUnit());
            b.append(" | bornes: ").append(p.describeBounds());
            b.append(" | defaut: ").append(formatDefault(p)).append('\n');
            b.append(p.getKey()).append('=').append(formatValue(p)).append('\n');
        }
        if (!unknownKeys.isEmpty())
        {
            b.append("\n# ==== Cles inconnues conservees en commentaire (non utilisees) ====\n");
            for (Map.Entry<String, String> e : unknownKeys.entrySet())
            {
                b.append("#UNKNOWN ").append(e.getKey()).append('=').append(oneLine(e.getValue())).append('\n');
            }
        }
        return b.toString();
    }

    @SuppressWarnings({"unchecked", "rawtypes"})
    public static String formatDefault(Param p)
    {
        return p.format(p.getDefault());
    }

    // ---- Report ------------------------------------------------------------------

    /** Human readable report (telemetry pages, report files). */
    public String report(String title)
    {
        StringBuilder b = new StringBuilder();
        b.append("=== ").append(title).append(" ===\n");
        b.append("Date        : ").append(humanDate()).append('\n');
        b.append("Fichier     : ").append(file.getPath()).append(" (").append(fileState).append(")\n");
        b.append("Valide      : ").append(isValid() ? "OUI" : "NON").append('\n');
        b.append("Somme CRC32 : ").append(checksum()).append('\n');
        b.append("Parametres  : ").append(params.size())
         .append(" | lus ").append(count(Param.Status.LOADED))
         .append(" | defaut ").append(count(Param.Status.DEFAULT_FILE_MISSING) + count(Param.Status.DEFAULT_KEY_MISSING))
         .append(" | modifies ").append(count(Param.Status.SET_AT_RUNTIME))
         .append(" | erreurs ").append(errorCount()).append('\n');
        List<String> issues = getIssues();
        if (!issues.isEmpty())
        {
            b.append("--- Problemes ---\n");
            for (String s : issues) b.append(s).append('\n');
        }
        b.append("--- Valeurs en vigueur ---\n");
        for (Param<?> p : params.values())
        {
            b.append(String.format(Locale.ROOT, "%-42s = %-22s %-8s [%s]\n",
                    p.getKey(), formatValue(p), p.getUnit(), p.getStatus()));
        }
        return b.toString();
    }

    /** Writes {@link #report(String)} to dir/name_timestamp.txt and returns the file. */
    public File writeReport(File dir, String name, String title) throws IOException
    {
        if (!dir.exists() && !dir.mkdirs()) throw new IOException("Impossible de creer " + dir);
        File out = new File(dir, name + "_" + stamp() + ".txt");
        try (Writer w = new OutputStreamWriter(new FileOutputStream(out), UTF8))
        {
            w.write(report(title));
        }
        return out;
    }

    // ---- Helpers -----------------------------------------------------------------

    public static String stamp()
    {
        return new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.ROOT).format(new Date());
    }

    private static String humanDate()
    {
        return new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.ROOT).format(new Date());
    }

    private static String oneLine(String s)
    {
        return s == null ? "" : s.replace('\n', ' ').replace('\r', ' ');
    }

    private static void copy(File from, File to) throws IOException
    {
        try (FileInputStream in = new FileInputStream(from);
             FileOutputStream out = new FileOutputStream(to))
        {
            byte[] buf = new byte[8192];
            int n;
            while ((n = in.read(buf)) > 0) out.write(buf, 0, n);
            out.getFD().sync();
        }
    }

    /** Reads a text file (used by tests and tools). */
    public static String readText(File f) throws IOException
    {
        StringBuilder b = new StringBuilder();
        try (BufferedReader r = new BufferedReader(new InputStreamReader(new FileInputStream(f), UTF8)))
        {
            String line;
            while ((line = r.readLine()) != null) b.append(line).append('\n');
        }
        return b.toString();
    }
}
