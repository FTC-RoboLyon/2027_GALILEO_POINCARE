/*******************************************************************************
 *
 * File        : Param.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : One named, typed, bounded configuration parameter.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.config;

/**
 * One configuration parameter: key, unit, description, compiled default value,
 * validation bounds, and the value currently in effect.
 *
 * <p>Pure Java 8, no Android / FTC SDK dependency (testable on a PC).
 *
 * <p>Rule: the value in effect ({@link #get()}) is ALWAYS valid. When the file
 * holds an invalid value, the default is used and the status records the error,
 * so the owner ({@link ParamStore#isValid()}) can refuse to run autonomous code.
 */
public abstract class Param<T>
{
    /** Where the value in effect comes from. */
    public enum Status
    {
        DEFAULT_FILE_MISSING, // no file: compiled default
        DEFAULT_KEY_MISSING,  // file read, key absent: compiled default
        LOADED,               // read from the file and valid
        OUT_OF_RANGE,         // file value outside bounds: default used (ERROR)
        PARSE_ERROR,          // file value unreadable: default used (ERROR)
        SET_AT_RUNTIME        // changed by code (calibration) since loading
    }

    private final String key;
    private final String unit;
    private final String description;
    private final T defaultValue;

    private T value;
    private Status status = Status.DEFAULT_FILE_MISSING;
    private String fileText = null; // raw text found in the file, if any
    private String issue = null;    // human readable problem, if any

    protected Param(String key, String unit, T defaultValue, String description)
    {
        if (key == null || key.isEmpty() || key.contains("=") || key.contains(" "))
        {
            throw new IllegalArgumentException("Invalid parameter key: '" + key + "'");
        }
        this.key = key;
        this.unit = unit == null ? "" : unit;
        this.description = description == null ? "" : description;
        this.defaultValue = defaultValue;
        this.value = defaultValue;
    }

    // ---- Type-specific behaviour ------------------------------------------

    /** Parses file text. Throws IllegalArgumentException with a clear message. */
    protected abstract T parse(String text);

    /** Formats a value for the file (locale independent, round-trips with parse). */
    public abstract String format(T v);

    /** Returns null if the value is acceptable, otherwise the reason. */
    protected abstract String check(T v);

    /** Bounds or allowed values, for the file comments and the report. */
    public abstract String describeBounds();

    // ---- Accessors -----------------------------------------------------------

    public final T get() { return value; }
    public final T getDefault() { return defaultValue; }
    public final String getKey() { return key; }
    public final String getUnit() { return unit; }
    public final String getDescription() { return description; }
    public final Status getStatus() { return status; }
    public final String getIssue() { return issue; }
    public final String getFileText() { return fileText; }

    public final boolean isError()
    {
        return status == Status.OUT_OF_RANGE || status == Status.PARSE_ERROR;
    }

    /**
     * Changes the value at runtime (e.g. accepted calibration result).
     * Refused (returns false, value unchanged) if the value fails the bounds.
     */
    public final boolean trySet(T newValue)
    {
        if (newValue == null || check(newValue) != null)
        {
            return false;
        }
        value = newValue;
        status = Status.SET_AT_RUNTIME;
        issue = null;
        return true;
    }

    // ---- Called by ParamStore -------------------------------------------------

    final void resetToDefault(Status why)
    {
        value = defaultValue;
        status = why;
        fileText = null;
        issue = null;
    }

    final void loadFromText(String text)
    {
        fileText = text;
        T parsed;
        try
        {
            parsed = parse(text.trim());
        }
        catch (RuntimeException e)
        {
            value = defaultValue;
            status = Status.PARSE_ERROR;
            issue = "valeur illisible '" + text + "' (" + e.getMessage() + ") -> defaut " + format(defaultValue);
            return;
        }
        String reason = check(parsed);
        if (reason != null)
        {
            value = defaultValue;
            status = Status.OUT_OF_RANGE;
            issue = "valeur " + format(parsed) + " refusee (" + reason + ") -> defaut " + format(defaultValue);
            return;
        }
        value = parsed;
        status = Status.LOADED;
        issue = null;
    }

    /** Self-test of the compiled default; returns null if fine. */
    final String checkDefault()
    {
        return defaultValue == null ? "defaut null" : check(defaultValue);
    }

    // =========================================================================
    // Concrete types
    // =========================================================================

    /** Real number with inclusive bounds [min, max]. */
    public static final class DoubleParam extends Param<Double>
    {
        private final double min;
        private final double max;

        public DoubleParam(String key, String unit, double defaultValue, double min, double max, String description)
        {
            super(key, unit, defaultValue, description);
            if (!(min <= max))
            {
                throw new IllegalArgumentException(key + ": min > max");
            }
            this.min = min;
            this.max = max;
        }

        public double min() { return min; }
        public double max() { return max; }

        /** Convenience unboxed getter. */
        public double value() { return get(); }

        @Override
        protected Double parse(String text)
        {
            if (text.contains(","))
            {
                throw new IllegalArgumentException("utiliser le point decimal, pas la virgule");
            }
            double v = Double.parseDouble(text);
            if (Double.isNaN(v) || Double.isInfinite(v))
            {
                throw new IllegalArgumentException("NaN/Infini interdit");
            }
            return v;
        }

        @Override
        public String format(Double v)
        {
            return String.valueOf(v); // Double.toString is locale independent
        }

        @Override
        protected String check(Double v)
        {
            if (v == null || Double.isNaN(v) || Double.isInfinite(v))
            {
                return "non fini";
            }
            if (v < min || v > max)
            {
                return "hors bornes [" + min + " ; " + max + "]";
            }
            return null;
        }

        @Override
        public String describeBounds()
        {
            return "[" + min + " ; " + max + "]";
        }
    }

    /** Integer with inclusive bounds. */
    public static final class IntParam extends Param<Integer>
    {
        private final int min;
        private final int max;

        public IntParam(String key, String unit, int defaultValue, int min, int max, String description)
        {
            super(key, unit, defaultValue, description);
            this.min = min;
            this.max = max;
        }

        public int value() { return get(); }

        @Override
        protected Integer parse(String text)
        {
            return Integer.parseInt(text);
        }

        @Override
        public String format(Integer v)
        {
            return String.valueOf(v);
        }

        @Override
        protected String check(Integer v)
        {
            return (v < min || v > max) ? "hors bornes [" + min + " ; " + max + "]" : null;
        }

        @Override
        public String describeBounds()
        {
            return "[" + min + " ; " + max + "]";
        }
    }

    /** Boolean: only "true" or "false" (case-insensitive) are accepted. */
    public static final class BooleanParam extends Param<Boolean>
    {
        public BooleanParam(String key, boolean defaultValue, String description)
        {
            super(key, "bool", defaultValue, description);
        }

        public boolean value() { return get(); }

        @Override
        protected Boolean parse(String text)
        {
            if (text.equalsIgnoreCase("true")) return Boolean.TRUE;
            if (text.equalsIgnoreCase("false")) return Boolean.FALSE;
            throw new IllegalArgumentException("attendu true ou false");
        }

        @Override
        public String format(Boolean v)
        {
            return v ? "true" : "false";
        }

        @Override
        protected String check(Boolean v)
        {
            return v == null ? "null" : null;
        }

        @Override
        public String describeBounds()
        {
            return "true | false";
        }
    }

    /** Text. If allowed values are given, the value must be one of them. */
    public static final class TextParam extends Param<String>
    {
        private final String[] allowed;

        public TextParam(String key, String defaultValue, String description, String... allowed)
        {
            super(key, "texte", defaultValue, description);
            this.allowed = allowed == null ? new String[0] : allowed.clone();
        }

        @Override
        protected String parse(String text)
        {
            return text;
        }

        @Override
        public String format(String v)
        {
            return v;
        }

        @Override
        protected String check(String v)
        {
            if (v == null || v.isEmpty())
            {
                return "vide";
            }
            if (v.indexOf('\n') >= 0 || v.indexOf('\r') >= 0)
            {
                return "retour a la ligne interdit";
            }
            if (allowed.length == 0)
            {
                return null;
            }
            for (String a : allowed)
            {
                if (a.equals(v)) return null;
            }
            return "valeur non autorisee";
        }

        @Override
        public String describeBounds()
        {
            if (allowed.length == 0) return "texte libre";
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < allowed.length; i++)
            {
                if (i > 0) b.append(" | ");
                b.append(allowed[i]);
            }
            return b.toString();
        }
    }
}
