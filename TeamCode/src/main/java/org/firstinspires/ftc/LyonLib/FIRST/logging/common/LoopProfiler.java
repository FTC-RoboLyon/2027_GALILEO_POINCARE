/*******************************************************************************
 *
 * File        : LoopProfiler.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Loop period and per-section latency measurement (I2C reads,
 *               fusion, control, logging...), logged every cycle.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.logging.common;

import java.util.LinkedHashMap;

/**
 * Usage, once per loop:
 * <pre>
 *   profiler.startCycle();          // top of the loop
 *   readPinpoint();  profiler.mark("Pinpoint");
 *   fuse();          profiler.mark("Fusion");
 *   profiler.endCycle(logger);      // logs Loop/... then call logger.flush()
 * </pre>
 * Signals: Loop/PeriodMs (start to start), Loop/WorkMs (start to endCycle),
 * Loop/Section/&lt;name&gt;Ms, Loop/MaxPeriodMs, Loop/Overruns (period &gt; threshold),
 * Loop/Count. Section names are free; keep them stable.
 *
 * <p>Pure Java. One thread. No allocation after the first cycle.
 */
public final class LoopProfiler
{
    private static final class Section
    {
        final String key;
        double ms;

        Section(String key)
        {
            this.key = key;
        }
    }

    private final String prefix;
    private final double overrunMs;
    private final LinkedHashMap<String, Section> sections = new LinkedHashMap<>();

    private long cycleStart = -1;
    private long lastMark;
    private double lastPeriodMs = 0;
    private double lastWorkMs = 0;
    private double maxPeriodMs = 0;
    private double meanPeriodMs = 0; // running mean
    private long count = 0;
    private long overruns = 0;

    /**
     * @param prefix    signal prefix, usually "Loop"
     * @param overrunMs a period above this counts as an overrun (e.g. safety.loopMaxMs)
     */
    public LoopProfiler(String prefix, double overrunMs)
    {
        this.prefix = prefix;
        this.overrunMs = overrunMs;
    }

    public void startCycle()
    {
        long now = System.nanoTime();
        if (cycleStart >= 0)
        {
            lastPeriodMs = (now - cycleStart) / 1e6;
            count++;
            meanPeriodMs += (lastPeriodMs - meanPeriodMs) / count;
            if (lastPeriodMs > maxPeriodMs) maxPeriodMs = lastPeriodMs;
            if (lastPeriodMs > overrunMs) overruns++;
        }
        cycleStart = now;
        lastMark = now;
        for (Section s : sections.values()) s.ms = 0;
    }

    /** Time elapsed since the previous mark (or the cycle start) is added to {@code name}. */
    public void mark(String name)
    {
        long now = System.nanoTime();
        Section s = sections.get(name);
        if (s == null)
        {
            s = new Section(prefix + "/Section/" + name + "Ms");
            sections.put(name, s);
        }
        s.ms += (now - lastMark) / 1e6;
        lastMark = now;
    }

    /** Logs the cycle's timings. Call just before logger.flush(). */
    public void endCycle(RealtimeLogger log)
    {
        lastWorkMs = cycleStart >= 0 ? (System.nanoTime() - cycleStart) / 1e6 : 0;
        log.log(prefix + "/PeriodMs", lastPeriodMs);
        log.log(prefix + "/WorkMs", lastWorkMs);
        log.log(prefix + "/MaxPeriodMs", maxPeriodMs);
        log.logInt(prefix + "/Overruns", overruns);
        log.logInt(prefix + "/Count", count);
        for (Section s : sections.values()) log.log(s.key, s.ms);
    }

    public double getLastPeriodMs() { return lastPeriodMs; }
    public double getLastWorkMs() { return lastWorkMs; }
    public double getMaxPeriodMs() { return maxPeriodMs; }
    public double getMeanPeriodMs() { return meanPeriodMs; }
    public long getOverruns() { return overruns; }
    public long getCount() { return count; }

    /** Last measured duration of a section (ms), 0 if unknown. */
    public double getSectionMs(String name)
    {
        Section s = sections.get(name);
        return s == null ? 0 : s.ms;
    }

    /** Clears max/mean/overruns (e.g. after a deliberate blocking action). */
    public void resetStats()
    {
        maxPeriodMs = 0;
        meanPeriodMs = 0;
        count = 0;
        overruns = 0;
        cycleStart = -1;
    }
}
