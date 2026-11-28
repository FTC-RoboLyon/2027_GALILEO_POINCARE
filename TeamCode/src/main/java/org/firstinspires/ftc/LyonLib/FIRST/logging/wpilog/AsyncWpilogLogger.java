/*******************************************************************************
 *
 * File        : AsyncWpilogLogger.java (v1.1)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Non-blocking WPILOG logger: the control loop only encodes into
 *               memory; a background thread writes the file.
 *               v1.1: inDirectory(...) (replaces WpilogFileLogger, removed).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.logging.wpilog;

import org.firstinspires.ftc.LyonLib.FIRST.logging.common.RealtimeLogger;


import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;

/**
 * WPILOG logger designed not to disturb the control loop.
 *
 * <h2>How it works</h2>
 * <ul>
 *   <li>log...(): encodes the value into the current in-memory cycle buffer
 *       (no I/O, no lock, no allocation once warmed up, except String values).</li>
 *   <li>flush(), called ONCE at the end of each loop: hands the cycle buffer to the
 *       writer thread through a bounded queue and takes an empty one from a pool.
 *       Never blocks: if the writer is late and no buffer is free, the cycle is
 *       DROPPED and counted (Log/DroppedCycles), the loop is never slowed down.</li>
 *   <li>Writer thread: writes buffers to the file, pushes to the OS every
 *       {@code filePushPeriodMs}, forces to flash (fsync) every {@code syncPeriodMs}
 *       so a power cut loses at most about one second.</li>
 * </ul>
 *
 * <h2>Timestamps</h2>
 * Microseconds since the logger was opened. All values of one cycle share the
 * timestamp set by {@link #beginCycle()} (or the first value of the cycle).
 *
 * <h2>Self-diagnostics logged every cycle</h2>
 * Log/CycleBytes, Log/EncodeUs (time spent in log calls during the cycle),
 * Log/QueueDepth, Log/DroppedCycles, Log/WriteErrors, Log/BytesWritten.
 *
 * <h2>Usage</h2>
 * <pre>
 *   RealtimeLogger log = AsyncWpilogLogger.inDirectory("/sdcard/FIRST/lyonlib/logs", "MyOpMode");
 *   // every loop: log.beginCycle(); log.log("Key", value); ... ; log.flush();
 *   // stop() : log.close();
 * </pre>
 * In the robot OpModes, prefer teamcode LogFactory.open(...), which also writes the configuration and metadata.
 *
 * <p>Threading: ONE producer thread (the OpMode thread). Pure Java 8
 * (java.io, java.util.concurrent): no Android / FTC SDK / WPILib dependency.
 */
public final class AsyncWpilogLogger implements RealtimeLogger
{
    /** Tunables (defaults sized for ~50 Hz and a few hundred signals). */
    public static final class Options
    {
        public int bufferCount = 32;              // cycles that can wait for the writer
        public int initialBufferBytes = 16 * 1024;
        public long filePushPeriodMs = 250;       // OS write period
        public long syncPeriodMs = 1000;          // fsync period (power-cut safety)
        public boolean poseAsDoubleArray = false; // also log poses as double[3] under key + "_array"
        public boolean measureEncodeTime = true;  // Log/EncodeUs
        public String extraHeader = "LyonLib";
    }

    private static final class Entry
    {
        final int id;
        final String type;
        boolean started;

        Entry(int id, String type)
        {
            this.id = id;
            this.type = type;
        }
    }

    // ---- Producer side (control thread) ----
    private final Options options;
    private final File file;
    private final long t0Nanos = System.nanoTime();
    private final HashMap<String, Entry> entries = new HashMap<>();
    private final ArrayList<Entry> startedThisCycle = new ArrayList<>();
    private final HashSet<String> mismatchReported = new HashSet<>();
    private int nextId = 1;
    private ByteBuf cur;
    private long cycleTsUs = -1;
    private long lastTsUs = 0;
    private long encodeNanos = 0;
    private boolean schemasPublished = false;
    private boolean schemasPublishedThisCycle = false;
    private long droppedCycles = 0;
    private long eventCount = 0;
    private boolean closed = false;

    // ---- Shared with the writer ----
    private final ArrayBlockingQueue<ByteBuf> ready;
    private final ArrayBlockingQueue<ByteBuf> free;
    private final AtomicLong bytesWritten = new AtomicLong();
    private final AtomicInteger writeErrors = new AtomicInteger();
    private volatile String lastWriteError = null;
    private volatile boolean stopRequested = false;
    private final Thread writer;
    private final FileOutputStream fos;
    private final BufferedOutputStream out;

    /**
     * Opens dir/prefix_yyyyMMdd_HHmmss.wpilog (never overwrites) and starts the writer.
     * Called during OpMode init, not in the loop (creates a file).
     */
    public static AsyncWpilogLogger open(File dir, String prefix, Options options) throws IOException
    {
        if (!dir.exists() && !dir.mkdirs())
        {
            throw new IOException("Impossible de creer " + dir);
        }
        String base = prefix + "_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.ROOT).format(new Date());
        File f = new File(dir, base + ".wpilog");
        int n = 1;
        while (f.exists()) f = new File(dir, base + "_" + (n++) + ".wpilog");
        return new AsyncWpilogLogger(f, options == null ? new Options() : options);
    }

    /**
     * Shortcut (same usage as the removed WpilogFileLogger.inDirectory): default options,
     * file prefix_yyyyMMdd_HHmmss.wpilog, never overwritten. Throws UncheckedIOException if the
     * directory or the file cannot be created.
     */
    public static AsyncWpilogLogger inDirectory(String directory, String prefix)
    {
        try
        {
            return open(new File(directory), prefix, new Options());
        }
        catch (IOException e)
        {
            throw new java.io.UncheckedIOException("Impossible d'ouvrir le WPILOG dans " + directory, e);
        }
    }

    /** Same, with the prefix "FTC". */
    public static AsyncWpilogLogger inDirectory(String directory)
    {
        return inDirectory(directory, "FTC");
    }

    private AsyncWpilogLogger(File file, Options options) throws IOException
    {
        this.file = file;
        this.options = options;
        int count = Math.max(2, options.bufferCount);
        ready = new ArrayBlockingQueue<>(count);
        free = new ArrayBlockingQueue<>(count);
        for (int i = 0; i < count - 1; i++) free.add(new ByteBuf(options.initialBufferBytes));
        cur = new ByteBuf(options.initialBufferBytes);

        fos = new FileOutputStream(file);
        out = new BufferedOutputStream(fos, 64 * 1024);
        ByteBuf h = new ByteBuf(64);
        WpiLogEncoder.header(h, options.extraHeader);
        out.write(h.array(), 0, h.size());
        out.flush();
        bytesWritten.addAndGet(h.size());

        writer = new Thread(new Runnable()
        {
            @Override
            public void run()
            {
                writerLoop();
            }
        }, "LyonLib-WpilogWriter");
        writer.setDaemon(true);
        writer.setPriority(Thread.NORM_PRIORITY - 1);
        writer.start();
    }

    // =========================================================================
    // RealtimeLogger
    // =========================================================================

    @Override
    public void beginCycle()
    {
        long ts = (System.nanoTime() - t0Nanos) / 1000L;
        cycleTsUs = Math.max(ts, lastTsUs);
    }

    @Override
    public void log(String key, double value)
    {
        long s = startTimer();
        Entry e = entry(key, WpiLogEncoder.TYPE_DOUBLE);
        if (e != null) WpiLogEncoder.putDouble(cur, e.id, value, ts());
        stopTimer(s);
    }

    @Override
    public void log(String key, boolean value)
    {
        long s = startTimer();
        Entry e = entry(key, WpiLogEncoder.TYPE_BOOLEAN);
        if (e != null) WpiLogEncoder.putBoolean(cur, e.id, value, ts());
        stopTimer(s);
    }

    @Override
    public void log(String key, double[] values)
    {
        if (values == null) return;
        long s = startTimer();
        Entry e = entry(key, WpiLogEncoder.TYPE_DOUBLE_ARRAY);
        if (e != null) WpiLogEncoder.putDoubles(cur, e.id, values, ts());
        stopTimer(s);
    }

    @Override
    public void log(String key, String value)
    {
        long s = startTimer();
        Entry e = entry(key, WpiLogEncoder.TYPE_STRING);
        if (e != null) WpiLogEncoder.putBytes(cur, e.id, (value == null ? "null" : value).getBytes(WpiLogEncoder.UTF8), ts());
        stopTimer(s);
    }

    @Override
    public void logInt(String key, long value)
    {
        long s = startTimer();
        Entry e = entry(key, WpiLogEncoder.TYPE_INT64);
        if (e != null) WpiLogEncoder.putInt64(cur, e.id, value, ts());
        stopTimer(s);
    }

    @Override
    public void logPose(String key, double x, double y, double headingRad)
    {
        long s = startTimer();
        publishSchemasIfNeeded();
        Entry e = entry(key, WpiLogEncoder.TYPE_POSE2D);
        if (e != null) WpiLogEncoder.putPose2d(cur, e.id, x, y, headingRad, ts());
        if (options.poseAsDoubleArray)
        {
            Entry a = entry(key + "_array", WpiLogEncoder.TYPE_DOUBLE_ARRAY);
            if (a != null)
            {
                WpiLogEncoder.recordHeaderAndTriple(cur, a.id, x, y, headingRad, ts());
            }
        }
        stopTimer(s);
    }

    @Override
    public void event(String category, String message)
    {
        eventCount++;
        String m = message == null ? "" : message;
        log("Events/" + category, m);
        log("Events/All", "[" + category + "] " + m);
    }

    /** Session information shown under Metadata/ in AdvantageScope. Call at init. */
    public void metadata(String key, String value)
    {
        log("Metadata/" + key, value);
    }

    /** Ends the cycle: self-diagnostics then hand-off to the writer. Never blocks. */
    @Override
    public void flush()
    {
        if (closed) return;
        long encUs = encodeNanos / 1000L;
        encodeNanos = 0;
        boolean measure = options.measureEncodeTime;
        options.measureEncodeTime = false; // do not count the diagnostics themselves
        logInt("Log/EncodeUs", encUs);
        logInt("Log/CycleBytes", cur.size());
        logInt("Log/QueueDepth", ready.size());
        logInt("Log/DroppedCycles", droppedCycles);
        logInt("Log/WriteErrors", writeErrors.get());
        logInt("Log/BytesWritten", bytesWritten.get());
        options.measureEncodeTime = measure;

        ByteBuf next = free.poll();
        if (next == null)
        {
            // Writer late and pool empty: drop this cycle instead of blocking the loop.
            droppedCycles++;
            for (Entry e : startedThisCycle) e.started = false; // re-declare later
            if (schemasPublishedThisCycle) schemasPublished = false;
            cur.clear();
        }
        else
        {
            ready.offer(cur); // capacity = pool size: always accepted
            cur = next;
        }
        startedThisCycle.clear();
        schemasPublishedThisCycle = false;
        if (cycleTsUs >= 0) lastTsUs = cycleTsUs;
        cycleTsUs = -1;
    }

    /** Flushes the last cycle, stops the writer (max ~2 s), closes the file. Idempotent. */
    public void close()
    {
        if (closed) return;
        flush();
        closed = true;
        stopRequested = true;
        try
        {
            writer.join(2000);
        }
        catch (InterruptedException e)
        {
            Thread.currentThread().interrupt();
        }
        if (writer.isAlive())
        {
            writer.interrupt();
        }
    }

    // ---- Status (telemetry) ------------------------------------------------------

    public File getFile() { return file; }
    public long getBytesWritten() { return bytesWritten.get(); }
    public long getDroppedCycles() { return droppedCycles; }
    public int getWriteErrors() { return writeErrors.get(); }
    public String getLastWriteError() { return lastWriteError; }
    public int getQueueDepth() { return ready.size(); }
    public long getEventCount() { return eventCount; }
    public boolean isClosed() { return closed; }

    // =========================================================================
    // Internals
    // =========================================================================

    private long ts()
    {
        if (cycleTsUs < 0) beginCycle();
        return cycleTsUs;
    }

    private long startTimer()
    {
        return options.measureEncodeTime ? System.nanoTime() : 0L;
    }

    private void stopTimer(long start)
    {
        if (options.measureEncodeTime) encodeNanos += System.nanoTime() - start;
    }

    private Entry entry(String key, String type)
    {
        if (closed) return null;
        Entry e = entries.get(key);
        if (e == null)
        {
            e = new Entry(nextId++, type);
            entries.put(key, e);
        }
        else if (!e.type.equals(type))
        {
            if (mismatchReported.add(key))
            {
                // Logged once: the same key must always carry the same type.
                Entry err = entry("Events/Errors", WpiLogEncoder.TYPE_STRING);
                if (err != null)
                {
                    WpiLogEncoder.putBytes(cur, err.id, ("type incoherent pour " + key + " : " + e.type
                            + " puis " + type + " (valeur ignoree)").getBytes(WpiLogEncoder.UTF8), ts());
                }
            }
            return null;
        }
        if (!e.started)
        {
            WpiLogEncoder.start(cur, e.id, key, type, "", ts());
            e.started = true;
            startedThisCycle.add(e);
        }
        return e;
    }

    private void publishSchemasIfNeeded()
    {
        if (schemasPublished) return;
        for (String[] s : WpiLogEncoder.POSE2D_SCHEMAS)
        {
            Entry e = entry(s[0], WpiLogEncoder.TYPE_STRUCT_SCHEMA);
            if (e != null) WpiLogEncoder.putBytes(cur, e.id, s[1].getBytes(WpiLogEncoder.UTF8), ts());
        }
        schemasPublished = true;
        schemasPublishedThisCycle = true;
    }

    private void writerLoop()
    {
        long lastPush = System.nanoTime();
        long lastSync = lastPush;
        long pushNs = options.filePushPeriodMs * 1_000_000L;
        long syncNs = options.syncPeriodMs * 1_000_000L;
        while (true)
        {
            ByteBuf b = null;
            try
            {
                b = ready.poll(50, TimeUnit.MILLISECONDS);
            }
            catch (InterruptedException e)
            {
                stopRequested = true;
            }
            if (b != null)
            {
                try
                {
                    out.write(b.array(), 0, b.size());
                    bytesWritten.addAndGet(b.size());
                }
                catch (IOException e)
                {
                    writeErrors.incrementAndGet();
                    lastWriteError = e.getMessage();
                }
                b.clear();
                free.offer(b);
            }
            long now = System.nanoTime();
            try
            {
                if (now - lastPush >= pushNs)
                {
                    out.flush();
                    lastPush = now;
                }
                if (now - lastSync >= syncNs)
                {
                    fos.getFD().sync();
                    lastSync = now;
                }
            }
            catch (IOException e)
            {
                writeErrors.incrementAndGet();
                lastWriteError = e.getMessage();
            }
            if (stopRequested && ready.isEmpty()) break;
        }
        try
        {
            out.flush();
            fos.getFD().sync();
            out.close();
        }
        catch (IOException e)
        {
            writeErrors.incrementAndGet();
            lastWriteError = e.getMessage();
        }
    }
}
