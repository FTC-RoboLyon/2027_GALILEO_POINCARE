/*******************************************************************************
 *
 * File        : WpiLogEncoder.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Encoder for the WPILOG binary format (WPILib DataLog, v1.0).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.logging.wpilog;

import java.nio.charset.Charset;

/**
 * Stateless WPILOG encoder. ONLY place of the code base that depends on the
 * WPILOG specification (WPILib "datalog.adoc", format version 1.0). No WPILib
 * library is used: the bytes are produced by hand, in pure Java 8.
 *
 * <p>Format summary (all integers little-endian):
 * <pre>
 * file   = "WPILOG" u16 version(0x0100) u32 extraLen extra(UTF-8) record*
 * record = u8 lengths [entryId 1-4 B] [payloadSize 1-4 B] [timestamp_us 1-8 B] payload
 *   lengths bits 0-1 = idLen-1, bits 2-3 = sizeLen-1, bits 4-6 = tsLen-1
 * control record (entry 0): u8 type (0 start, 1 finish, 2 metadata) ...
 *   start = u32 id, u32 len, name, u32 len, type, u32 len, metadata
 * data types used here: double (8 B), int64 (8 B), boolean (1 B), string (UTF-8),
 *   double[] (8 B each), structschema (UTF-8 schema text), struct:Pose2d (3 doubles)
 * </pre>
 *
 * <p>The struct schemas below follow the WPILib struct conventions read by
 * AdvantageScope ("/.schema/struct:Name", type "structschema"). This compatibility
 * is NOT confirmed on your AdvantageScope version: if poses do not show, set
 * {@code log.poseAsDoubleArray=true} in the configuration file.
 */
public final class WpiLogEncoder
{
    private WpiLogEncoder() {}

    public static final Charset UTF8 = Charset.forName("UTF-8");

    public static final String TYPE_DOUBLE = "double";
    public static final String TYPE_INT64 = "int64";
    public static final String TYPE_BOOLEAN = "boolean";
    public static final String TYPE_STRING = "string";
    public static final String TYPE_DOUBLE_ARRAY = "double[]";
    public static final String TYPE_STRUCT_SCHEMA = "structschema";
    public static final String TYPE_POSE2D = "struct:Pose2d";

    /** Schemas published once per file before the first Pose2d (name, schema text). */
    public static final String[][] POSE2D_SCHEMAS = {
            {"/.schema/struct:Translation2d", "double x;double y"},
            {"/.schema/struct:Rotation2d", "double value"},
            {"/.schema/struct:Pose2d", "Translation2d translation;Rotation2d rotation"},
    };

    /** File header with an optional "extra header" text. */
    public static void header(ByteBuf b, String extraHeader)
    {
        byte[] extra = (extraHeader == null ? "" : extraHeader).getBytes(UTF8);
        b.putBytes("WPILOG".getBytes(UTF8));
        b.putLE(0x0100, 2);
        b.putLE(extra.length, 4);
        b.putBytes(extra);
    }

    private static int bytesFor(long v)
    {
        int n = 1;
        while (n < 8 && (v >>> (8 * n)) != 0) n++;
        return n;
    }

    /** Record header: lengths byte, entry id, payload size, timestamp (us, >= 0). */
    public static void recordHeader(ByteBuf b, int entryId, int payloadSize, long timestampUs)
    {
        if (timestampUs < 0) timestampUs = 0;
        int idLen = Math.min(4, bytesFor(entryId & 0xFFFFFFFFL));
        int sizeLen = Math.min(4, bytesFor(payloadSize & 0xFFFFFFFFL));
        int tsLen = bytesFor(timestampUs);
        b.put((idLen - 1) | ((sizeLen - 1) << 2) | ((tsLen - 1) << 4));
        b.putLE(entryId, idLen);
        b.putLE(payloadSize, sizeLen);
        b.putLE(timestampUs, tsLen);
    }

    /** Control "start" record that declares an entry (name, type, metadata). */
    public static void start(ByteBuf b, int entryId, String name, String type, String metadata, long timestampUs)
    {
        byte[] n = name.getBytes(UTF8);
        byte[] t = type.getBytes(UTF8);
        byte[] m = (metadata == null ? "" : metadata).getBytes(UTF8);
        int payload = 1 + 4 + 4 + n.length + 4 + t.length + 4 + m.length;
        recordHeader(b, 0, payload, timestampUs);
        b.put(0); // control type: start
        b.putLE(entryId, 4);
        b.putLE(n.length, 4);
        b.putBytes(n);
        b.putLE(t.length, 4);
        b.putBytes(t);
        b.putLE(m.length, 4);
        b.putBytes(m);
    }

    public static void putDouble(ByteBuf b, int id, double v, long ts)
    {
        recordHeader(b, id, 8, ts);
        b.putLE(Double.doubleToRawLongBits(v), 8);
    }

    public static void putInt64(ByteBuf b, int id, long v, long ts)
    {
        recordHeader(b, id, 8, ts);
        b.putLE(v, 8);
    }

    public static void putBoolean(ByteBuf b, int id, boolean v, long ts)
    {
        recordHeader(b, id, 1, ts);
        b.put(v ? 1 : 0);
    }

    public static void putBytes(ByteBuf b, int id, byte[] v, long ts)
    {
        recordHeader(b, id, v.length, ts);
        b.putBytes(v);
    }

    public static void putDoubles(ByteBuf b, int id, double[] v, long ts)
    {
        recordHeader(b, id, 8 * v.length, ts);
        for (double d : v) b.putLE(Double.doubleToRawLongBits(d), 8);
    }

    /** double[3] payload without allocating an array. */
    public static void recordHeaderAndTriple(ByteBuf b, int id, double a, double c, double d, long ts)
    {
        recordHeader(b, id, 24, ts);
        b.putLE(Double.doubleToRawLongBits(a), 8);
        b.putLE(Double.doubleToRawLongBits(c), 8);
        b.putLE(Double.doubleToRawLongBits(d), 8);
    }

    /** Pose2d struct payload = x, y, rotation (radians): 3 doubles, no allocation. */
    public static void putPose2d(ByteBuf b, int id, double x, double y, double headingRad, long ts)
    {
        recordHeader(b, id, 24, ts);
        b.putLE(Double.doubleToRawLongBits(x), 8);
        b.putLE(Double.doubleToRawLongBits(y), 8);
        b.putLE(Double.doubleToRawLongBits(headingRad), 8);
    }
}
