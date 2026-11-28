/*******************************************************************************
 *
 * File        : ByteBuf.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Growable little-endian byte buffer reused from cycle to cycle (zero
 *               allocation in steady state) for the WPILOG encoder.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.logging.wpilog;

/**
 * Growable little-endian byte buffer, reused from cycle to cycle (no allocation
 * once it has reached its working size). Pure Java. Not thread-safe.
 */
public final class ByteBuf
{
    byte[] data;
    int size;

    public ByteBuf(int initialCapacity)
    {
        data = new byte[Math.max(64, initialCapacity)];
    }

    public int size() { return size; }
    public byte[] array() { return data; }
    public void clear() { size = 0; }

    void ensure(int extra)
    {
        int need = size + extra;
        if (need > data.length)
        {
            byte[] n = new byte[Math.max(need, data.length * 2)];
            System.arraycopy(data, 0, n, 0, size);
            data = n;
        }
    }

    void put(int b)
    {
        ensure(1);
        data[size++] = (byte) b;
    }

    /** Writes the low {@code nBytes} bytes of {@code v}, little-endian. */
    void putLE(long v, int nBytes)
    {
        ensure(nBytes);
        for (int i = 0; i < nBytes; i++)
        {
            data[size++] = (byte) (v >>> (8 * i));
        }
    }

    void putBytes(byte[] b)
    {
        ensure(b.length);
        System.arraycopy(b, 0, data, size, b.length);
        size += b.length;
    }
}
