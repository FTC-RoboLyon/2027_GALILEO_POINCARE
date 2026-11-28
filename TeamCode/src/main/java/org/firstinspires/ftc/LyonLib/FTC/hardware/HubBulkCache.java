/*******************************************************************************
 *
 * File        : HubBulkCache.java (v1.0)
 * Library     : LyonLib (RBL) - FTC edition (depends on the FTC SDK)
 * Description : Bulk-read cache of the REV hubs (one transaction per hub and per loop for
 *               all motor encoder values).
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FTC.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

/**
 * T3b: bulk reads of the REV hubs.
 *
 * <p>Why: without it, every getCurrentPosition()/getVelocity() is a separate transaction with the hub
 * (about 1 ms each [D]): 8 transactions per loop for 4 motors, i.e. a slower and more jittery control loop.
 * In MANUAL mode, ONE bulk read per hub and per loop serves every motor encoder value.</p>
 *
 * <p>Mandatory rule in MANUAL mode: call {@link #clear()} ONCE at the start of every loop, otherwise the values
 * stay frozen (the robot would drive on stale data). {@link #disable()} restores OFF at the end of the OpMode.
 * Does NOT cover I2C sensors (Pinpoint, OTOS) nor getCurrent() (outside the bulk read [D]).</p>
 * SDK API used: LynxModule.setBulkCachingMode / clearBulkCache, hardwareMap.getAll.
 */
public final class HubBulkCache
{
    private final List<LynxModule> hubs;

    private HubBulkCache(List<LynxModule> hubs)
    {
        this.hubs = hubs;
    }

    /** Switches every hub to MANUAL bulk caching. */
    public static HubBulkCache enable(HardwareMap hw)
    {
        List<LynxModule> hubs = hw.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        return new HubBulkCache(hubs);
    }

    /** Start of every loop: invalidates the cache; the next motor read triggers ONE bulk read. */
    public void clear()
    {
        for (LynxModule h : hubs) h.clearBulkCache();
    }

    /** End of OpMode: back to the default mode, so that another OpMode does not read frozen values. */
    public void disable()
    {
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.OFF);
    }

    public int hubCount()
    {
        return hubs.size();
    }
}
