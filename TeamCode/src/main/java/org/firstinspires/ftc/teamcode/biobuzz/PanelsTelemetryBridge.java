package org.firstinspires.ftc.teamcode.biobuzz;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.lang.reflect.Constructor;

/**
 * Panels only shows telemetry that is sent to it. Call at the start of init():
 * telemetry = PanelsTelemetryBridge.withPanels(telemetry);
 * If Panels' telemetry plugin (com.bylazar.telemetry, 1.0.2+) is in the build, every addData/addLine reaches
 * both the Driver Hub and Panels. If it is not, this returns the Driver Hub telemetry unchanged, so the code
 * compiles and runs either way (no compile-time dependency on Panels). Don't chain addData(...).addData(...).
 */
public final class PanelsTelemetryBridge {
    private PanelsTelemetryBridge() {
    }

    /**
     * Why Panels telemetry is (not) active, for telemetry/debugging.
     */
    public static String status = "not tried";

    public static Telemetry withPanels(Telemetry driverHub) {
        try {
            Class<?> panels = Class.forName("com.bylazar.telemetry.PanelsTelemetry");
            Object instance = panels.getField("INSTANCE").get(null);
            Telemetry panelsTelemetry = (Telemetry) panels.getMethod("getFtcTelemetry").invoke(instance);
            Class<?> joined = Class.forName("com.bylazar.telemetry.JoinedTelemetry");
            for (Constructor<?> c : joined.getConstructors()) {
                Class<?>[] p = c.getParameterTypes();
                if (p.length == 1 && p[0].isArray()) { // Kotlin vararg: JoinedTelemetry(vararg Telemetry)
                    Object arr = java.lang.reflect.Array.newInstance(p[0].getComponentType(), 2);
                    java.lang.reflect.Array.set(arr, 0, panelsTelemetry);
                    java.lang.reflect.Array.set(arr, 1, driverHub);
                    status = "Panels + Driver Hub";
                    return (Telemetry) c.newInstance(arr);
                }
                if (p.length == 2) {
                    status = "Panels + Driver Hub";
                    return (Telemetry) c.newInstance(panelsTelemetry, driverHub);
                }
            }
            status = "Panels JoinedTelemetry constructor not recognized";
        } catch (ClassNotFoundException e) {
            status = "Panels telemetry plugin not in build";
        } catch (Exception e) {
            status = "Panels telemetry unavailable: " + e.getClass().getSimpleName();
        }
        return driverHub;
    }
}
