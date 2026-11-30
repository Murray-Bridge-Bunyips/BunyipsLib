package au.edu.sa.mbhs.studentrobotics.bunyipslib.integrated;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import java.lang.reflect.Field;

import au.edu.sa.mbhs.studentrobotics.bunyipslib.annotations.Hook;

/**
 * Shim class to replace the outdated image on FtcDashboard with the current game field.
 * This is done as the current field image is usually outdated.
 * 
 * @author Lucas Bubner, 2026
 * @since 8.2.0
 */
public final class FtcDashboardFieldImageShim {
    /**
     * Injects the default FtcDashboard packet with the current field image.
     */
    @Hook(on = Hook.Target.PRE_INIT, priority = 7) // Prior to all standard initialisation
    public static void inject() {
        try {
            Field defaultField = TelemetryPacket.class.getDeclaredField("DEFAULT_FIELD");
            defaultField.setAccessible(true);
            Canvas DEFAULT_FIELD = (Canvas) defaultField.get(null); // static
            if (DEFAULT_FIELD != null) {
                // Remove old operations and redo them using the new field we're serving
                DEFAULT_FIELD.clear();

                DEFAULT_FIELD.setAlpha(0.4);
                // Note: When replacing this image, the coordinate system of the image must follow:
                //           +X
                //           /\
                //           ||
                //           ||
                // +Y <------++-----> -Y
                //           ||
                //           ||
                //           \/
                //           -X
                // Where the Y axis increases away from the Red Alliance Wall and X increases
                // parallel rightwards from this wall.
                // Image in module under src/main/assets/images/field_current.webp
                DEFAULT_FIELD.drawImage("/images/field_current.webp", 0, 0, 144, 144);
                DEFAULT_FIELD.setAlpha(1.0);
                DEFAULT_FIELD.drawGrid(0, 0, 144, 144, 7, 7);
            }
        } catch (NoSuchFieldException | IllegalAccessException e) {
            throw new RuntimeException("Error accessing dashboard packet during injection. This shouldn't happen!", e);
        }
    }
}
