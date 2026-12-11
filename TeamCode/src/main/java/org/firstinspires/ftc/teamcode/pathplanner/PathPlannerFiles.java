package org.firstinspires.ftc.teamcode.pathplanner;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Reads the files PathPlanner saves: autos/NAME.auto and paths/NAME.path. PathPlanner saves them in
 * TeamCode/src/main/deploy/pathplanner (open the TeamCode folder as PathPlanner's robot project).
 * On the robot they come from:
 *   - ROBOT_FOLDER, if `./gradlew :TeamCode:pushAutos` put them there (seconds, no app install);
 *   - otherwise the robot app itself: every code deploy packs that folder in (TeamCode/build.gradle).
 * Laptop tests read a folder instead (hardwareMap null).
 */
public class PathPlannerFiles {

    /** Where pushAutos copies the pathplanner folder on the robot. When it is there, it wins over the app's copy. */
    public static final File ROBOT_FOLDER = new File("/sdcard/FIRST/pathplanner");

    private final HardwareMap hardwareMap;   // null: read the folder only
    private final File folder;

    /** On the robot. */
    public PathPlannerFiles(HardwareMap hardwareMap) {
        this(new File(ROBOT_FOLDER, "autos").isDirectory() ? null : hardwareMap, ROBOT_FOLDER);
    }

    /** From this folder when hardwareMap is null (laptop tests). */
    public PathPlannerFiles(HardwareMap hardwareMap, File folder) {
        this.hardwareMap = hardwareMap;
        this.folder = folder;
    }

    /** The autos in this PathPlanner auto folder (file names without ".auto"), sorted. */
    public List<String> autoNames(String autoFolder) throws IOException, JSONException {
        List<String> names = new ArrayList<>();
        for (String name : autoNames()) {
            JSONObject auto = auto(name);
            if (!auto.isNull("folder") && auto.getString("folder").equals(autoFolder)) names.add(name);
        }
        return names;
    }

    /** Every auto (file names without ".auto"), sorted. */
    public List<String> autoNames() throws IOException {
        String[] files = hardwareMap != null
                ? hardwareMap.appContext.getAssets().list("pathplanner/autos")
                : new File(folder, "autos").list();
        List<String> names = new ArrayList<>();
        for (String file : files == null ? new String[0] : files) {
            if (file.endsWith(".auto")) names.add(file.substring(0, file.length() - ".auto".length()));
        }
        Collections.sort(names);
        return names;
    }

    public JSONObject auto(String name) throws IOException, JSONException {
        return read("autos/" + name + ".auto");
    }

    public JSONObject path(String name) throws IOException, JSONException {
        return read("paths/" + name + ".path");
    }

    /** Where the files come from, for INIT telemetry. */
    public String source() {
        return hardwareMap != null ? "the robot app (last code deploy)" : folder.getPath();
    }

    private JSONObject read(String file) throws IOException, JSONException {
        InputStream in;
        if (hardwareMap != null) {
            in = hardwareMap.appContext.getAssets().open("pathplanner/" + file);
        } else {
            File onDisk = new File(folder, file);
            if (!onDisk.isFile()) throw new IOException("no file " + file + " (renamed or deleted in PathPlanner?)");
            in = new FileInputStream(onDisk);
        }
        try (InputStream stream = in) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[4096];
            for (int n; (n = stream.read(buffer)) > 0; ) bytes.write(buffer, 0, n);
            return new JSONObject(new String(bytes.toByteArray(), StandardCharsets.UTF_8));
        }
    }
}
