package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.utility.visionUtility.TrackingControl;
import org.firstinspires.ftc.teamcode.utility.visionUtility.DetectedBall;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.firstinspires.ftc.teamcode.subsystems.intake.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.junit.Test;
import static org.mockito.Mockito.*;

import java.io.*;
import java.net.*;
import java.util.Locale;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

@SuppressWarnings("ALL")
public class PedroPathingServer {
    private static Pose currentRobotPose = new Pose(72, 30, 0);

    @Test
    public void runLiveServer() {
        try {
            Robot mockRobot = mock(Robot.class);
            mockRobot.intake = mock(Intake.class);
            mockRobot.intake.spinner = mock(Spinner.class);
            when(mockRobot.intake.spinner.getBallCount()).thenReturn(0);
            when(mockRobot.intake.spinner.isFull()).thenReturn(false);

            Follower mockFollower = mock(Follower.class);
            FollowerManager mockFollowerManager = mock(FollowerManager.class);
            when(mockFollowerManager.follower()).thenReturn(mockFollower);
            when(mockFollower.pose()).thenAnswer(inv -> currentRobotPose);

            TrackingControl.initialize(mockRobot, mockFollowerManager);
            TrackingControl trackingControl = TrackingControl.getInstance();

            int port = 5005;
            System.out.println("==================================================");
            System.out.println("PedroPathing Live Server Running on Port " + port);
            System.out.println("You can now launch 'python teamcode/src/main/assets/pedro_sim.py' in Terminal");
            System.out.println("Stop this test in Android Studio to close the server.");
            System.out.println("==================================================");

            try (ServerSocket serverSocket = new ServerSocket(port)) {
                while (!Thread.currentThread().isInterrupted()) {
                    try (Socket client = serverSocket.accept()) {
                        client.setSoTimeout(2000);
                        try (BufferedReader in = new BufferedReader(new InputStreamReader(client.getInputStream()));
                             PrintWriter out = new PrintWriter(client.getOutputStream(), true)) {

                            String input = in.readLine();
                            if (input == null) continue;

                            try {
                                String[] parts = input.split(",");
                                double rx = Double.parseDouble(parts[0]);
                                double ry = Double.parseDouble(parts[1]);
                                double bx = Double.parseDouble(parts[2]);
                                double by = Double.parseDouble(parts[3]);

                                boolean midfieldEnabled = parts.length >= 5
                                        ? (parts[4].trim().equals("1") || parts[4].trim().equalsIgnoreCase("true"))
                                        : trackingControl.isMidfieldObstacleEnabled();

                                boolean isRedAlliance = parts.length < 6
                                        || (parts[5].trim().equals("1") || parts[5].trim().equalsIgnoreCase("true"));

                                trackingControl.setGameState(true, isRedAlliance ? Alliance.RED : Alliance.BLUE);
                                currentRobotPose = new Pose(rx, ry, 0.0);
                                trackingControl.setMidfieldObstacleEnabled(midfieldEnabled);

                                trackingControl.clearAll();
                                DetectedBall mockBall = mock(DetectedBall.class);
                                when(mockBall.getGlobalX()).thenReturn(bx);
                                when(mockBall.getGlobalY()).thenReturn(by);
                                when(mockBall.getConfidence()).thenReturn(0.99);
                                when(mockBall.getType()).thenReturn(DetectedBall.BallType.POLLEN);
                                mockBall.vx = 0.0;
                                mockBall.vy = 0.0;
                                mockBall.lastUpdateTime = System.currentTimeMillis();

                                trackingControl.addBall(mockBall);
                                trackingControl.autoFetchRoutine();

                                StringBuilder json = new StringBuilder("{");
                                json.append(String.format(Locale.US, "\"midfieldEnabled\":%b,", trackingControl.isMidfieldObstacleEnabled()));
                                json.append(String.format(Locale.US, "\"startHeading\":%.4f,", currentRobotPose.heading()));

                                String errMsg = trackingControl.getLastError() != null
                                        ? trackingControl.getLastError().replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ").replace("\r", "")
                                        : "";
                                String statusMsg = trackingControl.lastPathStatus != null
                                        ? trackingControl.lastPathStatus.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ").replace("\r", "")
                                        : "";
                                json.append(String.format(Locale.US, "\"lastError\":\"%s\",", errMsg));
                                json.append(String.format(Locale.US, "\"pathStatus\":\"%s\",", statusMsg));

                                if (trackingControl.activePlan == null) {
                                    json.append("\"safe\":false");
                                } else {
                                    json.append(String.format(Locale.US, "\"safe\":%b,", trackingControl.activePlan.isSafe));
                                    json.append(String.format(Locale.US, "\"needsCreep\":%b,", trackingControl.activePlan.needsCreep));
                                    json.append(String.format(Locale.US, "\"needsSweep\":%b,", trackingControl.activePlan.needsSweep));

                                    if (trackingControl.activePlan.stagePose != null) {
                                        json.append(String.format(Locale.US, "\"targetHeading\":%.4f,", trackingControl.activePlan.stagePose.heading()));

                                        json.append(String.format(Locale.US, "\"stage\":[%.2f, %.2f],",
                                                trackingControl.activePlan.stagePose.x(),
                                                trackingControl.activePlan.stagePose.y()));
                                    }
                                    if (trackingControl.activePlan.controlPose != null) {
                                        json.append(String.format(Locale.US, "\"control\":[%.2f, %.2f],",
                                                trackingControl.activePlan.controlPose.x(),
                                                trackingControl.activePlan.controlPose.y()));
                                    }
                                    // ADD: Include alignPose in the serialized data to let the visualizer draw slide/align corridor segments
                                    if (trackingControl.activePlan.needsSweep && trackingControl.activePlan.controlPose != null && trackingControl.activePlan.sweepPose == null) {
                                        // This indicates a corridor align
                                        json.append(String.format(Locale.US, "\"align\":[%.2f, %.2f],",
                                                trackingControl.activePlan.controlPose.x(), // Temporary hack to serialize it
                                                trackingControl.activePlan.controlPose.y()));
                                    } else if (trackingControl.activePlan.sweepPose != null) {
                                        json.append(String.format(Locale.US, "\"sweep\":[%.2f, %.2f],",
                                                trackingControl.activePlan.sweepPose.x(),
                                                trackingControl.activePlan.sweepPose.y()));
                                    }

                                    if (trackingControl.activePlan.creepPose != null) {
                                        json.append(String.format(Locale.US, "\"creep\":[%.2f, %.2f],",
                                                trackingControl.activePlan.creepPose.x(),
                                                trackingControl.activePlan.creepPose.y()));
                                    }

                                    String weaverStr = trackingControl.activeWeaverDebug != null ? trackingControl.activeWeaverDebug : "";
                                    weaverStr = weaverStr.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", "").replace("\r", "");
                                    json.append("\"weaverDebug\":\"").append(weaverStr).append("\",");

                                    // Build rendering objects to feed the dumb Python visualizer client
                                    json.append("\"renderPaths\":[");
                                    List<double[]> magentaPoints = parseWeaverDebugToPoints(weaverStr);

                                    double startX = currentRobotPose.x();
                                    double startY = currentRobotPose.y();
                                    double startH = currentRobotPose.heading();
                                    double targetH = trackingControl.activePlan.stagePose.heading();

                                    double magStartX = magentaPoints.isEmpty() ? trackingControl.activePlan.stagePose.x() : magentaPoints.get(0)[0];
                                    double magStartY = magentaPoints.isEmpty() ? trackingControl.activePlan.stagePose.y() : magentaPoints.get(0)[1];

                                    // Phase 1: Orange Line (Strictly hold startH)
                                    json.append("{\"color\":\"orange\",\"frames\":[");
                                    boolean firstFrame = true;
                                    double dist = Math.hypot(magStartX - startX, magStartY - startY);
                                    int steps = Math.max(2, (int)(dist * 2));
                                    for (int i = 0; i <= steps; i++) {
                                        double t = (double) i / steps;
                                        double x = startX + t * (magStartX - startX);
                                        double y = startY + t * (magStartY - startY);
                                        if (!firstFrame) json.append(",");
                                        json.append(String.format(Locale.US, "[%.3f,%.3f,%.4f]", x, y, startH));
                                        firstFrame = false;
                                    }
                                    json.append("]},");

                                    // Phase 2: In-Place Turn
                                    json.append("{\"color\":\"yellow\",\"frames\":[");
                                    double initialFacingAngle = Math.atan2(by - magStartY, bx - magStartX);
                                    double diff = (initialFacingAngle - startH + Math.PI) % (2 * Math.PI) - Math.PI;
                                    firstFrame = true;
                                    for (int i = 0; i <= 10; i++) {
                                        double h = startH + (i / 10.0) * diff;
                                        if (!firstFrame) json.append(",");
                                        json.append(String.format(Locale.US, "[%.3f,%.3f,%.4f]", magStartX, magStartY, h));
                                        firstFrame = false;
                                    }
                                    json.append("]},");

                                    // Phase 3: Magenta Line (Tracks ball dynamically)
                                    json.append("{\"color\":\"magenta\",\"frames\":[");
                                    firstFrame = true;
                                    for (double[] pt : magentaPoints) {
                                        double dynamicH = Math.atan2(by - pt[1], bx - pt[0]);
                                        if (!firstFrame) json.append(",");
                                        json.append(String.format(Locale.US, "[%.3f,%.3f,%.4f]", pt[0], pt[1], dynamicH));
                                        firstFrame = false;
                                    }
                                    json.append("]}");

                                    // Phase 4: Sweep/Creep (Cyan Line, hold targetH)
                                    if (trackingControl.activePlan.needsSweep || trackingControl.activePlan.needsCreep) {
                                        json.append(",{\"color\":\"cyan\",\"frames\":[");
                                        firstFrame = true;
                                        if (trackingControl.activePlan.needsSweep) {
                                            Pose stg = trackingControl.activePlan.stagePose;
                                            Pose ctl = trackingControl.activePlan.controlPose;
                                            Pose swp = trackingControl.activePlan.sweepPose;
                                            Pose crp = trackingControl.activePlan.creepPose;

                                            // CORRIDOR ALIGNMENT RENDER
                                            // The midfield corridor injects a 3-point plan (Stage -> Control -> Align/Creep) for its slide logic
                                            // but sets both needsSweep and needsCreep to true. The sweeping logic expects 4 (Stage -> Control -> Sweep -> Creep)
                                            if (swp == null) {
                                                // It's a corridor align, just draw a straight slide from stage to control, then to creep
                                                for (int i = 0; i <= 10; i++) {
                                                    double t = i / 10.0;
                                                    double x = stg.x() + t * (ctl.x() - stg.x());
                                                    double y = stg.y() + t * (ctl.y() - stg.y());
                                                    if (!firstFrame) json.append(",");
                                                    json.append(String.format(Locale.US, "[%.3f,%.3f,%.4f]", x, y, targetH));
                                                    firstFrame = false;
                                                }
                                                for (int i = 1; i <= 10; i++) {
                                                    double t = i / 10.0;
                                                    double x = ctl.x() + t * (crp.x() - ctl.x());
                                                    double y = ctl.y() + t * (crp.y() - ctl.y());
                                                    json.append(String.format(Locale.US, ",[%.3f,%.3f,%.4f]", x, y, targetH));
                                                }
                                            } else {
                                                // STANDARD WALL SWEEP RENDER
                                                for (int i = 0; i <= 20; i++) {
                                                    double t = i / 20.0;
                                                    double u = 1 - t;
                                                    double x = u*u*stg.x() + 2*u*t*ctl.x() + t*t*swp.x();
                                                    double y = u*u*stg.y() + 2*u*t*ctl.y() + t*t*swp.y();
                                                    if (!firstFrame) json.append(",");
                                                    json.append(String.format(Locale.US, "[%.3f,%.3f,%.4f]", x, y, targetH));
                                                    firstFrame = false;
                                                }
                                                for (int i = 1; i <= 10; i++) {
                                                    double t = i / 10.0;
                                                    double x = swp.x() + t * (crp.x() - swp.x());
                                                    double y = swp.y() + t * (crp.y() - swp.y());
                                                    json.append(String.format(Locale.US, ",[%.3f,%.3f,%.4f]", x, y, targetH));
                                                }
                                            }

                                        } else if (trackingControl.activePlan.needsCreep) {
                                            Pose stg = trackingControl.activePlan.stagePose;
                                            Pose crp = trackingControl.activePlan.creepPose;
                                            for (int i = 0; i <= 15; i++) {
                                                double t = i / 15.0;
                                                double x = stg.x() + t * (crp.x() - stg.x());
                                                double y = stg.y() + t * (crp.y() - stg.y());
                                                if (!firstFrame) json.append(",");
                                                json.append(String.format(Locale.US, "[%.3f,%.3f,%.4f]", x, y, targetH));
                                                firstFrame = false;
                                            }
                                        }
                                        json.append("]}");
                                    }

                                    json.append("]"); // Close renderPaths
                                }
                                json.append("}");
                                System.out.println("TX: " + json);
                                out.println(json);
                            } catch (Exception e) {
                                System.err.println("Request Error: " + e.getMessage());
                                String errMsg = e.getMessage() != null ? e.getMessage().replace("\"", "\\\"") : e.getClass().getSimpleName();
                                out.println("{\"safe\":false,\"error\":\"" + errMsg + "\"}");
                            }
                        }
                    } catch (Exception e) {
                        System.err.println("Socket Error: " + e.getMessage());
                    }
                }
            } catch (IOException e) {
                e.printStackTrace();
            }

        } catch (Throwable t) {
            System.err.println("==================================================");
            System.err.println("SERVER STOPPED: ");
            t.printStackTrace();
            System.err.println("==================================================");
        }
    }

    private static List<double[]> parseWeaverDebugToPoints(String debugStr) {
        List<double[]> points = new ArrayList<>();
        if (debugStr == null || debugStr.isEmpty()) return points;

        Matcher blockMatcher = Pattern.compile("controlPoints=\\[(.*?)\\]").matcher(debugStr);
        Pattern ptPattern = Pattern.compile("Point\\(x=([\\d\\.\\-]+),\\s*y=([\\d\\.\\-]+)");

        while (blockMatcher.find()) {
            String block = blockMatcher.group(1);
            Matcher ptMatcher = ptPattern.matcher(block);
            List<double[]> ctrlPoints = new ArrayList<>();
            while (ptMatcher.find()) {
                ctrlPoints.add(new double[]{Double.parseDouble(ptMatcher.group(1)), Double.parseDouble(ptMatcher.group(2))});
            }

            if (ctrlPoints.size() >= 4 && (ctrlPoints.size() - 1) % 3 == 0) {
                for (int c = 0; c < (ctrlPoints.size() - 1) / 3; c++) {
                    int idx = c * 3;
                    double[] p0 = ctrlPoints.get(idx);
                    double[] p1 = ctrlPoints.get(idx + 1);
                    double[] p2 = ctrlPoints.get(idx + 2);
                    double[] p3 = ctrlPoints.get(idx + 3);
                    for (int i = 0; i <= 25; i++) {
                        double t = i / 25.0;
                        double u = 1 - t;
                        double x = u*u*u*p0[0] + 3*u*u*t*p1[0] + 3*u*t*t*p2[0] + t*t*t*p3[0];
                        double y = u*u*u*p0[1] + 3*u*u*t*p1[1] + 3*u*t*t*p2[1] + t*t*t*p3[1];
                        points.add(new double[]{x, y});
                    }
                }
            } else if (ctrlPoints.size() >= 2) {
                for (int i = 0; i < ctrlPoints.size() - 1; i++) {
                    double[] p0 = ctrlPoints.get(i);
                    double[] p1 = ctrlPoints.get(i + 1);
                    for (int j = 0; j <= 15; j++) {
                        double t = j / 15.0;
                        points.add(new double[]{p0[0] + t*(p1[0]-p0[0]), p0[1] + t*(p1[1]-p0[1])});
                    }
                }
            }
        }
        return points;
    }
}