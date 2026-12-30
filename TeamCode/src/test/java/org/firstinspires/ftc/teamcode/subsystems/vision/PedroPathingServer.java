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

@SuppressWarnings("ALL")
public class PedroPathingServer {
    private static Pose currentRobotPose = new Pose(72, 30, 0);

    @Test
    public void runLiveServer() {
        try {
            // 1. Mock setup exactly like your JUnit test suite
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
            System.out.println("Stop this test in Android Studio to kill the server.");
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
                                        json.append(String.format(Locale.US, "\"stage\":[%.2f, %.2f],",
                                                trackingControl.activePlan.stagePose.x(),
                                                trackingControl.activePlan.stagePose.y()));
                                    }
                                    if (trackingControl.activePlan.controlPose != null) {
                                        json.append(String.format(Locale.US, "\"control\":[%.2f, %.2f],",
                                                trackingControl.activePlan.controlPose.x(),
                                                trackingControl.activePlan.controlPose.y()));
                                    }
                                    if (trackingControl.activePlan.sweepPose != null) {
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
                                    json.append("\"weaverDebug\":\"").append(weaverStr).append("\"");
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
            System.err.println("SERVER CRASHED DURING STARTUP: ");
            t.printStackTrace();
            System.err.println("==================================================");
        }
    }
}