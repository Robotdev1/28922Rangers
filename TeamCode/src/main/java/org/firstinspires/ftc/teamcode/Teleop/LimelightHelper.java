package org.firstinspires.ftc.teamcode.Teleop;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.net.HttpURLConnection;
import java.net.URL;
import org.json.JSONObject;

public class LimelightHelper {
    private String limelightURL = "http://limelight.local:5807";

    public LimelightData getData() {
        try {
            URL url = new URL(limelightURL);
            HttpURLConnection conn = (HttpURLConnection) url.openConnection();
            conn.setRequestMethod("GET");
            conn.setConnectTimeout(500);
            conn.setReadTimeout(500);

            BufferedReader in = new BufferedReader(new InputStreamReader(conn.getInputStream()));
            StringBuilder content = new StringBuilder();
            String inputLine;

            while ((inputLine = in.readLine()) != null) {
                content.append(inputLine);
            }

            in.close();
            conn.disconnect();

            JSONObject json = new JSONObject(content.toString());

            LimelightData data = new LimelightData();
            data.tx = json.optDouble("tx", 0.0);
            data.ty = json.optDouble("ty", 0.0);
            data.ta = json.optDouble("ta", 0.0);
            data.tv = json.optInt("tv", 0) == 1;

            return data;

        } catch (Exception e) {
            return new LimelightData(); // Return empty data on error
        }
    }

    public static class LimelightData {
        public double tx = 0.0;  // Horizontal offset
        public double ty = 0.0;  // Vertical offset
        public double ta = 0.0;  // Target area
        public boolean tv = false; // Valid target
    }
}