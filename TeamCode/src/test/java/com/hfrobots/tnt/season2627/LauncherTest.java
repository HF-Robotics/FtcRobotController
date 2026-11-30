package com.hfrobots.tnt.season2627;

import com.hfrobots.tnt.season2627.mechanisms.LaunchDetector;

import org.apache.commons.csv.CSVFormat;
import org.apache.commons.csv.CSVRecord;
import org.junit.Test;

import java.io.FileReader;
import java.io.IOException;
import java.io.Reader;


public class LauncherTest {
    @Test
    public void testLaunchDetection() throws IOException {
        final String filename = String.format("src/test/res/%s", "season2627/launcherMotorClean.csv");

        try (final Reader in = new FileReader(filename)) {
            final LaunchDetector detector = new LaunchDetector();

            Iterable<CSVRecord> records = CSVFormat.EXCEL.parse(in);

            for (CSVRecord record : records) {
                double encoderVelocity = Double.parseDouble(record.get(1));
                long timestampMs = Long.parseLong(record.get(2));
                detector.consider(timestampMs, encoderVelocity);
            }
        }
    }
}
