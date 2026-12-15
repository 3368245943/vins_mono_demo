package com.vell.vins;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;

import static org.junit.Assert.*;

public class SlamRecorderPoseTest {
    @Rule public TemporaryFolder temporaryFolder = new TemporaryFolder();

    @Test public void exportsOnlyMatchingSavedImagesWithExactTimestampAndEpoch() throws Exception {
        File dir = temporaryFolder.newFolder();
        File images = new File(dir, "image");
        assertTrue(images.mkdir());
        final double saved = 1796904869.640577;
        final double missing = 1796904869.673911;
        assertEquals("1796904869.640577.jpg", SlamRecorder.frameFileName(saved));
        assertTrue(new File(images, SlamRecorder.frameFileName(saved)).createNewFile());
        double[] poses = {
                saved, 2, 1, 2, 3, 0, 0, 0, 1, 439, 439, 310, 222, 640, 480, 50, 70, 9,
                missing, 3, 4, 5, 6, 0, 0, 0, 1, 439, 439, 310, 222, 640, 480, 50, 70, 9
        };
        SlamRecorder.writeCameraPoses(dir, poses);
        List<String> rows = Files.readAllLines(new File(dir, "camera_poses.csv").toPath(), StandardCharsets.UTF_8);
        assertEquals(2, rows.size());
        String[] columns = rows.get(1).split(",");
        assertEquals(19, rows.get(0).split(",").length);
        assertEquals(19, columns.length);
        assertEquals("image/1796904869.640577.jpg", columns[0]);
        assertEquals("1796904869.640577", columns[1]);
        assertEquals("2", columns[2]);
        assertEquals(3.0, Double.parseDouble(columns[5]), 0.0);
        assertEquals(1.0, Double.parseDouble(columns[9]), 0.0);
        assertEquals(640.0, Double.parseDouble(columns[14]), 0.0);
    }

    @Test public void recordingWithoutReliablePosesHasHeaderButNoFakeRows() throws Exception {
        File dir = temporaryFolder.newFolder();
        SlamRecorder.writeCameraPoses(dir, new double[0]);
        List<String> rows = Files.readAllLines(new File(dir, "camera_poses.csv").toPath(), StandardCharsets.UTF_8);
        assertEquals(1, rows.size());
        assertTrue(rows.get(0).startsWith("image,timestamp_s,epoch"));
    }
}
