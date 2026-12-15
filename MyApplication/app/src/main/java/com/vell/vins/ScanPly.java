package com.vell.vins;

import java.io.IOException;
import java.io.Writer;

final class ScanPly {
    static void write(Writer writer, float[] points, boolean sources) throws IOException {
        int stride = sources ? 8 : 6;
        if (points.length % stride != 0) throw new IOException("Incomplete scan vertex");
        writer.write("ply\nformat ascii 1.0\nelement vertex " + points.length / stride
                + "\nproperty float x\nproperty float y\nproperty float z"
                + "\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n");
        if (sources) writer.write("property uchar supplementary\nproperty int epoch\n");
        writer.write("end_header\n");
        for (int i = 0; i < points.length; i += stride) {
            writer.write(points[i] + " " + points[i + 1] + " " + points[i + 2]
                    + " " + (int) points[i + 3] + " " + (int) points[i + 4]
                    + " " + (int) points[i + 5]);
            if (sources) writer.write(" " + (int) points[i + 6] + " " + (int) points[i + 7]);
            writer.write("\n");
        }
    }
}
