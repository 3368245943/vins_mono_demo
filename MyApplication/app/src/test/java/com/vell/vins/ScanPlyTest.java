package com.vell.vins;

import java.io.StringWriter;
import org.junit.Test;
import static org.junit.Assert.*;

public class ScanPlyTest {
    private final String header = "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\n"
            + "property float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n";
    @Test public void legacyBytes() throws Exception {
        StringWriter out = new StringWriter();
        ScanPly.write(out, new float[]{1,2,3,11,12,13, -1,2,3,4,5,6}, false);
        assertEquals(header+"end_header\n1.0 2.0 3.0 11 12 13\n-1.0 2.0 3.0 4 5 6\n",out.toString());
    }
    @Test public void sourcesStayOnTheirOwnRow() throws Exception {
        StringWriter out = new StringWriter();
        ScanPly.write(out, new float[]{1,2,3,11,12,13,0,2, -1,2,3,4,5,6,1,3}, true);
        assertEquals(header+"property uchar supplementary\nproperty int epoch\nend_header\n"
                +"1.0 2.0 3.0 11 12 13 0 2\n-1.0 2.0 3.0 4 5 6 1 3\n",out.toString());
    }
    @Test(expected=java.io.IOException.class) public void incompleteRowRejected() throws Exception {
        ScanPly.write(new StringWriter(), new float[6], true);
    }
}
