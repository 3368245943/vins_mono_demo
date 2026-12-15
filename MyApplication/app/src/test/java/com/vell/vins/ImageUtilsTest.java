package com.vell.vins;

import org.junit.Test;

import java.nio.ByteBuffer;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

public class ImageUtilsTest {
    @Test
    public void copyLumaSkipsRowPaddingAndPreservesBufferPosition() {
        ByteBuffer source = ByteBuffer.allocateDirect(10);
        source.put(new byte[]{99, 1, 2, 3, 4, 88, 77, 5, 6, 7});
        source.position(1);
        byte[] output = new byte[6];

        ImageUtils.copyPlane(source, 6, 1, 3, 2, output, 0, 1);

        assertArrayEquals(new byte[]{1, 2, 3, 5, 6, 7}, output);
        assertEquals(1, source.position());
    }

    @Test
    public void copyColorUsesSampleStrideAndWritesVBeforeU() {
        ByteBuffer chroma = ByteBuffer.allocateDirect(11);
        chroma.put(new byte[]{90, 120, 91, 121, 0, 0, 92, 122, 93, 123, 0});
        ByteBuffer u = chroma.duplicate();
        u.position(1);
        ByteBuffer v = chroma.duplicate();
        v.position(0);
        v.limit(9);
        byte[] output = new byte[8];

        ImageUtils.copyPlane(v, 6, 2, 2, 2, output, 0, 2);
        ImageUtils.copyPlane(u, 6, 2, 2, 2, output, 1, 2);

        assertArrayEquals(new byte[]{90, 120, 91, 121, 92, 122, 93, 123}, output);
    }
}
