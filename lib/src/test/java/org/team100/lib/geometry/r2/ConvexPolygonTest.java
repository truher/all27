package org.team100.lib.geometry.r2;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Translation2d;

public class ConvexPolygonTest {

    @Test
    void testSort() {
        ConvexPolygon s = new ConvexPolygon(List.of(
                new Translation2d(0, 0),
                new Translation2d(1, 0),
                new Translation2d(1, 1),
                new Translation2d(0, 1)));
        TestUtil.verify(new Translation2d(0, 0), s.get(0));
        TestUtil.verify(new Translation2d(1, 0), s.get(1));
        TestUtil.verify(new Translation2d(1, 1), s.get(2));
        TestUtil.verify(new Translation2d(0, 1), s.get(3));
    }

    @Test
    void testOffset() {
        ConvexPolygon s = new ConvexPolygon(List.of(
                new Translation2d(0, 0),
                new Translation2d(1, 0),
                new Translation2d(1, 1),
                new Translation2d(0, 1)));

        ConvexPolygon so = s.offset(0.1);
        assertEquals(12, so.size());
        TestUtil.verify(new Translation2d(-0.1, 0), so.get(0));
        TestUtil.verify(new Translation2d(-0.071, -0.071), so.get(1));
        TestUtil.verify(new Translation2d(0, -0.1), so.get(2));
        TestUtil.verify(new Translation2d(1, -0.1), so.get(3));
        TestUtil.verify(new Translation2d(1.071, -0.071), so.get(4));
        TestUtil.verify(new Translation2d(1.1, 0), so.get(5));
        TestUtil.verify(new Translation2d(1.1, 1), so.get(6));
        TestUtil.verify(new Translation2d(1.071, 1.071), so.get(7));
        TestUtil.verify(new Translation2d(1, 1.1), so.get(8));
        TestUtil.verify(new Translation2d(0, 1.1), so.get(9));
        TestUtil.verify(new Translation2d(-0.071, 1.071), so.get(10));
        TestUtil.verify(new Translation2d(-0.1, 1), so.get(11));
    }

    @Test
    void test1() {
        ConvexPolygon so = new ConvexPolygon(List.of(
                new Translation2d(-0.1, -0.1),
                new Translation2d(1.1, -0.1),
                new Translation2d(1.1, 1.1),
                new Translation2d(-0.1, 1.1)));
        TestUtil.verify(new Translation2d(-0.1, -0.1), so.get(0));
        TestUtil.verify(new Translation2d(1.1, -0.1), so.get(1));
        TestUtil.verify(new Translation2d(1.1, 1.1), so.get(2));
        TestUtil.verify(new Translation2d(-0.1, 1.1), so.get(3));
    }

    @Test
    void testArea() {
        List<Translation2d> tlist = List.of(
                new Translation2d(0, 0),
                new Translation2d(1, 0),
                new Translation2d(1, 1),
                new Translation2d(0, 1));
        assertEquals(1, ConvexPolygon.signedArea(tlist), 0.001);
    }

    @Test
    void testArea2() {
        List<Translation2d> tlist = List.of(
                new Translation2d(0, 0),
                new Translation2d(2, 0),
                new Translation2d(2, 1),
                new Translation2d(0, 1));
        assertEquals(2, ConvexPolygon.signedArea(tlist), 0.001);
    }

    @Test
    void test3() {
        List<Translation2d> tlist = List.of(
                new Translation2d(0, 0),
                new Translation2d(1, 0),
                new Translation2d(1, 1),
                new Translation2d(0, 1));
        assertTrue(ConvexPolygon.isConvex(tlist));
    }

    @Test
    void test4() {
        List<Translation2d> tlist = List.of(
                new Translation2d(0, 0),
                new Translation2d(0.5, 0.5),
                new Translation2d(1, 0),
                new Translation2d(1, 1),
                new Translation2d(0, 1));
        assertFalse(ConvexPolygon.isConvex(tlist));
    }

    @Test
    void testContains() {
        List<Translation2d> tlist = List.of(
                new Translation2d(0, 0),
                new Translation2d(1, 0),
                new Translation2d(1, 1),
                new Translation2d(0, 1));
        ConvexPolygon s = new ConvexPolygon(tlist);
        assertTrue(s.contains(new Translation2d(0.0, 0.0)));
        assertTrue(s.contains(new Translation2d(0.5, 0.5)));
        assertFalse(s.contains(new Translation2d(1.5, 0.5)));
    }

    @Test
    void testBox() {
        ConvexPolygon s = new ConvexPolygon(
                new BoxR2(
                        new Translation2d(0, 0),
                        new Translation2d(1, 1)));
        TestUtil.verify(new Translation2d(0, 0), s.get(0));
        TestUtil.verify(new Translation2d(1, 0), s.get(1));
        TestUtil.verify(new Translation2d(1, 1), s.get(2));
        TestUtil.verify(new Translation2d(0, 1), s.get(3));
    }
}
