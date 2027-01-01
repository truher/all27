package org.team100.lib.geometry.r2;

import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Translation2d;

public class PolygonTest {
    @Test
    void test0() {
        Polygon s = new Polygon(List.of(
                new Translation2d(0, 0),
                new Translation2d(1, 0),
                new Translation2d(1, 1),
                new Translation2d(0, 1)));
        List<Translation2d> sv = s.vertices();
        TestUtil.verify(new Translation2d(0, 0), sv.get(0));
        TestUtil.verify(new Translation2d(1, 0), sv.get(1));
        TestUtil.verify(new Translation2d(1, 1), sv.get(2));
        TestUtil.verify(new Translation2d(0, 1), sv.get(3));

        Polygon so = s.offset(0.1);
        List<Translation2d> sov = so.vertices();
        System.out.println(sov);
        TestUtil.verify(new Translation2d(-0.1, -0.1), sov.get(0));
        TestUtil.verify(new Translation2d(1.1, -0.1), sov.get(1));
        TestUtil.verify(new Translation2d(1.1, 1.1), sov.get(2));
        TestUtil.verify(new Translation2d(-0.1, 1.1), sov.get(3));
    }

    @Test
    void test1() {
        Polygon so = new Polygon(List.of(
                new Translation2d(-0.1, -0.1),
                new Translation2d(1.1, -0.1),
                new Translation2d(1.1, 1.1),
                new Translation2d(-0.1, 1.1)));
        List<Translation2d> sov = so.vertices();
        TestUtil.verify(new Translation2d(-0.1, -0.1), sov.get(0));
        TestUtil.verify(new Translation2d(1.1, -0.1), sov.get(1));
        TestUtil.verify(new Translation2d(1.1, 1.1), sov.get(2));
        TestUtil.verify(new Translation2d(-0.1, 1.1), sov.get(3));
    }

}
