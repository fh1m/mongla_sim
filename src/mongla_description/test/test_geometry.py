import unittest

from model.geometry import transform_shaft, unit_axis, unit_wrench


class GeometryTest(unittest.TestCase):
    def test_row_major_point_and_direction(self):
        transform = (0, -1, 0, 0.2, 1, 0, 0, 0.4,
                     0, 0, 1, -0.1, 0, 0, 0, 1)
        point, direction = transform_shaft(transform, (0.3, 0, 0), (2, 0, 0))
        self.assertEqual(point, (0.2, 0.7, -0.1))
        self.assertEqual(direction, (0, 1, 0))
        self.assertEqual(unit_wrench(point, direction), (0, 1, 0, 0.1, 0, 0.2))

    def test_origin_along_shaft_does_not_change_wrench(self):
        self.assertEqual(unit_wrench((0.5, 0.25, 0), (0, 0, 1)),
                         unit_wrench((0.5, 0.25, -0.75), (0, 0, 1)))

    def test_outboard_pair_produces_pure_signed_roll(self):
        port = unit_wrench((0, 0.12, 0), (0, 0, 1))
        starboard = unit_wrench((0, -0.12, 0), (0, 0, -1))
        self.assertEqual(tuple(x+y for x, y in zip(port, starboard)),
                         (0, 0, 0, 0.24, 0, 0))
        reversed_port = unit_wrench((0, 0.12, 0), (0, 0, -1))
        self.assertNotEqual(tuple(x+y for x, y in zip(reversed_port, starboard)),
                            (0, 0, 0, 0.24, 0, 0))

    def test_reference_moves_torque_but_not_force(self):
        self.assertEqual(unit_wrench((0, 0.5, 0), (1, 0, 0), (0, 0.25, 0)),
                         (1, 0, 0, 0, 0, -0.25))

    def test_reject_reflection(self):
        reflection = (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1)
        with self.assertRaises(ValueError):
            transform_shaft(reflection, (0, 0, 0), (0, 0, 1))

    def test_reject_zero_and_nonfinite(self):
        for v in ((0, 0, 0), (0, 0, float('nan'))):
            with self.subTest(v=v), self.assertRaises(ValueError):
                unit_axis(v)


if __name__ == '__main__':
    unittest.main()
