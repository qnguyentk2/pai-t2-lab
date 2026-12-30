import unittest

from pai_lab.manipulation import BASE, Bench


@unittest.skipUnless(BASE.exists(), "Run python -m tools.setup_gripper first")
class TestGrasp(unittest.TestCase):
    def test_contact_lift_and_release(self):
        b = Bench()

        def run(n, close=0, up=0):
            for _ in range(n):
                b.step(close, up)

        def contacts():
            return {
                b.m.geom(i).name
                for c in b.d.contact
                for i in (c.geom1, c.geom2)
                if b.m.geom("bottle_wall").id in (c.geom1, c.geom2)
            }

        def height():
            return float(b.d.body("bottle").xpos[2])

        run(30)
        z = height()
        self.assertIn("table", contacts())
        run(90, close=1)
        run(110, up=1)
        run(100)
        self.assertGreater(height() - z, 0.10)
        self.assertNotIn("table", contacts())
        self.assertTrue({"right_link3_collision", "right_link4_collision"} <= contacts())
        print("Lift (cm):", round(100 * (height() - z), 2))
        run(90, close=-1)
        run(80)
        self.assertIn("table", contacts())
        self.assertAlmostEqual(height(), z, delta=0.01)
        b.reset()
        run(30)
        run(110, up=1)
        self.assertLess(height() - z, 0.01)
