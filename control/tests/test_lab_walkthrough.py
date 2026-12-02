"""The real executor code (verify / revisit / find with memory) on the simulated robot inside the real lab's floor
plan: walls and furniture from the lab's lidar map as obstacles, objects on the same spots as the policy
simulator. Slow (~1-2 min), so it only runs when asked:

    set LAB_WALKTHROUGH=1 && python manage.py test control.tests.test_lab_walkthrough -v 2
"""

import math
import os
import random
import shutil
import tempfile
import unittest

from django.test import TestCase, override_settings

from control.detector import SimDetector, set_detector
from control.executor import executor
from control.models import Job, MemoryCheck, ObjectMemory
from control.robot import set_robot
from control.robot.sim import SimRobotClient

TMP_MEDIA = tempfile.mkdtemp(prefix="tb_test_lab_")


def tearDownModule():
    shutil.rmtree(TMP_MEDIA, ignore_errors=True)


@unittest.skipUnless(os.environ.get("LAB_WALKTHROUGH"), "set LAB_WALKTHROUGH=1 to run the lab walkthrough")
@override_settings(MEDIA_ROOT=TMP_MEDIA)
class LabWalkthrough(TestCase):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        from control import revisit_sim as rs

        cls.lab = rs.Lab()
        lab = cls.lab
        # walls/furniture the lidar sees, every 10 cm
        cls.walls = [lab.centre(i, j) for i in range(0, lab.nx, 2) for j in range(0, lab.ny, 2)
                     if lab.occ[i * lab.ny + j] == 1]
        cls.world = rs.World(lab, seed=3)

    def setUp(self):
        self.robot = SimRobotClient(delay=0)
        self.robot.obstacles = list(self.walls)
        self.robot.objects = [(o.label, o.x, o.y) for o in self.world.objects]
        self.robot.docked = True
        set_robot(self.robot)
        set_detector(SimDetector())
        executor.run_inline = True
        self.log = []

    def tearDown(self):
        executor.run_inline = False
        set_robot(None)
        set_detector(None)
        print("\n".join(self.log))

    def run_job(self, kind, params):
        start = (self.robot.x, self.robot.y)
        job = executor.submit(kind, params)
        self.log.append(f"[{kind}] {job.state}: {job.message}  (robot now at {self.robot.x:.2f}, {self.robot.y:.2f}; "
                        f"{math.dist(start, (self.robot.x, self.robot.y)):.1f} m from start)")
        return job

    def test_a_day_in_the_lab(self):
        labels = sorted({o.label for o in self.world.objects})[:8]
        # 1. first look around from near the dock builds the memory
        self.run_job("sequence", {"steps": [{"kind": "undock"}, {"kind": "scan", "params": {"steps": 8, "objects": labels}}]})
        n0 = ObjectMemory.objects.count()
        self.log.append(f"memory after the first scan: {n0} entries: "
                        + ", ".join(f"{e.label}@({e.x:.1f},{e.y:.1f})" for e in ObjectMemory.objects.all()))
        self.assertGreater(n0, 0)
        # 2. people move things; pretend hours pass
        rng = random.Random(5)
        moved = []
        for e in ObjectMemory.objects.all():
            e.last_seen = e.last_seen.replace(year=e.last_seen.year) - __import__("datetime").timedelta(hours=6)
            e.first_seen = e.last_seen
            e.save()
        objs = list(self.robot.objects)
        for k, (label, x, y) in enumerate(objs):
            if any(e.label == label for e in ObjectMemory.objects.all()) and len(moved) < 2:
                spot = rng.choice(self.world.spots["desks"] + self.world.spots["tables"])
                objs[k] = (label, spot[0], spot[1])
                moved.append(label)
        self.robot.objects = objs
        self.log.append(f"moved: {moved}")
        # 3. idle-time revisit
        job = self.run_job("revisit", {"budget": 12, "return": False})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertTrue(MemoryCheck.objects.exists() or job.result.get("looks"))
        # 4. a request for something that was moved
        job = self.run_job("find", {"object": moved[0]})
        self.log.append(f"checks so far: {[(c.label, c.found) for c in MemoryCheck.objects.order_by('when')]}")
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        # 5. and one that wasn't
        stay = next((e.label for e in ObjectMemory.objects.filter(status="present") if e.label not in moved), None)
        if stay:
            job = self.run_job("find", {"object": stay})
            self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        # 6. home
        job = self.run_job("return_home", {})
        self.assertIn(job.state, (Job.SUCCEEDED, Job.FAILED))
