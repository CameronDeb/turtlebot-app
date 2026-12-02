import math
import shutil
import tempfile
from datetime import timedelta

from django.test import SimpleTestCase, TestCase, override_settings
from django.utils import timezone

from control import memory, revisit, revisit_app
from control.commands import CommandError, validate
from control.detector import SimDetector, set_detector
from control.executor import executor
from control.interpreter import RuleBasedInterpreter
from control.models import Job, MemoryCheck, ObjectMemory
from control.revisit import Belief, ChangeModel, Spot
from control.robot import set_robot
from control.robot.sim import SimRobotClient

TMP_MEDIA = tempfile.mkdtemp(prefix="tb_test_revisit_")


def tearDownModule():
    shutil.rmtree(TMP_MEDIA, ignore_errors=True)


def straight(a, b):
    return math.dist(a, b)


class PolicyMathTests(SimpleTestCase):
    def test_false_positive_chance_falls_with_score_and_views(self):
        weak = Belief(1, "mug", 0, 0, 0.0, views=1, best_score=0.42)
        strong = Belief(2, "mug", 0, 0, 0.0, views=1, best_score=0.75)
        weak3 = Belief(3, "mug", 0, 0, 0.0, views=3, best_score=0.42, view_dirs=[0, 90])
        self.assertGreater(revisit.p_false(weak), 0.4)
        self.assertLess(revisit.p_false(strong), 0.05)
        self.assertLess(revisit.p_false(weak3), revisit.p_false(weak) / 3)

    def test_staleness_grows_with_time_and_touch(self):
        m = ChangeModel()
        b = Belief(1, "mug", 1.0, 1.0, last_seen=0.0, best_score=0.8)
        self.assertLess(revisit.p_moved(b, 0.5, m), revisit.p_moved(b, 20.0, m))
        b.touched = 0.1
        self.assertGreaterEqual(revisit.p_moved(b, 0.2, m), revisit.TOUCHED_P)

    def test_change_model_learns_busy_and_quiet_areas(self):
        m = ChangeModel()
        for k in range(10):
            m.observe(0.5, 0.5, 4.0, found=False)  # desk: moved every time it was checked
            m.observe(6.5, 6.5, 4.0, found=True)  # shelf: never
        self.assertGreater(m.rate(0.5, 0.5), 5 * m.rate(6.5, 6.5))

    def test_rate_fit_is_not_fooled_by_long_gaps(self):
        # moves at 0.2/h, checked once a night (15 h): almost always "moved" - counting 1 move per 15 h would say
        # 0.067/h; the right likelihood recovers a rate near the truth
        import random
        rng = random.Random(1)
        m = ChangeModel()
        for _ in range(60):
            m.observe(0.5, 0.5, 15.0, found=rng.random() < math.exp(-0.2 * 15.0))
            m.observe(0.5, 0.5, 1.0, found=rng.random() < math.exp(-0.2 * 1.0))
        self.assertGreater(m.rate(0.5, 0.5), 0.12)
        self.assertLess(m.rate(0.5, 0.5), 0.35)

    def test_recent_change_nearby_raises_the_rate_for_a_while(self):
        m = ChangeModel()
        base = m.rate(2.0, 2.0, now=10.0)
        m.observe(2.5, 2.0, 3.0, found=False, when=10.0)
        self.assertGreater(m.rate(2.0, 2.0, now=10.5), base + 0.1)
        self.assertLess(m.rate(2.0, 2.0, now=40.0) - m.rate(2.0, 2.0), 0.01)

    def test_not_found_is_blamed_on_a_false_positive_when_that_is_likelier(self):
        weak, strong = ChangeModel(), ChangeModel()
        for k in range(5):
            phantom = Belief(k, "mug", 3.0, 3.0, last_seen=0.0, best_score=0.41)  # one weak sighting each
            revisit.learn_from_check(weak, phantom, 1.0, found=False)
            real = Belief(k, "mug", 3.0, 3.0, last_seen=0.0, best_score=0.8, views=3)
            revisit.learn_from_check(strong, real, 1.0, found=False)
        self.assertLess(weak.rate(3.0, 3.0), 0.5 * strong.rate(3.0, 3.0))

    def test_request_order_tries_likely_spots_first_and_skips_stale_ones(self):
        m = ChangeModel()
        now = 100.0
        fresh_far = Belief(1, "mug", 4.0, 0.0, last_seen=99.5, best_score=0.8, views=3)
        old_near = Belief(2, "mug", 1.0, 0.0, last_seen=10.0, best_score=0.8, views=3)
        phantom = Belief(3, "mug", 0.5, 0.5, last_seen=99.0, best_score=0.41)
        ours = revisit.OursPolicy().request_order([fresh_far, old_near, phantom], (0, 0), straight, now, m)
        # the doubtful sighting next to the robot is worth a quick look first (chance per metre), then the fresh
        # one; the 90 h old one last
        self.assertEqual([b.id for b in ours], [3, 1, 2])
        # in one queue with places to search from, the 90 h old spot loses to looking around right here
        pick = revisit.OursPolicy().request_next([old_near], [Spot(0.0, 0.0), Spot(5.0, 5.0)], (0, 0), straight,
                                                 now, m)
        self.assertEqual(pick[0], "look")
        self.assertEqual((pick[1].x, pick[1].y), (0.0, 0.0))
        pick = revisit.OursPolicy().request_next([fresh_far], [Spot(0.0, 0.0)], (0, 0), straight, now, m)
        self.assertEqual(pick, ("check", fresh_far))
        age = revisit.AgePolicy().request_order([fresh_far, old_near, phantom], (0, 0), straight, now, m)
        self.assertEqual([b.id for b in age], [1, 3, 2])

    def test_idle_checks_go_where_memory_is_likely_wrong_per_metre(self):
        m = ChangeModel()
        now = 50.0
        demand = {"mug": 3.0, "drill": 1.0}
        stale_mug = Belief(1, "mug", 2.0, 0.0, last_seen=30.0, best_score=0.8, views=2)
        fresh_mug = Belief(2, "mug", 1.0, 1.0, last_seen=49.9, best_score=0.8, views=2)
        old_drill = Belief(3, "drill", 2.0, 0.5, last_seen=1.0, best_score=0.8, views=2)
        pick = revisit.OursPolicy(explore=False).maintenance_pick(
            [stale_mug, fresh_mug, old_drill], [], (0, 0), 10.0, straight, now, m, demand, view=lambda b: (b.x, b.y))
        self.assertEqual(pick[1].id, 1)
        pick = revisit.AgePolicy().maintenance_pick(
            [stale_mug, fresh_mug, old_drill], [], (0, 0), 10.0, straight, now, m, demand, view=lambda b: (b.x, b.y))
        self.assertEqual(pick[1].id, 3)

    def test_ours_looks_where_moved_things_turn_up(self):
        m = ChangeModel()
        for _ in range(5):
            m.observe_arrival(4.0, 4.0)
        lost = Belief(1, "mug", 0.0, 2.0, last_seen=0.0, best_score=0.8, status="missing")
        spots = [Spot(4.2, 4.0), Spot(-3.0, -3.0)]
        pick = revisit.OursPolicy().maintenance_pick([lost], spots, (0, 0), 20.0, straight, 10.0, m, {"mug": 3.0},
                                                     view=lambda b: (b.x, b.y))
        self.assertEqual(pick[0], "look")
        self.assertEqual((pick[1].x, pick[1].y), (4.2, 4.0))


class CommandTests(SimpleTestCase):
    def test_validate(self):
        self.assertEqual(validate("verify", {"object": "the Mug"}), {"object": "mug"})
        self.assertEqual(validate("verify", {"id": "4"}), {"id": 4})
        self.assertEqual(validate("revisit", {}), {"budget": 8.0, "policy": "ours", "return": True})
        with self.assertRaises(CommandError):
            validate("revisit", {"policy": "random"})
        with self.assertRaises(CommandError):
            validate("verify", {})

    def test_interpreter(self):
        i = RuleBasedInterpreter()
        self.assertEqual(i.parse_clause("check the mug"), ("verify", {"object": "mug"}))
        self.assertEqual(i.parse_clause("check if the backpack is still there"), ("verify", {"object": "backpack"}))
        self.assertEqual(i.parse_clause("check the room"), ("revisit", {}))
        self.assertEqual(i.parse_clause("revisit"), ("revisit", {}))


@override_settings(MEDIA_ROOT=TMP_MEDIA)
class RobotRevisitTests(TestCase):
    """The real executor code on the simulated robot: drive to remembered spots, look, update the memory."""

    def setUp(self):
        self.robot = SimRobotClient(delay=0)
        self.robot.docked = False
        set_robot(self.robot)
        set_detector(SimDetector())
        executor.run_inline = True

    def tearDown(self):
        executor.run_inline = False
        set_robot(None)
        set_detector(None)

    def remember(self, label, x, y, hours_ago=0.0, score=0.8, views=2):
        t = timezone.now() - timedelta(hours=hours_ago)
        return ObjectMemory.objects.create(label=label, x=x, y=y, frame="map", first_seen=t, last_seen=t, views=views,
                                           weight=1.0, best_score=score, last_score=score, view_dirs=[180.0, 230.0])

    def test_verify_confirms_an_object_still_there(self):
        self.robot.objects = [("mug", 3.0, 1.0)]
        e = self.remember("mug", 3.05, 0.95, hours_ago=5)
        job = executor.submit("verify", {"object": "mug"})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertIn("still there", job.message)
        e.refresh_from_db()
        self.assertEqual(e.status, ObjectMemory.PRESENT)
        self.assertIsNotNone(e.last_checked)
        c = MemoryCheck.objects.get()
        self.assertTrue(c.found)
        self.assertAlmostEqual(c.hours_since_seen, 5.0, delta=0.1)
        self.assertLess(math.dist((self.robot.x, self.robot.y), (3.0, 1.0)), 1.7)  # drove over to look

    def test_verify_marks_a_moved_object_missing(self):
        self.robot.objects = [("mug", -2.0, 3.0)]  # it was moved
        e = self.remember("mug", 3.0, 1.0, hours_ago=20)
        job = executor.submit("verify", {"object": "mug"})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertIn("not there", job.message)
        e.refresh_from_db()
        self.assertEqual(e.status, ObjectMemory.MISSING)
        c = MemoryCheck.objects.get()
        self.assertFalse(c.found)
        self.assertGreater(c.moved_share, 0.5)  # strong, well-seen entry: put down to "moved", not "never there"

    def test_verify_goes_round_an_obstacle(self):
        self.robot.objects = [("backpack", 3.5, 0.0)]
        self.robot.obstacles = [(1.5, y / 20) for y in range(-12, 13)]  # a wall segment in the way
        self.remember("backpack", 3.5, 0.0, hours_ago=2)
        job = executor.submit("verify", {"object": "backpack"})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertIn("still there", job.message)

    def test_find_tries_the_remembered_spot_first(self):
        self.robot.objects = [("backpack", -2.5, -1.0)]  # behind the robot
        self.remember("backpack", -2.45, -1.05, hours_ago=1)
        job = executor.submit("find", {"object": "backpack"})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertTrue(job.result.get("from_memory"))
        e = ObjectMemory.objects.get(label="backpack")
        self.assertIsNotNone(e.touched)  # handed over: the policy now expects it to move

    def test_find_falls_back_to_looking_round_when_memory_is_stale(self):
        self.robot.objects = [("backpack", 2.5, 0.3)]  # in front; memory says behind
        old = self.remember("backpack", -2.5, -1.0, hours_ago=3)
        job = executor.submit("find", {"object": "backpack"})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertFalse(job.result.get("from_memory"))
        old.refresh_from_db()
        self.assertEqual(old.status, ObjectMemory.MISSING)
        self.assertTrue(ObjectMemory.objects.filter(label="backpack", status="present").exists())

    def test_find_skips_a_memory_that_is_probably_stale(self):
        self.robot.objects = [("backpack", 2.5, 0.3)]
        self.remember("backpack", -2.5, -1.0, hours_ago=200)  # over a week old: p_valid tiny
        job = executor.submit("find", {"object": "backpack"})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertFalse(MemoryCheck.objects.exists())  # didn't waste a trip there

    def test_revisit_checks_what_is_likely_out_of_date(self):
        self.robot.objects = [("mug", 1.5, 2.0), ("drill", 2.5, -1.5)]
        mug = self.remember("mug", 3.0, 2.5, hours_ago=30)  # moved since (the sim has it elsewhere)
        drill = self.remember("drill", 2.5, -1.5, hours_ago=0.2)  # just seen
        job = executor.submit("revisit", {"budget": 8, "return": False})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        mug.refresh_from_db()
        self.assertEqual(mug.status, ObjectMemory.MISSING)
        checked = [c["id"] for c in job.result.get("checked", [])]
        self.assertEqual(checked[:1], [mug.id])
        self.assertNotIn(drill.id, checked)  # fresh: not worth the trip

    def test_age_policy_runs_too(self):
        self.robot.objects = [("mug", 2.0, 1.0)]
        self.remember("mug", 2.0, 1.0, hours_ago=3)
        job = executor.submit("revisit", {"budget": 6, "policy": "age", "return": False})
        self.assertEqual(job.state, Job.SUCCEEDED, job.message)
        self.assertTrue(MemoryCheck.objects.exists())


class AppBridgeTests(TestCase):
    def test_change_model_from_history(self):
        t = timezone.now()
        for k in range(6):
            MemoryCheck.objects.create(label="mug", x=0.5, y=0.5, when=t, hours_since_seen=4, found=False, moved_share=1.0)
            MemoryCheck.objects.create(label="drill", x=6.5, y=6.5, when=t, hours_since_seen=4, found=True)
        m = revisit_app.change_model()
        self.assertGreater(m.rate(0.5, 0.5), 3 * m.rate(6.5, 6.5))

    def test_demand_counts_find_requests(self):
        Job.objects.create(kind="find", params={"object": "mug"})
        Job.objects.create(kind="find", params={"object": "mug"})
        memory.record_sighting("drill", (1, 1), 0.8, (0, 0), (0, 0, 0))
        d = revisit_app.demand()
        self.assertEqual(d["mug"], 3.0)
        self.assertEqual(d["drill"], 1.0)
