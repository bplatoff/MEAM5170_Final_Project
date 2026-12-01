"""run()'s build lock must not deadlock under Track C's batch shim.

    python -m unittest trackA.sim.test_build_lock
trackC/batch_sim.py locks <tmp>/meam5170_acados_build.lock and then calls run(), which calls acquire_build_lock().
If both used the same file, the second flock would block forever, even in the same process.
"""
import fcntl
import threading
import unittest
from pathlib import Path

from trackA.sim.run_waypoints import acquire_build_lock


class TestBuildLock(unittest.TestCase):
    def test_lock_is_free_while_the_batch_shim_holds_its_own(self):
        from trackC import batch_sim
        with open(batch_sim.BUILD_LOCK, "w") as shim_lock:
            fcntl.flock(shim_lock, fcntl.LOCK_EX)          # what batch_sim.simulate holds while it calls run()
            got = []
            worker = threading.Thread(target=lambda: got.append(acquire_build_lock()), daemon=True)
            worker.start()
            worker.join(timeout=5.0)
            self.assertTrue(got, "acquire_build_lock() blocked while the batch shim held its lock")
            got[0].close()

    def test_lock_still_excludes_a_second_holder(self):
        first = acquire_build_lock()
        try:
            with open(Path(first.name), "w") as second:
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(second, fcntl.LOCK_EX | fcntl.LOCK_NB)
        finally:
            first.close()


if __name__ == "__main__":
    unittest.main()
