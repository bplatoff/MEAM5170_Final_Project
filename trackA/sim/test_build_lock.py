"""run()'s build lock lets one process at a time build the scene and solvers.

    python -m unittest trackA.sim.test_build_lock
(The test that it did not deadlock under Track C's batch shim was removed with the shim: trackC/batch_sim.py now calls
run() directly and holds no lock of its own.)
"""
import fcntl
import unittest
from pathlib import Path

from trackA.sim.run_waypoints import acquire_build_lock


class TestBuildLock(unittest.TestCase):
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
