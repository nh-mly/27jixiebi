import json
import unittest
from urllib.request import build_opener, ProxyHandler

from viewer.gravity_view_server import PoseViewer
from dynamics.urdf_gravity import ArmModel, load_calibration


class ViewerTest(unittest.TestCase):
    def test_local_meshes(self):
        model = ArmModel()
        viewer = PoseViewer(model, load_calibration(), False, 0, tuple(range(6)))
        self.addCleanup(viewer.close)
        client = build_opener(ProxyHandler({}))

        def read(path):
            with client.open(f"http://127.0.0.1:{viewer.port}{path}", timeout=3) as reply:
                return reply.read()

        self.assertIn(b"viewer.js", read("/"))
        self.assertTrue(read("/viewer.js"))
        meta = json.loads(read("/model"))
        self.assertEqual(meta["robot"], "Custom controller 2")
        self.assertEqual(len(meta["links"]), 7)
        for link, original in zip(meta["links"], model.links):
            self.assertEqual(read(link["mesh"]), original["mesh"].read_bytes())
