"""Offline tests of candidate gates; no ROS or robot commands."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
import numpy as np
regmod=types.ModuleType('o3d_regmod'); regmod.TransformationEstimationPointToPoint=object; regmod.TransformationEstimationPointToPlane=object
pipe=types.ModuleType('o3d_pipe'); pipe.registration=regmod
o3d=types.ModuleType('open3d'); o3d.pipelines=pipe
sys.modules['open3d']=o3d; sys.modules['open3d.pipelines']=pipe; sys.modules['open3d.pipelines.registration']=regmod
p = Path(__file__).resolve().parents[1]/'src/FAST_LIO_LOCALIZATION2/fast_lio_localization/automatic_relocalization.py'
spec = importlib.util.spec_from_file_location('auto_reloc', p)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

class Gates(unittest.TestCase):
    def test_quality(self):
        c = dict(transform=np.eye(4),fitness=.95,rmse=.08,correspondences=200,tilt=0.)
        self.assertTrue(m.acceptable(c))
        for key,value in [('rmse',.3),('fitness',.5),('correspondences',20),('tilt',1.)]:
            self.assertFalse(m.acceptable(dict(c, **{key:value})))
    def test_consistency(self):
        a=np.eye(4);b=np.eye(4);b[0,3]=.1
        self.assertTrue(m.consistent(a,b))
        b[0,3]=1
        self.assertFalse(m.consistent(a,b))

if __name__=='__main__':unittest.main()
