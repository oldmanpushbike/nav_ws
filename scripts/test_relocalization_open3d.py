"""Synthetic actual Open3D search; not a real-map accuracy benchmark."""
from pathlib import Path
import sys
import numpy as np
import open3d as o3d
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/FAST_LIO_LOCALIZATION2/fast_lio_localization'))
from automatic_relocalization import search, acceptable
rng=np.random.default_rng(42)
# Asymmetric surface clusters, with enough structure for FPFH.
points=[]
for center,scale in [([0,0,0],[2,1,.2]),([3,1,1],[.2,1,1]),([-1,3,2],[1,.2,.5])]:
    points.append(rng.normal(size=(1800,3))*scale+center)
target=o3d.geometry.PointCloud();target.points=o3d.utility.Vector3dVector(np.vstack(points))
source=o3d.geometry.PointCloud(target)
t=np.eye(4);a=.4;t[:3,:3]=[[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]];t[:3,3]=[2,-1,.3]
source.transform(np.linalg.inv(t))
o3d.utility.random.seed(42)
result=search(source,target,dense_target=target)
assert acceptable(result),result
assert np.linalg.norm(result['transform'][:3,3]-t[:3,3])<.2,result
print('PASS synthetic Open3D global search:',{k:v for k,v in result.items() if k!='transform'})
