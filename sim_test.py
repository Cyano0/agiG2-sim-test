import numpy as np
import pinocchio as pin
from pinocchio.visualize import MeshcatVisualizer
import meshcat
from meshcat.geometry import Box
from meshcat.transformations import translation_matrix

model = pin.buildModelFromUrdf("robot_3dof.urdf")
data = model.createData()

viz = MeshcatVisualizer(model, None, None)
viz.initViewer(open=True)
viz.loadViewerModel()

q = pin.neutral(model)
viz.display(q)

viz.viewer["obstacle"].set_object(Box([0.2, 0.2, 0.2]))
viz.viewer["obstacle"].set_transform(translation_matrix([0.5, 0.0, 0.4]))

for t in np.linspace(0, 1, 60):
    q[1] = 0.5 * np.sin(2 * np.pi * t)
    q[2] = 0.3 * np.sin(2 * np.pi * t * 0.5)
    viz.display(q)
