import numpy as np
import plotly.graph_objects as go

# ==============================================================================
# 1) Simple 3-DOF forward kinematics (pure Python)
# ==============================================================================

L1 = 0.4
L2 = 0.4
L3 = 0.4

def fk(q):
    q1, q2, q3 = q

    p1 = np.array([0, 0, 0])
    p2 = np.array([L1*np.cos(q1), L1*np.sin(q1), 0])
    p3 = np.array([
        p2[0] + L2*np.cos(q1)*np.cos(q2),
        p2[1] + L2*np.sin(q1)*np.cos(q2),
        p2[2] + L2*np.sin(q2)
    ])
    p4 = np.array([
        p3[0] + L3*np.cos(q1)*np.cos(q2+q3),
        p3[1] + L3*np.sin(q1)*np.cos(q2+q3),
        p3[2] + L3*np.sin(q2+q3)
    ])

    return np.stack([p1, p2, p3, p4])


# ==============================================================================
# 2) GDK-like API
# ==============================================================================

class JointState:
    def __init__(self, position=0.0):
        self.position = position

class JointStates:
    def __init__(self):
        self.group = "arm"
        self.states = []


# ==============================================================================
# 3) Simulated Robot using GDK-style commands
# ==============================================================================

class SimulatedRobot:

    def __init__(self, fk_func):
        self.fk = fk_func
        self.joint_limits = [
            (-3.14, 3.14),
            (-1.57, 1.57),
            (-1.57, 1.57)
        ]

    def move_arm(self, joint_states: JointStates):
        if len(joint_states.states) != 3:
            raise ValueError("Expected 3 joints")

        target_q = np.array([js.position for js in joint_states.states])

        # Joint limit check
        for i, q in enumerate(target_q):
            lo, hi = self.joint_limits[i]
            if not (lo <= q <= hi):
                print(f"[SimGDK] Joint {i} out of limits: {q}")
                return False

        # Build trajectory frames
        frames = []
        for alpha in np.linspace(0, 1, 60):
            q_now = alpha * target_q
            P = self.fk(q_now)
            frames.append(
                go.Frame(
                    data=[go.Scatter3d(
                        x=P[:,0], y=P[:,1], z=P[:,2],
                        mode="lines+markers",
                        marker=dict(size=5)
                    )]
                )
            )

        # Initial
        P0 = self.fk(np.zeros(3))

        fig = go.Figure(
            data=[go.Scatter3d(
                x=P0[:,0], y=P0[:,1], z=P0[:,2],
                mode="lines+markers"
            )],
            frames=frames
        )

        # ==============================================================================
        # Stable axes — DO NOT MOVE OR RESCALE
        # ==============================================================================
        fig.update_layout(
            scene=dict(
                xaxis=dict(range=[-1.5, 1.5], autorange=False),
                yaxis=dict(range=[-1.5, 1.5], autorange=False),
                zaxis=dict(range=[-0.1, 1.5], autorange=False),
                aspectmode="cube",
            ),
            updatemenus=[{
                "type": "buttons",
                "showactive": False,
                "buttons": [{
                    "label": "Play",
                    "method": "animate",
                    "args": [
                        None,
                        {
                            "frame": {"duration": 30, "redraw": True},
                            "mode": "immediate",
                            "transition": {"duration": 0},
                        }
                    ]
                }]
            }]
        )

        fig.show()
        print("[SimGDK] Arm moved successfully.")
        return True


# ==============================================================================
# 4) Test
# ==============================================================================

robot = SimulatedRobot(fk)

cmd = JointStates()
cmd.states = [
    JointState(0.6),
    JointState(-0.4),
    JointState(0.2),
]

robot.move_arm(cmd)