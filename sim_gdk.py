# ------------------------------------------------------------------------------
# Fake GDK API (same structure)
# ------------------------------------------------------------------------------

class JointState:
    def __init__(self, position=0.0):
        self.position = position

class JointStates:
    def __init__(self):
        self.group = "arm"
        self.states = []
        self.target_type = None

# ------------------------------------------------------------------------------
# Virtual Robot (GDK‑style API)
# ------------------------------------------------------------------------------

class SimulatedRobot:

    def __init__(self, fk_function, update_visual_function):
        self.fk = fk_function
        self.update_visual = update_visual_function

        # joint limits (mock limits for 3DOF arm)
        self.joint_limits = [
            (-3.14, 3.14),
            (-1.57, 1.57),
            (-1.57, 1.57),
        ]

    def move_arm(self, joint_states: JointStates):
        # Expect list of JointState
        if len(joint_states.states) != 3:
            raise ValueError("Expected 3 joints for 3DOF arm")

        # Extract target positions
        target_q = [js.position for js in joint_states.states]

        # Validate joint limits
        for i, q in enumerate(target_q):
            lo, hi = self.joint_limits[i]
            if not (lo <= q <= hi):
                print(f"[SimGDK] Joint {i} out of limits! {q} not in [{lo}, {hi}]")
                return False

        # Animate movement
        import numpy as np
        current_q = np.zeros(3)

        for alpha in np.linspace(0, 1, 80):
            q_now = (1-alpha)*current_q + alpha*np.array(target_q)
            positions = self.fk(q_now)
            self.update_visual(q_now)

        print("[SimGDK] Arm moved successfully.")
        return True
