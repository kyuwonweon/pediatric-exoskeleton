from lib.Controllers.SM_states.StateInterface import StateInterface


class ExtensionState(StateInterface):
    def __init__(self, robot):
        super().__init__(robot)
        self.name = "Extension"
        self.q_des = 0.0
        self.dt = 2.0
        self.eps_pos = 10
        self.eps_vel = 10
        self.Fz_tresh = 10

    def handle(self):
        if self.first_time:
            self.first_time = False
            print("Extension State")
            self.set_KD_parameter(self.K, self.B)
            self.robot.set_transition_point(self.q_des, self.qdot_des, self.dt)

    def checkConditionForChangingState(self):
        return (
            self.robot.get_position() <= self.q_des + self.eps_pos
            and self.robot.get_velocity() <= self.eps_vel
        )

    def getNextState(self):
        self.first_time = True
        print("Extension to Flexion")
        return "Flexion"
