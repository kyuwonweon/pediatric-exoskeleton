import pyb                                          # type: ignore
import json
import math

from lib.Hardware.imu_streamer import ImuStreamer
from lib.Hardware.servoMotorCM import ServoCM
import micropython                                  # type: ignore

from micropython import const                       # type: ignore

from lib.Robots.RobotInterface import Robot
import time

from lib.ll_common.error_flag import print_error
from lib.ll_common.novanta_constants import NovantaConstants as NOV

### const for Robot
_GRAVITY= const(9.81)



class CMBenchTop(Robot):
    def __init__(self, robot_file,
                 robot_name, controller_board, device_type,
                 device_parameters
                 ):
        super().__init__(robot_file, robot_name,
                         device_parameters)

        # Servo params specifics of Novanta (all other params are defined in the super class)
        self.Kpp = 0.0
        self.Kpv = 0.0
        self.Kpt = 0.0

        self.KNEE_JOINT_ENC_COEF = 360 / 2**12
        self.TORQUE_CONSTANT_LARGE_MOTOR = 0.13 # [Nm/A] from AKE60-*-KV80 quasi direct sheet

        self.K =0.0
        self.B =0.0

        self.position_limits = self.params[robot_name].get("position_limits", [-90, 120])

        robot_cfg = self.params[robot_name]
        direction = robot_cfg.get("joint_direction", 1)
        if isinstance(direction, bool) or direction not in (-1, 1):
            raise ValueError("joint_direction must be +1 or -1")
        self.joint_direction = int(direction)
        self.joint_zero_deg = float(robot_cfg.get("joint_zero_deg", 0.0))
        if not math.isfinite(self.joint_zero_deg):
            raise ValueError("joint_zero_deg must be finite")

        self.pos_incr_encoder = 0
        self.offset_incr_encoder = 0

        self.transmission = 8

        self.reference_position = 0.0

        # imu sensor (BNO085 on the board, which sits on the pelvis shell -> measures pelvis tilt)
        self.imu_str = ImuStreamer()  # its .angles array holds [roll, pitch, sag] in deg

        # servo
        current_limit = self.params["servo"]["CURRENT_LIMIT"]  # TODO: move in servo
        joint_offset = self.params[robot_name]["jointOffset"]
        self._initialize_servo(current_limit, joint_offset)
        # update timer
        self._start_timer()



    ###########################
    ### PUBLIC METHODS
    ### GETTER FUNCTIONS ###
    def get_theta_des(self):
        return self._servo_to_joint_angle(
            self.servo.position_commanded * self.KNEE_JOINT_ENC_COEF
        )
    def get_position_incr_encoder(self):
        return self._wrap_angle(self.pos_incr_encoder + self.offset_incr_encoder)
    def get_torque_des(self):
        return self.joint_direction * self.servo.torque_commanded
    def get_torque_act(self):
        return self.joint_direction * self.servo.actual_torque
    def get_current(self):
        return self.servo.get_current()
    def get_tempetature(self):
        return self.servo.get_temperature()
    def get_imu_angles(self):
        return self.imu_str.angles  # [roll, pitch, sag] deg (not for use inside interrupts if copied)


    def create_report(self, out, index) -> int:
        new_index = super().create_report(out, index)

        # all robot report has dimension defined in params file
        # first three are filled in the interface and dedicated to:
        # 0 - position
        # 1 - velocity
        # 2 - acceleration
        # ---- locally defined ----  (bag field = slot + 1, field 0 is the report time)
        # 3 - IMU roll  (deg)   was loadcell Fz (always 0 on this robot)
        # 4 - IMU pitch (deg)   was loadcell My (always 0 on this robot)
        # 5 - thigh incremental encoder
        # 6 - IMU sag angle (deg), same as the Fox knee uses
        out[new_index] = self.imu_str.angles[0]
        out[new_index + 1] = self.imu_str.angles[1]
        out[new_index + 2] = self.get_position_incr_encoder()
        out[new_index + 3] = self.imu_str.angles[2]
        # current and temperature
        out[new_index +4] = self.get_current()
        out[new_index +5] = self.get_tempetature()
        return index + self.rep_robot_msg_dim

    #### INITIALIZE FUNCTIONS

    def enable(self, active):
        self.servo.enable(active)
        pyb.delay(1000)
        # self.servo.change_to_Position_profile()
        pyb.delay(200)
        # Hold the measured servo position, not a stale/clamped joint target.
        # This must not move the joint when its coordinate zero is changed.
        self.servo.set_pos_loop_set_point(int(self.servo.position))
        self._update_position()
        pyb.delay(200)

        # default set the servo in PVT mode
        # FOR the moment default is PVT profile
        self.servo.change_PVT_profile()
        self.run = True

        self._update_position()
        self.offset_incr_encoder = self._wrap_angle(self.pos - self.pos_incr_encoder)

    ### CALIBRATION FUNCTIONS
    def calibrate_IMU(self):
        # Stand upright and still: the current orientation becomes the zero.
        print("Calibrating IMU")
        self.imu_str.reset_orientation()

    def calibrate(self, msg, index) -> bool:
        """Called from the CAN command's calibration flags. msg[index+0] == 1 -> IMU calibration."""
        if int(msg[index + 0]) == 1:
            self.calibrate_IMU()
        return True

    #########################
    #### setter functions
    def change_to_Position_profile(self):
        if self.servo.get_profiler() == "PVT":
            self.servo.change_to_Position_profile()
            self.set_position_set_point(self.get_position())
        elif self.servo.get_profiler() == "P":
            print("Robot already in position profiler")
        else:
            raise ValueError("Profiler not recognized")

    def change_to_PVT_profiler(self):
        if self.servo.get_profiler() == "P":
            self.servo.change_PVT_profile()
        elif self.servo.get_profiler() == "PVT":
            print("Robot already in PVT profiler")
        else:
            raise ValueError("Profiler not recognized")

    def set_position_set_point(self, position):
        if self.servo.get_profiler() == "P":
            # bound positions
            position = max(position, self.position_limits[0])
            position = min(position, self.position_limits[1])

            # position should be in degs
            position = int(self._joint_to_servo_angle(position) / self.KNEE_JOINT_ENC_COEF)
            self.servo.set_pos_loop_set_point(position)
        else:
            print("The current profiler doesn't support this method!")

    def set_transition_point(self, pos, vel = 0.0, dt = 1.0):
        """
        THis function set a position in the servo (specific for PVT profiler)
        Args:
            pos (float): The angle in degrees.
            vel (float): The velocity in degs/s. This is the arriving velocity. By default is zero.
            dt (float): The time in seconds. For interpolation profiler this is not used.
                        The one used for this mode is the product between the exp and the mantissa one.
        Returns:
            None
        """
        pos = max(pos, self.position_limits[0])
        pos = min(pos, self.position_limits[1])

        if self.servo.get_profiler() == "PVT":
            pos = int(self._joint_to_servo_angle(pos) / self.KNEE_JOINT_ENC_COEF)
            # Convert degs/s to rev/s
            vel = self.joint_direction * vel / 360
            self.servo.append_execute_buffer(pos, vel, dt)
        else:
            print("The current profiler doesn't support this method!")

    def set_tau_offset(self, tau=0.0):
        self.servo.set_tau_offset(self.joint_direction * tau)

    def set_KD_parameter(self, K: float, B: float) -> None:
        """
        Function to set the stiffness and damping parameter.
            :param K: Stiffness coefficient. The value must be in the range [0, 2]. If value exceeds the range the bound value will be applied.
            :param B: Damping coefficient. The value must be in the range [0, 0.1]. If value exceeds the range the bound value will be applied.
            :return: None
        """
        if K < self.K_bounds[0] or K > self.K_bounds[1]:
            print(f'KD parameter must be in the range [{self.K_bounds[0]}, {self.K_bounds[1]}]. Buonded value applied')
            K = min(max(self.K_bounds[0], K), self.K_bounds[1])
        if B < self.B_bounds[0] or B > self.B_bounds[1]:
            print(f'Damping parameter must be in the range [{self.B_bounds[0]}, {self.B_bounds[1]}]. Buonded value applied')
            B = min(max(self.B_bounds[0], B), self.B_bounds[1])
        print('K = ', K)
        print('D = ', B)
        self.K = K
        self.B = B


    #####################
    ### PRIVATE

    @staticmethod
    def _wrap_angle(angle):
        return (angle + 180) % 360 - 180

    def _servo_to_joint_angle(self, angle):
        # The servo already applies jointOffset; joint_zero_deg is in that
        # calibrated servo frame, not an additional raw-encoder calibration.
        return self._wrap_angle(self.joint_direction * (angle - self.joint_zero_deg))

    def _joint_to_servo_angle(self, angle):
        return self._wrap_angle(self.joint_zero_deg + self.joint_direction * angle)

    ## Initialize functions
    def _initialize_servo(self, current_limit, joint_offset):
        self.servo = ServoCM(CURRENT_LIMIT=current_limit,
                             device_parameters=self.device_parameters,
                             joint_offset= joint_offset)
    # update functions
    def _update_position(self, static =False):
        # function that return and update the value of position
        if static:
            pos = self.servo._servo.read_uint(NOV.ACTUAL_POSITION) * self.KNEE_JOINT_ENC_COEF
        else:
            pos = self.servo.position * self.KNEE_JOINT_ENC_COEF
        pos_incr_enc = self.servo.position_incremental_encoder * (360 / 2**8) / self.transmission
        self.pos = self._servo_to_joint_angle(pos)
        self.pos_incr_encoder = self._wrap_angle(self.joint_direction * pos_incr_enc)
    def _update_velocity(self):
        # function that update and return the value of vel
        self.vel = self.joint_direction * self.servo.velocity * 360.0
    def _update_acceleration(self):
        self.acc = self.joint_direction * self.servo.acceleration * 360.0
    def _update_K(self):
        if self.B > 0.3:
            self.B = 0.3
        # self.Kpv = 360.0 * self.B / self.n  # motor velocity
        self.Kpv = 360.0 * self.B  # joint velocity
        # Avoid division by zero when Kpv is zero
        if self.Kpv == 0.0:
            self.Kpp = 0.0
        # The normal controller case:
        else:
            self.Kpp = self.K * self.KNEE_JOINT_ENC_COEF / self.Kpv
        self.Kpt = (
                1.0 / (self.transmission * self.TORQUE_CONSTANT_LARGE_MOTOR)
        )
        self.servo.set_Kpp(self.Kpp)
        self.servo.set_Kpv(self.Kpv)
        self.servo.set_Kpt(self.Kpt)

    def _update_imu(self):
        # Runs in the timer interrupt: no allocation allowed, so the streamer fills its own array.
        self.imu_str.update_angles()


    def _update_callback(self, timer_object):
        if self.run:
            # update kin
            self._update_position()
            self._update_velocity()
            self._update_acceleration()
            self._compute_transmission()
            self._update_K()
            # update sensors
            self._update_imu()




