import pygame
import random
from numpy import cos, sin, pi
from sensor import SingleRayDistanceAndColorSensor, LidarSensor

class DifferentialDriveRobot:
    def __init__(self, env, x, y, theta, axel_length=40, wheel_radius=10, kinematic_timestep=0.01):
        self.env = env
        self.x = x
        self.y = y
        self.theta = theta 
        self.axel_length = axel_length 
        self.wheel_radius = wheel_radius 
        self.kinematic_timestep = kinematic_timestep
        self.collided = False

        self.left_motor_speed  = 0 
        self.right_motor_speed = 0 

        # The Lidar from Exercise 2.b
        self.lidar = LidarSensor(max_distance_cm=800, angular_resolution_deg=1)

        # Timers for Behavior 3 (Random Turns)
        self.time_since_turn = 0
        self.turn_interval = random.randint(4, 10) # Turn every 4 to 10 seconds
        self.is_turning = False
        self.turn_time_left = 0

    def move(self, robot_timestep): 
        self._step_kinematics(robot_timestep)
        self.collided = self.env.check_collision(self.get_robot_pose(), self.get_robot_radius())
        self.sense()

        if not self.lidar.latest_readings:
            return
            
        # Get distances from the Lidar
        dist_center = self.lidar.latest_readings[0][0]
        dist_left = self.lidar.latest_readings[270][0]
        dist_right = self.lidar.latest_readings[90][0]

        self.time_since_turn += robot_timestep

        # ==========================================
        # EXERCISE 3: SUBSUMPTION ARCHITECTURE
        # ==========================================

        # BEHAVIOR 3: Random Exploration (Highest Priority if active)
        # Prevents the robot from getting trapped in infinite loops!
        if not self.is_turning and self.time_since_turn > self.turn_interval:
            self.is_turning = True
            self.turn_time_left = random.uniform(0.5, 2.5) # Spin for a random duration
            self.time_since_turn = 0
            self.turn_interval = random.randint(4, 10)

        if self.is_turning:
            self.left_motor_speed = -pi / 4
            self.right_motor_speed = pi / 4
            self.turn_time_left -= robot_timestep
            if self.turn_time_left <= 0:
                self.is_turning = False 

        # BEHAVIOR 1: Obstacle Avoidance (Survival is top priority!)
        elif dist_center < 50 or dist_left < 40:
            # Danger ahead! Spin sharply to the right.
            self.left_motor_speed = pi / 2
            self.right_motor_speed = -pi / 2

        # BEHAVIOR 2: Wall Following
        elif dist_right < 90:
            # We see a wall on the right. Try to keep it exactly 50cm away.
            if dist_right < 50:
                # Too close! Drift slightly left.
                self.left_motor_speed = pi / 8
                self.right_motor_speed = pi / 4
            else:
                # Too far! Drift slightly right.
                self.left_motor_speed = pi / 4
                self.right_motor_speed = pi / 8

        # DEFAULT: Drive Straight
        else:
            self.left_motor_speed = pi / 3
            self.right_motor_speed = pi / 3

    def _step_kinematics(self, robot_timestep):
        for _ in range(int(robot_timestep / self.kinematic_timestep)): 
            pos = self._odometer(self.kinematic_timestep)
            self.x = pos.x
            self.y = pos.y
            self.theta = pos.theta

    def sense(self):
        obstacles = self.env.obstacle_walls 
        robot_pose = self.get_robot_pose()
        self.lidar.generate_beams_and_measure(robot_pose, obstacles)

    def _odometer(self, delta_time):
        left_angular_velocity = self.left_motor_speed
        right_angular_velocity = self.right_motor_speed
        v_x = cos(self.theta) * (self.wheel_radius * (left_angular_velocity + right_angular_velocity) / 2)
        v_y = sin(self.theta) * (self.wheel_radius * (left_angular_velocity + right_angular_velocity) / 2)
        omega = (self.wheel_radius * (left_angular_velocity - right_angular_velocity)) / self.axel_length
        next_x = self.x + (v_x * delta_time)
        next_y = self.y + (v_y * delta_time)
        next_theta = self.theta + (omega * delta_time)
        next_theta = next_theta % (2 * pi)
        return RobotPose(next_x, next_y, next_theta)

    def get_robot_pose(self):
        return RobotPose(self.x, self.y, self.theta)

    def get_robot_radius(self):
        return self.axel_length/2

    def draw(self, surface):
        pygame.draw.circle(surface, (0,255,0), center=(self.x, self.y), radius=self.axel_length/2, width = 1)
        half_axl = self.axel_length/2
        left_wheel_x = self.x - half_axl * sin(self.theta)
        left_wheel_y = self.y + half_axl * cos(self.theta)
        right_wheel_x = self.x + half_axl * sin(self.theta)
        right_wheel_y = self.y - half_axl * cos(self.theta)
        heading_length = half_axl + 2
        heading_x = self.x + heading_length * cos(self.theta)
        heading_y = self.y + heading_length * sin(self.theta)
        pygame.draw.line(surface, (0, 255, 0), (left_wheel_x, left_wheel_y), (right_wheel_x, right_wheel_y), 3)
        pygame.draw.line(surface, (255, 0, 0), (self.x, self.y), (heading_x, heading_y), 5)
        
        self.lidar.draw(self.get_robot_pose(), surface)

class RobotPose:
    def __init__(self, x, y, theta):
        self.x = x
        self.y = y
        self.theta = theta
    def __repr__(self) -> str:
        return f"x:{self.x},y:{self.y},theta:{self.theta}"