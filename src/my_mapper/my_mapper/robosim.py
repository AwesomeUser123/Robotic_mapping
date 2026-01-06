import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, MapMetaData
from std_msgs.msg import Header
import numpy as np
import random


print("Node has started")
# ==========================================
# 1. SENSE CLASS: Handles Data Collection
# ==========================================
import math
import time
np.random.seed(None)

class Sense:
    def __init__(self):
        # ... (previous variables) ...
        self.last_pos_x = 0.0
        self.last_pos_y = 0.0
        self.last_check_time = time.time()
        self.is_stuck = False

    import math

    def update_odom(self, msg):
        self.pos_x = msg.pose.pose.position.x
        self.pos_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    def update_scan(self, msg):
        self.scan_data = msg
        ranges = np.array(msg.ranges)
        ranges[np.isinf(ranges)] = msg.range_max

        n = len(ranges)
        center = n // 2
        span = n // 12  # ~15 degrees

        self.dist_front = np.min(ranges[center - span : center + span])
        self.dist_left  = np.min(ranges[center + span : center + 3*span])
        self.dist_right = np.min(ranges[center - 3*span : center - span])


    def check_if_stuck(self, current_linear_v):
        now = time.time()
        if now - self.last_check_time > 0.8:
            if abs(self.pos_x - self.last_pos_x) <= 0.01 and abs(self.pos_y - self.last_pos_y) <= 0.01:
                self.is_stuck = True
                print("RObot is stuck")
            else:
                self.is_stuck = False
                print("RObot is not stuck")

            self.last_pos_x = self.pos_x
            self.last_pos_y = self.pos_y
            self.last_check_time = now
        
        return self.is_stuck
# ==========================================
# 2. PLAN CLASS: Handles Decision Logic
# ==========================================
class Plan:
    def __init__(self):
        self.safe_limit = 0.7
        self.state = "FORWARD"
        self.target_yaw = 0.0
        self.current_v = 0.0
        
        # Anti-Spin Rules
        self.consecutive_turns = 0
        self.max_consecutive_turns = 5 
        self.last_recovery_time = 0.0
        self.recovery_cooldown = 2.0 

    def get_decision(self, sense_module):
        now = time.time()

        # 1. EMERGENCY STUCK CHECK
        if sense_module.check_if_stuck(self.current_v):
            if now - self.last_recovery_time > self.recovery_cooldown:
                self.state = "RECOVERING"
                self.last_recovery_time = now
                # Recovery: Spin 180 degrees
                self.start_turn(sense_module.yaw, math.pi) 
                return 0.05, 0.5

        # 2. STATE: TURNING / RECOVERING
        if self.state in ["TURNING", "RECOVERING"]:
            # Call the helper function defined below
            v, w = self.execute_rotation(sense_module.yaw)
            self.state = "FORWARD"
            self.current_v = v
            return v, w

        # 3. ANTI-SPIN OVERRIDE
        if self.consecutive_turns >= self.max_consecutive_turns:
            self.consecutive_turns = 0 
            return 0.15, 0.0 

        # 4. STATE: FORWARD
        if sense_module.dist_front > self.safe_limit:
            self.consecutive_turns = 0 
            turn_bias = sense_module.dist_right - sense_module.dist_left
            w = np.clip(0.6 * turn_bias, -0.4, 0.4) 
            self.current_v = 0.2
            return 0.2, w
        
        # 5. TRANSITION TO TURN
        self.state = "TURNING"
        self.consecutive_turns += 1
        
        left_is_safe = sense_module.dist_left > self.safe_limit
        right_is_safe = sense_module.dist_right > self.safe_limit

        # Case A: Both sides are open - Pick the best one or randomize if equal
        if left_is_safe and right_is_safe:
            if abs(sense_module.dist_left - sense_module.dist_right) < 0.1:
                # True Tie: Both are clear, pick random
                delta = math.pi/2 if np.random.random() > 0.5 else -math.pi/2
            else:
                # One is significantly more open than the other
                delta = math.pi/2 if sense_module.dist_left > sense_module.dist_right else -math.pi/2
            self.start_turn(sense_module.yaw, delta)

        # Case B: Only Left is safe
        elif left_is_safe:
            self.start_turn(sense_module.yaw, math.pi / 2)

        # Case C: Only Right is safe
        elif right_is_safe:
            self.start_turn(sense_module.yaw, -math.pi / 2)

        # Case D: Dead End - Everything is blocked
        else:
            self.start_turn(sense_module.yaw, math.pi)
    # ==========================================
    # HELPER FUNCTIONS ADDED BELOW
    # ==========================================

    def start_turn(self, current_yaw, delta):
        """Calculates the absolute target angle the robot should face."""
        self.target_yaw = self.normalize_angle(current_yaw + delta)

    def execute_rotation(self, current_yaw):
        """Calculates the angular velocity to reach target_yaw."""
        error = self.normalize_angle(self.target_yaw - current_yaw)
        
        # Stop turning if within ~4.5 degrees
        if abs(error) < 0.08:
            return 0.0, 0.0
        
        # w > 0 is CCW (Left), w < 0 is CW (Right)
        w = 0.6 if error > 0 else -0.6
        return 0.05, w

    def normalize_angle(self, angle):
        """Wraps angle to [-pi, pi] so the robot takes the shortest turn path."""
        return math.atan2(math.sin(angle), math.cos(angle))
    # ... execute_turn, start_turn, and normalize_angle remain the same ...
# ==========================================
# 3. ACT CLASS: Handles Communication/Execution
# ==========================================
class Act:
    def __init__(self, node):
        self.node = node
        # Match the robot's Best Effort expectation
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )
        self.publisher = node.create_publisher(TwistStamped, '/diffdrive_controller/cmd_vel', qos)

    def execute(self, linear_v, angular_w):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = linear_v
        msg.twist.angular.z = angular_w
        self.publisher.publish(msg)

# ==========================================
# MAIN NODE: The Orchestrator
# ==========================================
class MapperBrain(Node):
    def __init__(self):
        super().__init__('mapper_brain_node')
        self.sense = Sense()
        self.plan = Plan()
        self.act = Act(self)
        self.mapper = MappingHelper() # Your helper class

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)

        self.create_subscription(LaserScan, '/scan', self.sense.update_scan, 10)
        self.create_subscription(Odometry, '/odom', self.sense.update_odom, 10)
        
        # TIMER 1: Fast loop for Physics/Movement
        self.timer = self.create_timer(2, self.run_cycle)

        # TIMER 2: Slower loop (2.0s) for Map Publishing
        # This prevents the CPU from lagging due to high-frequency map updates
        self.map_timer = self.create_timer(5.0, self.publish_map)


        # Timer to save the map every 10 seconds
        self.save_timer = self.create_timer(10.0, self.save_map)

    def publish_map(self):
        try:
            msg = OccupancyGrid()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'odom'  

            # Map Metadata
            msg.info.map_load_time = msg.header.stamp
            msg.info.resolution = self.mapper.res
            msg.info.width = self.mapper.width_cells
            msg.info.height = self.mapper.height_cells
            
            # Set origin (where cell [0,0] is in the world)
            msg.info.origin.position.x = float(self.mapper.origin_x)
            msg.info.origin.position.y = float(self.mapper.origin_y)
            msg.info.origin.orientation.w = 1.0

            # Convert float probabilities to ROS int8
            # We transpose or use order='F' because ROS grids are column-major
            flat_grid = self.mapper.grid.flatten(order='F')
            
            processed_data = []
            for val in flat_grid:
                if val == 0.0:
                    processed_data.append(-1)  # Unknown (Gray)
                else:
                    # -1.0 (Wall) -> 100 (Black), 1.0 (Free) -> 0 (White)
                    occ = int((1.0 - val) * 50)
                    processed_data.append(max(0, min(100, occ)))

            msg.data = [int(i) for i in processed_data]
            self.map_pub.publish(msg)
            
        except Exception as e:
            self.get_logger().error(f"Failed to publish map: {e}")

    def run_cycle(self):
        try:
            self.get_logger().info("=== RUN CYCLE ===")

            # 0. Sanity check
            if not hasattr(self.sense, "scan_data") or self.sense.scan_data is None:
                self.get_logger().warn("No scan data yet")
                return

            # 1. Mapping
            rx, ry = self.sense.pos_x, self.sense.pos_y
            yaw = self.sense.yaw
            self.get_logger().info(f"Pose: x={rx:.2f}, y={ry:.2f}, yaw={yaw:.2f}")
            
            # --- Ray Tracing Logic ---
            angle = self.sense.scan_data.angle_min
            for r in self.sense.scan_data.ranges:
                if self.sense.scan_data.range_min < r < self.sense.scan_data.range_max:
                    hit_x = rx + r * math.cos(yaw + angle)
                    hit_y = ry + r * math.sin(yaw + angle)
                    self.mapper.update_map_with_ray(rx, ry, hit_x, hit_y)
                angle += self.sense.scan_data.angle_increment

            # 2. Planning
            v, w = self.plan.get_decision(self.sense)
            
            # FIXED: Changed sense_module to self.sense and added self.plan reference
            self.get_logger().info(
                f"[PLAN] F:{self.sense.dist_front:.2f} "
                f"L:{self.sense.dist_left:.2f} R:{self.sense.dist_right:.2f} "
            )
            self.get_logger().info(f"[PLAN OUTPUT] v={v:.2f}, w={w:.2f}")

            # 3. Acting
            self.act.execute(v, w)

        except Exception as e:
            self.get_logger().error(f"RUN_CYCLE CRASHED: {e}")
            # Ensure robot stops on crash
            self.act.execute(0.0, 0.0)


    def save_map(self):
        # Save the raw floating point matrix for future data analysis
        file_path = '/home/long/ros2_ws/map_data.npy'
        np.save(file_path, self.mapper.grid)
        
        # Also save a human-readable version for quick checks
        np.savetxt('/home/long/ros2_ws/map_output.txt', self.mapper.grid, fmt='%.2f')
        self.get_logger().info(f'Map data saved to {file_path}')


def main(args=None):
    rclpy.init(args=args)
    node = MapperBrain()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()



class MappingHelper:
    def __init__(self, width_m=20.0, height_m=20.0, resolution=0.1):
        self.res = resolution
        self.width_cells = int(width_m / resolution)
        self.height_cells = int(height_m / resolution)
        self.origin_x = -(width_m / 2.0)
        self.origin_y = -(height_m / 2.0)
        
        # Initialize with 0.0 (Uncertainty/Unknown)
        self.grid = np.zeros((self.width_cells, self.height_cells), dtype=float)

    def world_to_grid(self, x_world, y_world):
        i = int((x_world - self.origin_x) / self.res)
        j = int((y_world - self.origin_y) / self.res)
        if 0 <= i < self.width_cells and 0 <= j < self.height_cells:
            return i, j
        return None

    def update_map_with_ray(self, start_x, start_y, end_x, end_y):
        """Applies Bresenham's to mark free space and the obstacle"""
        start_indices = self.world_to_grid(start_x, start_y)
        end_indices = self.world_to_grid(end_x, end_y)
        
        if not start_indices or not end_indices:
            return

        x0, y0 = start_indices
        x1, y1 = end_indices

        # Bresenham's Line Algorithm to find cells between robot and obstacle
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        while True:
            if (x0, y0) == (x1, y1): 
                # We reached the hit point (Obstacle)
                self.grid[x0, y0] = max(-1.0, self.grid[x0, y0] - 0.2)
                break
            
            # This is a cell the beam passed through (Free Space)
            self.grid[x0, y0] = min(1.0, self.grid[x0, y0] + 0.1)
            
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy


if __name__ == '__main__':
    main()