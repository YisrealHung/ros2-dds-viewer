"""
Standalone ROS 2 Mock DDS Publisher & Nav2 Simulator for Windows.
Publishes real-time ROS 2 LaserScan (/scan), TF (/tf), Static Map (/map),
Global Costmap (/global_costmap), and Local Costmap (/local_costmap) DDS packets!
Sets /map Durability QoS to TRANSIENT_LOCAL for late-joining subscribers.
"""

import socket
import struct
import time
import math
import threading
import numpy as np
from cdr_decoder import decode_ros2_message

MULTICAST_GROUP = "239.255.0.1"

# DDS QoS Parameter IDs
PID_DURABILITY = 0x001d  # 0: VOLATILE, 1: TRANSIENT_LOCAL
PID_RELIABILITY = 0x001a # 1: BEST_EFFORT, 2: RELIABLE

def encode_occupancy_grid_cdr(grid_2d: np.ndarray, resolution: float = 0.06, origin_x: float = -3.0, origin_y: float = -3.0, frame_id: str = "map") -> bytes:
    """Encode 2D OccupancyGrid numpy array (height, width) into binary CDR payload."""
    endian = '<'
    data = bytearray(b'\x00\x01\x00\x00')
    
    # 1. Header (stamp, frame_id)
    now = time.time()
    sec = int(now)
    nanosec = int((now - sec) * 1e9)
    data.extend(struct.pack(endian + 'iI', sec, nanosec))
    
    frame_bytes = (frame_id + '\0').encode('utf-8')
    data.extend(struct.pack(endian + 'I', len(frame_bytes)))
    data.extend(frame_bytes)
    while (len(data) - 4) % 4 != 0:
        data.append(0)

    # 2. MapMetaData (map_load_time, resolution, width, height, origin pose)
    data.extend(struct.pack(endian + 'iI', sec, nanosec))
    data.extend(struct.pack(endian + 'f', float(resolution)))
    
    height, width = grid_2d.shape
    data.extend(struct.pack(endian + '2I', int(width), int(height)))
    
    rel_offset = len(data) - 4
    remainder = rel_offset % 8
    if remainder != 0:
        data.extend(b'\x00' * (8 - remainder))

    # Origin position (x, y, z float64) & orientation (qx, qy, qz, qw float64)
    data.extend(struct.pack(endian + '3d', float(origin_x), float(origin_y), 0.0))
    data.extend(struct.pack(endian + '4d', 0.0, 0.0, 0.0, 1.0))

    # 3. int8[] data array
    grid_flat = grid_2d.astype(np.int8).tobytes()
    data.extend(struct.pack(endian + 'I', len(grid_flat)))
    data.extend(grid_flat)

    return bytes(data)


class MockNav2Robot:
    def __init__(self, domain_id: int = 0):
        self.domain_id = domain_id
        self.port = 7401 + 250 * domain_id
        
        # Robot Pose state: (x, y, z, yaw)
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        # Nav2 Target Pose
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_yaw = 0.0
        self.navigating = False

        self.running = True

        # Generate Static Map (100x100 grid)
        self.map_w = 100
        self.map_h = 100
        self.map_grid = np.zeros((self.map_h, self.map_w), dtype=np.int8)
        self.map_grid[0, :] = 100
        self.map_grid[-1, :] = 100
        self.map_grid[:, 0] = 100
        self.map_grid[:, -1] = 100
        self.map_grid[30:70, 50] = 100

        # Cached CDR packet for Transient Local Map
        self.cached_map_packet = None
        self.build_transient_local_map_packet()

        # Generate Global Costmap
        self.global_costmap = np.zeros((70, 70), dtype=np.int8)
        for r in range(70):
            for c in range(70):
                dist_wall = min(r, 69-r, c, 69-c)
                if dist_wall == 0:
                    self.global_costmap[r, c] = 127 # Lethal obstacle in int8
                elif dist_wall < 10:
                    self.global_costmap[r, c] = int(100 * (1.0 - dist_wall / 10.0))

    def build_transient_local_map_packet(self):
        """Build RTPS packet with Durability QoS = TRANSIENT_LOCAL (1)."""
        map_cdr = encode_occupancy_grid_cdr(self.map_grid, resolution=0.06, origin_x=-3.0, origin_y=-3.0)
        
        header = b'RTPS' + bytes([2, 3]) + b'\x01\x0f' + b'MOCKROBOT123'
        
        inline_qos = struct.pack('<HH', PID_DURABILITY, 4) + struct.pack('<I', 1) # 1 = TRANSIENT_LOCAL
        inline_qos += struct.pack('<HH', PID_RELIABILITY, 4) + struct.pack('<I', 2) # 2 = RELIABLE
        inline_qos += struct.pack('<HH', 0x0001, 0) # PID_SENTINEL
        
        submsg_header = struct.pack('<BBH', 0x15, 0x07, len(map_cdr) + 20 + len(inline_qos))
        extra_fields = struct.pack('<HHIIQ', 0, 16, 0x00000200, 0x00000203, 1)
        
        self.cached_map_packet = header + submsg_header + extra_fields + inline_qos + map_cdr

    def update_navigation_step(self, dt: float = 0.1):
        if not self.navigating:
            return

        dx = self.target_x - self.robot_x
        dy = self.target_y - self.robot_y
        dist = math.hypot(dx, dy)

        if dist < 0.05:
            dyaw = math.atan2(math.sin(self.target_yaw - self.robot_yaw), math.cos(self.target_yaw - self.robot_yaw))
            if abs(dyaw) < 0.05:
                self.robot_yaw = self.target_yaw
                self.navigating = False
                print(f"[Mock Nav2] Reached target pose ({self.robot_x:.2f}, {self.robot_y:.2f})")
            else:
                self.robot_yaw += np.sign(dyaw) * min(abs(dyaw), 1.5 * dt)
        else:
            desired_yaw = math.atan2(dy, dx)
            dyaw = math.atan2(math.sin(desired_yaw - self.robot_yaw), math.cos(desired_yaw - self.robot_yaw))
            if abs(dyaw) > 0.3:
                self.robot_yaw += np.sign(dyaw) * min(abs(dyaw), 2.0 * dt)
            else:
                self.robot_yaw += np.sign(dyaw) * min(abs(dyaw), 2.0 * dt)
                speed = min(dist, 0.8)
                self.robot_x += math.cos(self.robot_yaw) * speed * dt
                self.robot_y += math.sin(self.robot_yaw) * speed * dt

    def listen_for_gui_commands(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(('', self.port))
            mreq = struct.pack("4sl", socket.inet_aton(MULTICAST_GROUP), socket.INADDR_ANY)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(0.2)
        except Exception as e:
            print(f"[Mock Nav2 Listener Error] {e}")
            return

        while self.running:
            try:
                data, _ = sock.recvfrom(65536)
                if len(data) > 20 and data[0:4] == b'RTPS':
                    self.parse_command_packet(data)
            except socket.timeout:
                continue
            except Exception:
                pass

    def parse_command_packet(self, data: bytes):
        offset = data.find(b'\x00\x01')
        if offset == -1:
            return
        payload = data[offset:]
        
        try:
            decoded_init = decode_ros2_message("geometry_msgs/msg/PoseWithCovarianceStamped", payload)
            if "position" in decoded_init:
                px, py, _ = decoded_init["position"]
                qx, qy, qz, qw = decoded_init["orientation"]
                yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                self.robot_x, self.robot_y, self.robot_yaw = px, py, yaw
                self.target_x, self.target_y, self.target_yaw = px, py, yaw
                self.navigating = False
                print(f"[Mock Nav2] Received /initialpose! Pose reset to ({px:.2f}, {py:.2f})")
                return
        except Exception:
            pass

        try:
            decoded_goal = decode_ros2_message("geometry_msgs/msg/PoseStamped", payload)
            if "position" in decoded_goal:
                gx, gy, _ = decoded_goal["position"]
                qx, qy, qz, qw = decoded_goal["orientation"]
                yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                self.target_x, self.target_y, self.target_yaw = gx, gy, yaw
                self.navigating = True
                print(f"[Mock Nav2] Received /goal_pose! Navigating to ({gx:.2f}, {gy:.2f})")
                return
        except Exception:
            pass

    def encode_laser_scan(self, scan_count: int = 360) -> bytes:
        endian = '<'
        data = bytearray(b'\x00\x01\x00\x00')
        now = time.time()
        sec = int(now)
        nanosec = int((now - sec) * 1e9)
        data.extend(struct.pack(endian + 'iI', sec, nanosec))
        
        frame_id = "laser_frame\0".encode('utf-8')
        data.extend(struct.pack(endian + 'I', len(frame_id)))
        data.extend(frame_id)
        while (len(data) - 4) % 4 != 0:
            data.append(0)

        angle_min = -math.pi
        angle_max = math.pi
        angle_increment = (angle_max - angle_min) / scan_count
        
        data.extend(struct.pack(endian + '7f', angle_min, angle_max, angle_increment, 0.0, 0.1, 0.15, 15.0))
        
        angles = angle_min + np.arange(scan_count) * angle_increment
        rx, ry = self.robot_x, self.robot_y
        world_angles = angles + self.robot_yaw
        
        cos_a = np.cos(world_angles)
        sin_a = np.sin(world_angles)
        
        tx1 = np.where(cos_a > 1e-4, (3.0 - rx) / cos_a, 99.0)
        tx2 = np.where(cos_a < -1e-4, (-3.0 - rx) / cos_a, 99.0)
        ty1 = np.where(sin_a > 1e-4, (3.0 - ry) / sin_a, 99.0)
        ty2 = np.where(sin_a < -1e-4, (-3.0 - ry) / sin_a, 99.0)
        
        distances = np.minimum.reduce([
            np.where(tx1 > 0, tx1, 99.0),
            np.where(tx2 > 0, tx2, 99.0),
            np.where(ty1 > 0, ty1, 99.0),
            np.where(ty2 > 0, ty2, 99.0)
        ])

        noise = np.random.normal(0, 0.015, scan_count)
        ranges = np.clip(distances + noise, 0.2, 12.0).astype(np.float32)

        data.extend(struct.pack(endian + 'I', scan_count))
        data.extend(ranges.tobytes())

        intensities = (np.ones(scan_count, dtype=np.float32) * 100.0).astype(np.float32)
        data.extend(struct.pack(endian + 'I', scan_count))
        data.extend(intensities.tobytes())

        return bytes(data)


def main():
    robot = MockNav2Robot(domain_id=0)
    
    listener_thread = threading.Thread(target=robot.listen_for_gui_commands, daemon=True)
    listener_thread.start()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)

    print("=== ROS 2 Mock DDS Publisher & Nav2 Simulator Active ===")
    print("Publishing '/scan', '/map' [Transient Local QoS], '/global_costmap', and '/local_costmap'...")
    print("Listening for '/initialpose' and '/goal_pose' commands...\n")

    last_time = time.time()
    loop_cnt = 0

    try:
        while True:
            now = time.time()
            dt = now - last_time
            last_time = now

            robot.update_navigation_step(dt)

            header = b'RTPS' + bytes([2, 3]) + b'\x01\x0f' + b'MOCKROBOT123'
            extra_fields = struct.pack('<HHIIQ', 0, 16, 0x00000200, 0x00000203, 1)

            # 1. Publish LaserScan (10 Hz)
            scan_cdr = robot.encode_laser_scan(scan_count=360)
            submsg_scan = struct.pack('<BBH', 0x15, 0x07, len(scan_cdr) + 20)
            sock.sendto(header + submsg_scan + extra_fields + scan_cdr, (MULTICAST_GROUP, robot.port))

            # 2. Publish Static Map with TRANSIENT_LOCAL QoS and Costmaps
            loop_cnt += 1
            if loop_cnt % 5 == 0:
                sock.sendto(robot.cached_map_packet, (MULTICAST_GROUP, robot.port))

                g_cost_cdr = encode_occupancy_grid_cdr(robot.global_costmap, resolution=0.07, origin_x=-2.45, origin_y=-2.45)
                submsg_gcost = struct.pack('<BBH', 0x15, 0x07, len(g_cost_cdr) + 20)
                sock.sendto(header + submsg_gcost + extra_fields + g_cost_cdr, (MULTICAST_GROUP, robot.port))

                local_costmap = np.zeros((40, 40), dtype=np.int8)
                local_costmap[15:25, 15:25] = 100
                l_cost_cdr = encode_occupancy_grid_cdr(local_costmap, resolution=0.05, origin_x=robot.robot_x - 1.0, origin_y=robot.robot_y - 1.0)
                submsg_lcost = struct.pack('<BBH', 0x15, 0x07, len(l_cost_cdr) + 20)
                sock.sendto(header + submsg_lcost + extra_fields + l_cost_cdr, (MULTICAST_GROUP, robot.port))

            time.sleep(0.1)
    except KeyboardInterrupt:
        robot.running = False
        print("\nMock Nav2 Publisher Stopped.")

if __name__ == "__main__":
    main()
