import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import math

# Mesaj Tiplerini Sürüme Göre Import Etme
try:
    from px4_msgs.msg import VehicleLocalPositionV1 as VehicleLocalPosition
except ImportError:
    from px4_msgs.msg import VehicleLocalPosition

try:
    from px4_msgs.msg import VehicleStatusV5 as VehicleStatus
except ImportError:
    try:
        from px4_msgs.msg import VehicleStatusV1 as VehicleStatus
    except ImportError:
        from px4_msgs.msg import VehicleStatus

from px4_msgs.msg import VehicleGlobalPosition, VehicleAttitude


class TelemetryNode(Node):
    def __init__(self):
        super().__init__('telemetry_node')

        # PX4 uXRCE-DDS için gereken standart Best Effort QoS
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # --- SUBSCRIBES ---

        # Local Position: /fmu/out/vehicle_local_position_v1
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.local_pos_callback,
            qos)

        # Global Position (GPS): /fmu/out/vehicle_global_position
        self.global_pos_sub = self.create_subscription(
            VehicleGlobalPosition,
            '/fmu/out/vehicle_global_position',
            self.global_pos_callback,
            qos)

        # Attitude (Yönelim): /fmu/out/vehicle_attitude
        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.attitude_callback,
            qos)

        # Status (Mod ve Arm): /fmu/out/vehicle_status_v5
        self.status_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v5',
            self.status_callback,
            qos)

        self.timer = self.create_timer(0.5, self.display_telemetry)

        # Değişkenlere başlangıç değeri verip tanımsız değişken hatasını önlüyoruz
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.vx, self.vy, self.vz = 0.0, 0.0, 0.0
        self.lat, self.lon, self.alt = 0.0, 0.0, 0.0
        self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
        self.nav_state = "Bilinmiyor"
        self.arm_state = "Bilinmiyor"

    def local_pos_callback(self, msg):
        self.x, self.y, self.z = msg.x, msg.y, msg.z
        self.vx, self.vy, self.vz = msg.vx, msg.vy, msg.vz

    def global_pos_callback(self, msg):
        self.lat, self.lon, self.alt = msg.lat, msg.lon, msg.alt

    def attitude_callback(self, msg):
        # Quaternion -> Euler (Derece)
        q = msg.q
        self.roll, self.pitch, self.yaw = self.euler_from_quaternion(q)

    def status_callback(self, msg):
        # Arm Durumu: 1=Disarmed, 2=Armed
        self.arm_state = "ARMED" if msg.arming_state == 2 else "DISARMED"

        # Navigasyon Modları Eşlemesi
        mode_dict = {0: "Manual", 1: "Altitude", 2: "Position", 3: "Mission",
                     4: "Hold", 14: "Offboard", 17: "Takeoff", 18: "Land"}
        self.nav_state = mode_dict.get(msg.nav_state, f"Mod:{msg.nav_state}")

    def euler_from_quaternion(self, q):
        w, x, y, z = q[0], q[1], q[2], q[3]
        # Roll
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))
        # Pitch
        sinp = 2 * (w * y - z * x)
        pitch = math.degrees(math.asin(sinp)) if abs(sinp) <= 1 else math.copysign(90.0, sinp)
        # Yaw
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
        return roll, pitch, yaw

    def display_telemetry(self):
        # Terminali temizle ve verileri yazdır
        print("\033[H\033[J", end="")
        print("========================================")
        print(f"   DRONE DURUMU: {self.arm_state} | MOD: {self.nav_state}")
        print("========================================")
        print(f" LOCAL POS (m)  | X: {self.x:>6.2f} Y: {self.y:>6.2f} Z: {self.z:>6.2f}")
        print(f" LOCAL VEL (m/s)| VX: {self.vx:>5.2f} VY: {self.vy:>5.2f} VZ: {self.vz:>5.2f}")
        print(f" GLOBAL (GPS)   | LAT: {self.lat:.6f} LON: {self.lon:.6f} ALT: {self.alt:.2f}")
        print(f" ATTITUDE (deg) | R: {self.roll:>5.1f} P: {self.pitch:>5.1f} Y: {self.yaw:>5.1f}")
        print("========================================")


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
