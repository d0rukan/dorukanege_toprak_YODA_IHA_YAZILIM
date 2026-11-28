import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
import sys

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus


class PrecisionLandingNode(Node):
    def __init__(self):
        super().__init__('precision_landing_node')
        self.bridge = CvBridge()

        # Kamera Kalibrasyon
        self.camera_matrix = np.array([
            [410.93925, 0.0,       640.0],
            [0.0,       410.93926, 360.0],
            [0.0,       0.0,       1.0]
        ], dtype=np.float32)
        self.dist_coeffs = np.zeros((5, 1), dtype=np.float32)

        # ArUco Tanımlama (0.5m x 0.5m marker için yarıçap 0.25m)
        half = 0.5
        self.obj_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float32)

        self.dictionaries = [
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50),
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50),
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL),
        ]

        self.parameters = cv2.aruco.DetectorParameters()
        self.parameters.minMarkerPerimeterRate = 0.002
        self.parameters.adaptiveThreshWinSizeMin = 3
        self.parameters.adaptiveThreshWinSizeMax = 23
        self.parameters.adaptiveThreshWinSizeStep = 4
        self.parameters.adaptiveThreshConstant = 3
        self.parameters.polygonalApproxAccuracyRate = 0.05
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detectors = [cv2.aruco.ArucoDetector(d, self.parameters) for d in self.dictionaries]

        # --- YAVAŞLATILMIŞ KONTROL AYARLARI ---
        self.P_gain = 0.4          # Daha yumuşak tepki
        self.max_speed = 0.6       # Ani hareketleri engeller
        self.descend_speed = 0.25  # Alçalma hızı
        self.land_alt = 1.3

        # Görev Durumları
        self.offboard_start_time = None
        self.alignment_duration = 5.0
        self.is_landing_initiated = False
        self.is_armed = False

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.offboard_mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.trajectory_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)

        self.status_sub = self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v5', self.status_cb, qos)
        self.image_sub = self.create_subscription(Image, '/camera/image_0', self.image_cb, qos_profile_sensor_data)

        self.nav_state = None
        self.marker_found = False
        self.error_x, self.error_y, self.error_z = 0.0, 0.0, 0.0

        self.timer = self.create_timer(0.05, self.run_loop)
        self.get_logger().info("Yavaşlatılmış Hassas İniş Modu Aktif.")

    def status_cb(self, msg):
        self.nav_state = msg.nav_state
        self.is_armed = (msg.arming_state == 2)
        if self.is_landing_initiated and not self.is_armed:
            self.get_logger().info("MOTORLAR DURDU. GÖREV TAMAMLANDI.")
            if rclpy.ok():
                rclpy.shutdown()
            sys.exit(0)

    def image_cb(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            corners, ids = None, None

            for det in self.detectors:
                c, i, _ = det.detectMarkers(frame)
                if i is not None and len(i) > 0:
                    corners, ids = c, i
                    break

            if ids is not None and len(ids) > 0 and len(corners) > 0:
                marker_corners = np.asarray(corners[0], dtype=np.float32).reshape((4, 2))
                success, _, tvec = cv2.solvePnP(
                    self.obj_points, marker_corners, self.camera_matrix, self.dist_coeffs
                )
                if success:
                    self.marker_found = True
                    self.error_x, self.error_y, self.error_z = tvec.flatten()

                    # Ekran Debug
                    cv2.rectangle(frame, (10, 10), (280, 120), (0, 0, 0), -1)
                    cv2.putText(frame, f"X Err: {self.error_x:+.2f}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    cv2.putText(frame, f"Y Err: {self.error_y:+.2f}", (20, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    cv2.putText(frame, f"Alt: {self.error_z:.2f}", (20, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                    cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                else:
                    self.marker_found = False
            else:
                self.marker_found = False

            cv2.imshow("Smooth Mission Monitor", frame)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"Görüntü hatası: {e}")

    def run_loop(self):
        if self.is_landing_initiated:
            return

        # PX4 Offboard modundan düşmemek için kalp atışı ve hız setpoint'i sürekli yayınlanır
        offboard_msg = OffboardControlMode()
        offboard_msg.position, offboard_msg.velocity = False, True
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_mode_pub.publish(offboard_msg)

        if self.marker_found:
            if self.nav_state not in [14, 17]:
                self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.publish_velocity(0.0, 0.0, 0.0)
                return

            if self.offboard_start_time is None:
                self.offboard_start_time = time.time()

            elapsed = time.time() - self.offboard_start_time

            if elapsed < self.alignment_duration:
                # Hizalanma sırasında 0 hız
                self.publish_velocity(0.0, 0.0, 0.0)
            else:
                # P kontrolü ile yavaşlatılmış hızlar
                vx = -self.error_y * self.P_gain
                vy = self.error_x * self.P_gain
                self.publish_velocity(vx, vy, self.descend_speed)
        else:
            self.offboard_start_time = None
            self.publish_velocity(0.0, 0.0, 0.0)

    def publish_velocity(self, vx, vy, vz):
        msg = TrajectorySetpoint()
        msg.position, msg.yaw = [float('nan')] * 3, 0.0

        vx_final = float(np.clip(vx, -self.max_speed, self.max_speed))
        vy_final = float(np.clip(vy, -self.max_speed, self.max_speed))

        if self.marker_found and not self.is_landing_initiated:
            print(f"OFFSET[X:{self.error_x:+.2f} Y:{self.error_y:+.2f}] -> HIZ[Vx:{vx_final:+.2f} Vy:{vy_final:+.2f} Vz:{vz:+.1f}]")

        msg.velocity = [vx_final, vy_final, float(vz)]
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_pub.publish(msg)

        if self.marker_found and self.error_z < self.land_alt:
            self.get_logger().info("İniş Kriteri Sağlandı. İniş yapılıyor...")
            self.is_landing_initiated = True
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def send_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.command, msg.param1, msg.param2 = command, p1, p2
        msg.target_system, msg.target_component = 1, 1
        msg.source_system, msg.source_component = 1, 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.command_pub.publish(msg)


def main():
    rclpy.init()
    node = PrecisionLandingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
