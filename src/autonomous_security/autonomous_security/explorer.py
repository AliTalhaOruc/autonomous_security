#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.action import ActionClient

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray # Eklenen mesaj tipi
from nav2_msgs.action import NavigateToPose
import tf2_ros


class AgresifSahaExplorer(Node):

    def __init__(self):
        super().__init__('agresif_saha_explorer')

        # --- DURUM (STATE) ---
        self.state = "STARTUP_MOVE" 
        self.start_time = self.get_clock().now()

        self.map_data = None
        self.map_info = None
        self.blacklist = []
        self.current_goal = None
        self.goal_handle = None # Nav2 hedefini iptal edebilmek için eklendi
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        # --- FSM VE HIZ PARAMETRELERİ ---
        self.drone_detected = False
        self.last_drone_seen_time = 0.0
        self.min_cluster_size = 8     

        # --- ROS 2 BAĞLANTILARI ---
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # YENİ: Dronu (veya uzaktaki tabelayı) algılamak için abonelik
        self.create_subscription(
            Float64MultiArray, 
            '/drone_target_data', 
            self.drone_detection_callback, 
            10
        )
        
        # YENİ: Gimbal Taretinden gelecek kesin kilitlenme mesajı aboneliği
        self.create_subscription(
            Float64MultiArray, 
            '/system_state', 
            self.system_state_callback, 
            10
        )

        # Robotu anlık acil durdurabilmek için direkt hız yayıncısı
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(1.0, self.main_loop)
        self.get_logger().info("⚔️ Optimize Edilmiş ve Savunma Duyarlı Keşif Modülü Başlatıldı!")

    def drone_detection_callback(self, msg):
        """Drone veya uzaktan tabela algılandığında tetiklenir."""
        if len(msg.data) >= 4:
            confidence = msg.data[3]
            if confidence >= 0.65:
                self.last_drone_seen_time = time.time()
                if not self.drone_detected:
                    self.drone_detected = True
                    self.get_logger().info("⚠️ KADRAJA NESNE GİRDİ! KEŞİF YAVAŞLATIYOR/ASKIYA ALINIYOR...")
                    # Anlık olarak Nav2 hedefini iptal ederek robotun yavaşlamasını/sabit kalmasını sağlıyoruz
                    self.cancel_active_goal()

    def system_state_callback(self, msg):
        """Taret kesin kilitlenme sağladığında tetiklenir."""
        if len(msg.data) > 0 and msg.data[0] == 1.0:
            if self.state != "TARGET_ENGAGED":
                self.state = "TARGET_ENGAGED"
                self.get_logger().error("🛑🛑 HEDEF KİLİTLENDİ! OTONOM SÜRÜŞ TAMAMEN DURDURULDU! KALMAN AKTİF 🛑🛑")
                self.cancel_active_goal()
                self.stop_robot()

    def map_callback(self, msg):
        self.map_data = np.array(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width)
        )
        self.map_info = msg.info

    def main_loop(self):
        if self.map_data is None or self.map_info is None:
            return

        # Eğer hedef kilitlendiyse keşif döngüsünü tamamen kilitle, robot kıpırdamasın
        if self.state == "TARGET_ENGAGED":
            self.stop_robot()
            return

        # Drone kadrajdan çıkarsa 1.5 saniye sonra tekrar normal otonom sürüşe dön izni ver
        if self.drone_detected and (time.time() - self.last_drone_seen_time > 1.5):
            self.drone_detected = False
            self.get_logger().info("✅ Kadraj temizlendi, otonom keşif hızına geri dönülüyor.")
            if self.state == "NAVIGATING":
                self.state = "IDLE"

        if self.state == "STARTUP_MOVE":
            self.startup_logic()
        elif self.state == "IDLE":
            # Eğer drone/tabela görülüyorsa yeni frontier hedefi gönderilmesini engelliyoruz (Robot yavaşlar veya durur)
            if self.drone_detected:
                self.stop_robot()
                return
            self.explore()

    def startup_logic(self):
        self.stop_robot()
        self.state = "IDLE"
        self.get_logger().info("🚀 Başlangıç atılımı tamamlandı, tarama başlıyor...")

    def explore(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=1.5))
            self.robot_x = t.transform.translation.x
            self.robot_y = t.transform.translation.y
            qx = t.transform.rotation.x
            qy = t.transform.rotation.y
            qz = t.transform.rotation.z
            qw = t.transform.rotation.w

            self.robot_yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy * qy + qz * qz)
            )
        except Exception as e:
            self.get_logger().warn(f"TF dönüşüm bekleniyor... ({e})")
            return

        clusters = self.find_frontier_clusters_fast()

        if not clusters:
            self.get_logger().info("🏁 Keşfedilecek alan kalmadı! Görev tamamlandı.")
            self.stop_robot()
            self.state = "FINISHED"
            return

        target = self.select_best_cluster(clusters)
        if target:
            self.send_goal(target[0], target[1])
        else:
            self.get_logger().warn("Gidilebilir uygun frontier bulunamadı, bekleniyor...")

    def find_frontier_clusters_fast(self):
        free_mask = (self.map_data == 0)
        unknown_mask = (self.map_data == -1)

        has_unknown_neighbor = np.zeros_like(free_mask, dtype=bool)
        has_unknown_neighbor[1:, :] |= unknown_mask[:-1, :]  
        has_unknown_neighbor[:-1, :] |= unknown_mask[1:, :]  
        has_unknown_neighbor[:, 1:] |= unknown_mask[:, :-1]  
        has_unknown_neighbor[:, :-1] |= unknown_mask[:, 1:]  

        frontier_mask = free_mask & has_unknown_neighbor
        frontier_mask[0, :] = frontier_mask[-1, :] = False
        frontier_mask[:, 0] = frontier_mask[:, -1] = False

        y_indices, x_indices = np.where(frontier_mask)
        frontier_coords = set(zip(y_indices, x_indices))

        visited = set()
        clusters = []

        for start_node in frontier_coords:
            if start_node in visited:
                continue

            cluster = []
            queue = deque([start_node])
            visited.add(start_node)

            while queue:
                cy, cx = queue.popleft()
                cluster.append((cy, cx))
                for ny in range(cy - 1, cy + 2):
                    for nx in range(cx - 1, cx + 2):
                        neighbor = (ny, nx)
                        if neighbor in frontier_coords and neighbor not in visited:
                            visited.add(neighbor)
                            queue.append(neighbor)

            if len(cluster) >= self.min_cluster_size:
                clusters.append(cluster)
        return clusters

    def select_best_cluster(self, clusters):
        if not clusters or self.map_info is None:
            return None

        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        resolution = self.map_info.resolution
        height, width = self.map_data.shape

        rx, ry = self.robot_x, self.robot_y
        best_target = None
        max_score = -999999.0
        margin_pixels = max(1, int(0.8 / resolution))

        for cluster in clusters:
            avg_y = sum(p[0] for p in cluster) / len(cluster)
            avg_x = sum(p[1] for p in cluster) / len(cluster)

            wx = origin_x + (avg_x + 0.5) * resolution
            wy = origin_y + (avg_y + 0.5) * resolution

            in_blacklist = False
            for bx, by in self.blacklist:
                if math.hypot(wx - bx, wy - by) < 1.0:
                    in_blacklist = True
                    break
            if in_blacklist:
                continue

            dist = math.hypot(wx - rx, wy - ry)
            target_angle = math.atan2(wy - ry, wx - rx)
            angle_diff = abs(target_angle - self.robot_yaw)

            while angle_diff > math.pi:
                angle_diff -= 2.0 * math.pi
            angle_diff = abs(angle_diff)

            if dist < 1.2:
                continue

            my, mx = int(avg_y), int(avg_x)
            near_wall = False
            for dy in range(-margin_pixels, margin_pixels + 1):
                for dx in range(-margin_pixels, margin_pixels + 1):
                    ny, nx = my + dy, mx + dx
                    if 0 <= nx < width and 0 <= ny < height:
                        if self.map_data[ny, nx] > 50:  
                            near_wall = True
                            break
                if near_wall:
                    break

            if near_wall:
                continue

            heading_penalty = angle_diff * 8.0
            score = (len(cluster) * 2.0 - dist * 1.5 - heading_penalty)
            if score > max_score:
                max_score = score
                best_target = (wx, wy)
        return best_target

    def send_goal(self, x, y):
        if self.state != "IDLE":
            return

        self.get_logger().info(f"🎯 Yeni Hedef Gönderiliyor: X={x:.2f}, Y={y:.2f}")
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y

        dx = x - self.robot_x
        dy = y - self.robot_y
        yaw = math.atan2(dy, dx)

        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.current_goal = (x, y)
        self.state = "NAVIGATING"

        self.nav_client.wait_for_server()
        send_goal_future = self.nav_client.send_goal_async(goal)
        send_goal_future.add_done_callback(self.goal_response)

    def goal_response(self, future):
        self.goal_handle = future.result()  # İptal edebilmek için handle'ı kaydettik
        if not self.goal_handle.accepted:
            self.get_logger().warn("Hedef Nav2 tarafından reddedildi! Kara listeye ekleniyor...")
            if self.current_goal:
                self.blacklist.append(self.current_goal)
            self.state = "IDLE"
            return

        self.goal_handle.get_result_async().add_done_callback(self.goal_result)

    def goal_result(self, future):
        status = future.result().status
        if status != 4:  # Status 4 = SUCCEEDED
            self.get_logger().warn(f"Hedefe ulaşılamadı (Status: {status}). Kara listeye alındı.")
            if self.current_goal:
                self.blacklist.append(self.current_goal)
        else:
            self.get_logger().info("✅ Hedefe başarıyla ulaşıldı!")

        # Eğer hedef vurulma modundaysak durumun tekrar IDLE'a kaymasını engelliyoruz
        if self.state != "TARGET_ENGAGED":
            self.state = "IDLE"

    def cancel_active_goal(self):
        """Aktif Nav2 hedefini güvenle iptal eden fonksiyon."""
        if self.goal_handle is not None:
            self.get_logger().info("Nav2 aktif hedefi iptal ediliyor...")
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if self.state != "TARGET_ENGAGED":
            self.state = "IDLE"

    def stop_robot(self):
        """Robotun tekerleklerine anlık 0 hız basarak zınk diye durdurur."""
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = AgresifSahaExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
