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
from nav2_msgs.action import ComputePathToPose
from visualization_msgs.msg import MarkerArray, Marker
import tf2_ros


class AgresifSahaExplorer(Node):

    def __init__(self):
        super().__init__('agresif_saha_explorer')

        # --- DURUM (STATE) ---
        self.state = "STARTUP_MOVE" 
        self.start_time = self.get_clock().now()

        self.map_data = None
        self.map_info = None
        self.costmap_data = None
        self.costmap_info = None
        self.blacklist = []
        self.current_goal = None
        self.goal_handle = None # Nav2 hedefini iptal edebilmek için eklendi
        self.nav_anchor_pose = None
        self.nav_anchor_time = 0.0
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.engaged = False
        self.investigation_queue = deque()
        self.footprint_radii = {}
        self.threat_centers = {}
        self.target_classes = {}
        self.target_last_seen = {}
        self.investigated_ids = set()
        self.investigated_positions = []
        self.active_investigation = None
        self.active_goal_seq = 0
        self.goal_kind = None
        self.nav_goal_pending = False
        self.goal_cancel_requested = set()
        self.deferred_counts = {}
        self.deferred_targets = {}
        self.investigation_started_at = None
        self.clearance_radius = 0.45
        self.path_check_in_progress = False
        self.path_check_token = 0
        self.path_candidates = []
        self.path_check_target = None
        self.declare_parameter('ignored_classes', [])
        self.declare_parameter('investigation_standoff_margin', 2.0)
        self.ignored_classes = set(self.get_parameter('ignored_classes').value)
        self.standoff_margin = float(self.get_parameter('investigation_standoff_margin').value)

        # --- FSM VE HIZ PARAMETRELERİ ---
        self.drone_detected = False
        self.last_drone_seen_time = 0.0
        self.min_cluster_size = 8     

        # --- ROS 2 BAĞLANTILARI ---
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.costmap_callback, 10)
        self.create_subscription(MarkerArray, '/detected_threats', self.threats_callback, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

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
            if not self.engaged:
                self.engaged = True
                self.state = "TARGET_ENGAGED"
                self.get_logger().error("🛑🛑 HEDEF KİLİTLENDİ! OTONOM SÜRÜŞ TAMAMEN DURDURULDU! KALMAN AKTİF 🛑🛑")
                self.cancel_active_goal()
                self.stop_robot()

    def costmap_callback(self, msg):
        self.costmap_data = np.array(msg.data, dtype=np.int16).reshape((msg.info.height, msg.info.width))
        self.costmap_info = msg.info

    def _is_same_target(self, x1, y1, r1, x2, y2, r2):
        dedup_dist = max(3.2, r1 + r2 + 1.2)
        return math.hypot(x1 - x2, y1 - y2) < dedup_dist

    def _get_standoff_radius(self, target_id, class_name=''):
        footprint_radius = self.footprint_radii.get(target_id, 0.0)
        if class_name in ('house', 'fire_station'):
            return max(4.0, footprint_radius + 2.5)
        return max(2.8, footprint_radius + self.standoff_margin)

    def threats_callback(self, msg):
        if self.engaged:
            return
        newly_added = False
        ignored_ids = set()
        classes_by_id = {}
        # 1. Geçiş: Önce etiketleri ve footprint boyutlarını güncelle
        for marker in msg.markers:
            if marker.ns == 'threat_labels' and marker.action == Marker.ADD:
                label_class = marker.text.lstrip('[').split('_')[0].lower()
                classes_by_id[marker.id - 1000] = label_class
                if label_class in self.ignored_classes:
                    ignored_ids.add(marker.id - 1000)
            elif marker.ns == 'threat_footprints':
                target_id = marker.id - 2000
                if marker.action == Marker.DELETE:
                    self.footprint_radii.pop(target_id, None)
                else:
                    self.footprint_radii[target_id] = max(marker.scale.x, marker.scale.y) / 2.0
        self.target_classes.update(classes_by_id)

        # 2. Geçiş: Nesne merkezlerini dinamik yarıçapla tekilleştirerek kuyruğa al
        for marker in msg.markers:
            if marker.ns != 'threat_cylinders':
                continue
            target_id = marker.id
            if marker.action == Marker.DELETE:
                self.investigation_queue = deque(t for t in self.investigation_queue if t['id'] != target_id)
                self.threat_centers.pop(target_id, None)
                continue
            if marker.action != Marker.ADD or target_id in ignored_ids:
                continue

            item = {'id': target_id, 'x': marker.pose.position.x, 'y': marker.pose.position.y}
            if target_id in classes_by_id:
                item['class'] = classes_by_id[target_id]
            elif target_id in self.target_classes:
                item['class'] = self.target_classes[target_id]

            self.target_last_seen[target_id] = time.time()
            self.threat_centers[target_id] = (item['x'], item['y'])
            new_r = self.footprint_radii.get(target_id, 0.0)

            if target_id in self.deferred_targets:
                self.deferred_targets[target_id]['item'].update(item)
                continue
            existing = next((t for t in self.investigation_queue if t['id'] == target_id), None)
            if existing:
                existing.update(item)
                continue
            if self.active_investigation and self.active_investigation['id'] == target_id:
                self.active_investigation.update(item)
                continue
            if target_id in self.investigated_ids:
                continue

            # Daha önce incelenmiş nesnelerle dinamik mesafe kontrolü (Tank açısı değişse bile tekrar gitmez)
            if any(
                self._is_same_target(item['x'], item['y'], new_r, p[0], p[1], p[2] if len(p) > 2 else 0.0)
                for p in self.investigated_positions
            ):
                continue
            if self.active_investigation:
                act_r = self.footprint_radii.get(self.active_investigation['id'], 0.0)
                if self._is_same_target(item['x'], item['y'], new_r, self.active_investigation['x'], self.active_investigation['y'], act_r):
                    continue
            dup_in_queue = next(
                (t for t in self.investigation_queue if self._is_same_target(
                    item['x'], item['y'], new_r, t['x'], t['y'], self.footprint_radii.get(t['id'], 0.0)
                )),
                None
            )
            if dup_in_queue:
                dup_in_queue.update(item)
                continue

            self.investigation_queue.append(item)
            newly_added = True

        # Akıcı hedef geçişi: Başka nesneye gidiyorsak veya keşif hedefine <3.5m kaldıysa iptal etme!
        if newly_added and self.state == 'NAVIGATING':
            if self.goal_kind == 'INVESTIGATE':
                return
            if self.goal_kind == 'EXPLORE' and self.current_goal and self.refresh_robot_pose():
                rem_dist = math.hypot(self.current_goal[0] - self.robot_x, self.current_goal[1] - self.robot_y)
                if rem_dist < 3.5:
                    return
            self.cancel_active_goal()
            if not self.drone_detected:
                self.state = 'INVESTIGATING'
        elif newly_added and self.state in ('IDLE', 'FINISHED') and not self.drone_detected:
            self.state = 'INVESTIGATING'

    def _mark_passby_inspections(self):
        """Robot yoldan geçerken zaten yeterince yaklaştığı nesneleri durmadan incelendi sayar."""
        if not self.investigation_queue or not self.refresh_robot_pose():
            return
        now = time.time()
        remaining = deque()
        for item in self.investigation_queue:
            class_name = item.get('class', self.target_classes.get(item['id'], ''))
            radius = self._get_standoff_radius(item['id'], class_name)
            dist = math.hypot(self.robot_x - item['x'], self.robot_y - item['y'])
            if dist <= radius + 1.5 and (now - self.target_last_seen.get(item['id'], 0.0)) <= 5.0:
                self.get_logger().info(f"👁️ Geçerken incelendi: Target {item['id']} ({dist:.1f}m)")
                self.investigated_ids.add(item['id'])
                self.investigated_positions.append(
                    (item['x'], item['y'], self.footprint_radii.get(item['id'], 0.0))
                )
            else:
                remaining.append(item)
        self.investigation_queue = remaining

    def map_callback(self, msg):
        self.map_data = np.array(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width)
        )
        self.map_info = msg.info

    def refresh_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=0.2))
            self.robot_x, self.robot_y = t.transform.translation.x, t.transform.translation.y
            q = t.transform.rotation
            self.robot_yaw = math.atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z))
            return True
        except Exception:
            return False

    def main_loop(self):
        if self.engaged or self.state == 'TARGET_ENGAGED':
            self.state = 'TARGET_ENGAGED'
            self.stop_robot()
            return
        now = time.time()
        for target_id, deferred in list(self.deferred_targets.items()):
            if now >= deferred['due']:
                self.investigation_queue.append(deferred['item'])
                del self.deferred_targets[target_id]

        self._mark_passby_inspections()

        if self.state == 'IDLE' and self.investigation_queue:
            self.state = 'INVESTIGATING'
        if (not self.drone_detected and self.active_investigation
                and self.goal_kind == 'INVESTIGATE' and self.investigation_started_at):
            if now - self.investigation_started_at >= 20.0:
                self.get_logger().warn('Investigation exceeded 20 seconds; deferring and returning to exploration')
                self.cancel_active_goal()
                self.defer_active_investigation('20 second navigation timeout')
        has_map = self.map_data is not None and self.map_info is not None
        has_costmap = self.costmap_data is not None and self.costmap_info is not None
        if not has_map and not (has_costmap and self.state == 'INVESTIGATING'):
            return

        # Drone kadrajdan çıkarsa 1.5 saniye sonra tekrar normal otonom sürüşe dön izni ver
        if self.drone_detected and (time.time() - self.last_drone_seen_time > 1.5):
            self.drone_detected = False
            self.get_logger().info("✅ Kadraj temizlendi, otonom keşif hızına geri dönülüyor.")
            self.stop_robot()
            self.state = 'INVESTIGATING' if self.active_investigation or self.investigation_queue else 'IDLE'
            if self.active_investigation and self.goal_kind == 'INVESTIGATE':
                self.investigation_started_at = time.time()

        if self.drone_detected:
            self.stop_robot()
            return

        if self.state == "STARTUP_MOVE":
            self.startup_logic()
        elif self.state == "IDLE":
            if self.drone_detected:
                self.stop_robot()
                return
            self.explore()
        elif self.state == 'INVESTIGATING':
            self.investigate()
        elif self.state == 'NAVIGATING':
            if self.refresh_robot_pose():
                if self.nav_anchor_pose is None:
                    self.nav_anchor_pose = (self.robot_x, self.robot_y)
                    self.nav_anchor_time = now
                elif math.hypot(self.robot_x - self.nav_anchor_pose[0], self.robot_y - self.nav_anchor_pose[1]) >= 0.45:
                    self.nav_anchor_pose = (self.robot_x, self.robot_y)
                    self.nav_anchor_time = now
                elif now - self.nav_anchor_time >= 15.0:
                    self.get_logger().warn("⚠️ Robot 15 sn boyunca sıkıştı, hedef iptal edilip açık alana çıkılıyor!")
                    stuck_goal = self.current_goal
                    stuck_kind = self.goal_kind
                    self.nav_anchor_pose = None
                    self.cancel_active_goal()
                    if stuck_kind == 'EXPLORE' and stuck_goal:
                        self.blacklist.append(stuck_goal)
                    elif stuck_kind == 'INVESTIGATE':
                        self.defer_active_investigation('stuck oscillation watchdog')
            return
        elif self.state == 'FINISHED' and self.investigation_queue:
            self.state = 'INVESTIGATING'
            self.investigate()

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
        margin_pixels = max(1, int(0.98 / resolution))
        info_radius_px = max(2, int(2.0 / resolution))

        for cluster in clusters:
            avg_y = sum(p[0] for p in cluster) / len(cluster)
            avg_x = sum(p[1] for p in cluster) / len(cluster)

            wx = origin_x + (avg_x + 0.5) * resolution
            wy = origin_y + (avg_y + 0.5) * resolution

            if any(math.hypot(wx - bx, wy - by) < 1.2 for bx, by in self.blacklist):
                continue

            # Tank / bina footprint içine frontier hedefi atma
            if self._is_inside_threat_footprint(wx, wy, extra_margin=0.85):
                continue

            dist = math.hypot(wx - rx, wy - ry)
            if dist < 1.4:
                continue

            target_angle = math.atan2(wy - ry, wx - rx)
            angle_diff = abs((target_angle - self.robot_yaw + math.pi) % (2.0 * math.pi) - math.pi)

            my, mx = int(avg_y), int(avg_x)
            near_wall = False
            for dy in range(-margin_pixels, margin_pixels + 1):
                for dx in range(-margin_pixels, margin_pixels + 1):
                    ny, nx = my + dy, mx + dx
                    if 0 <= nx < width and 0 <= ny < height and self.map_data[ny, nx] > 50:
                        near_wall = True
                        break
                if near_wall:
                    break
            if near_wall:
                continue

            # Sadece duvar dibindeki yüksek maliyetli hücreleri ele, 1.5m+ ceplere izin ver
            if self.costmap_data is not None and self.costmap_info is not None:
                c_col = int((wx - self.costmap_info.origin.position.x) / self.costmap_info.resolution)
                c_row = int((wy - self.costmap_info.origin.position.y) / self.costmap_info.resolution)
                if 0 <= c_row < self.costmap_info.height and 0 <= c_col < self.costmap_info.width:
                    if int(self.costmap_data[c_row, c_col]) >= 42:
                        continue

            # Bilgi Kazancı (Information Gain): 2m çevrede en az 14 bilinmeyen (-1) hücre yoksa sığ gölgedir
            y0, y1 = max(0, my - info_radius_px), min(height, my + info_radius_px + 1)
            x0, x1 = max(0, mx - info_radius_px), min(width, mx + info_radius_px + 1)
            unknown_cells = int(np.sum(self.map_data[y0:y1, x0:x1] == -1))
            if unknown_cells < 22:
                continue

            # Bölgesel ve akıcı keşif skoru: uçtan uca atlamayı ve 180° dönüşleri cezalandırır
            cluster_score = min(math.sqrt(len(cluster)) * 6.0, 42.0)
            close_pocket_penalty = 10.0 if dist < 2.2 else 0.0
            if angle_diff <= 0.85:
                heading_term = 16.0 * (1.0 - angle_diff / 0.85)
            else:
                heading_term = -(angle_diff * 18.0)
            score = cluster_score - (dist * 2.2) - close_pocket_penalty + heading_term

            if score > max_score:
                max_score = score
                best_target = (wx, wy)
        return best_target

    def send_goal(self, x, y):
        if self.state not in ("IDLE", "INVESTIGATING") or self.engaged or self.drone_detected:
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
        self.goal_kind = 'EXPLORE'
        self.nav_anchor_pose = (self.robot_x, self.robot_y)
        self.nav_anchor_time = time.time()
        self.active_goal_seq += 1
        seq = self.active_goal_seq
        self.state = "NAVIGATING"
        send_goal_future = self.nav_client.send_goal_async(goal)
        send_goal_future.add_done_callback(lambda future: self.goal_response(future, seq, 'EXPLORE'))

    def goal_response(self, future, seq=None, kind=None):
        seq = self.active_goal_seq if seq is None else seq
        kind = self.goal_kind if kind is None else kind
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().warn(f'Nav2 goal response error: {exc}')
            return
        if seq != self.active_goal_seq:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        self.goal_handle = handle
        self.nav_goal_pending = False
        if not handle.accepted:
            self.get_logger().warn(f'{kind} goal rejected')
            if kind == 'EXPLORE' and self.current_goal:
                self.blacklist.append(self.current_goal)
            elif kind == 'INVESTIGATE':
                self.finish_investigation(False)
            else:
                self.state = 'IDLE'
            return
        handle.get_result_async().add_done_callback(lambda result: self.goal_result(result, seq, kind))

    def goal_result(self, future, seq=None, kind=None):
        seq = self.active_goal_seq if seq is None else seq
        kind = self.goal_kind if kind is None else kind
        if seq != self.active_goal_seq or seq in self.goal_cancel_requested:
            return
        status = future.result().status
        succeeded = status == 4
        if not succeeded:
            self.get_logger().warn(f'{kind} goal failed (status {status})')
            if kind == 'EXPLORE' and status != 5 and self.current_goal:
                self.blacklist.append(self.current_goal)
        else:
            self.get_logger().info(f'✅ {kind} goal reached')
        self.goal_handle = None
        self.nav_goal_pending = False
        if kind == 'INVESTIGATE':
            self.finish_investigation(succeeded)
        elif not self.engaged:
            self.state = 'INVESTIGATING' if self.investigation_queue else 'IDLE'

    def finish_investigation(self, succeeded):
        item = self.active_investigation
        if item and succeeded:
            self.investigated_ids.add(item['id'])
            self.investigated_positions.append(
                (item['x'], item['y'], self.footprint_radii.get(item['id'], 0.0))
            )
        elif item:
            self.defer_active_investigation('Nav2 investigation goal failed or was aborted')
            return
        self.active_investigation = None
        self.goal_handle = None
        self.investigation_started_at = None
        if self.engaged:
            self.state = 'TARGET_ENGAGED'
        elif self.drone_detected:
            self.state = 'INVESTIGATING' if self.investigation_queue else 'IDLE'
        elif self.investigation_queue:
            self.state = 'INVESTIGATING'
        else:
            self.state = 'IDLE'

    def cancel_active_goal(self):
        """Aktif Nav2 hedefini güvenle iptal eden fonksiyon."""
        self.active_goal_seq += 1
        self.nav_goal_pending = False
        canceled_seq = self.active_goal_seq - 1
        self.goal_cancel_requested.add(canceled_seq)
        if self.goal_handle is not None:
            self.get_logger().info("Nav2 aktif hedefi iptal ediliyor...")
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.state = 'TARGET_ENGAGED' if self.engaged else 'IDLE'

    def _active_grid(self):
        if self.costmap_data is not None:
            return self.costmap_data, self.costmap_info
        return self.map_data, self.map_info

    def _is_inside_threat_footprint(self, x, y, extra_margin=0.8):
        for tid, (tx, ty) in self.threat_centers.items():
            f_rad = self.footprint_radii.get(tid, 0.0)
            if f_rad > 0.0 and math.hypot(x - tx, y - ty) < (f_rad + extra_margin):
                return True
        return False

    def _candidate_cost(self, x, y):
        if self._is_inside_threat_footprint(x, y, extra_margin=1.0):
            return None
        grid, info = self._active_grid()
        if grid is None or info is None:
            return None
        ox, oy = info.origin.position.x, info.origin.position.y
        col, row = int((x-ox)/info.resolution), int((y-oy)/info.resolution)
        if row < 0 or col < 0 or row >= info.height or col >= info.width:
            return None
        center_cost = int(grid[row, col])
        if center_cost != -1 and not (0 <= center_cost <= 55):
            return None
        radius_cells = int(math.ceil(self.clearance_radius / info.resolution))
        radius_sq = (self.clearance_radius / info.resolution) ** 2
        r0, r1 = max(0, row-radius_cells), min(info.height, row+radius_cells+1)
        c0, c1 = max(0, col-radius_cells), min(info.width, col+radius_cells+1)
        if r0 != row-radius_cells or r1 != row+radius_cells+1 or c0 != col-radius_cells or c1 != col+radius_cells+1:
            return None
        for cy in range(r0, r1):
            for cx in range(c0, c1):
                if ((cx-col)**2 + (cy-row)**2) * info.resolution**2 > radius_sq:
                    continue
                cell_cost = int(grid[cy, cx])
                if cell_cost != -1 and not (0 <= cell_cost <= 80):
                    return None
        return 20 if center_cost == -1 else center_cost

    def _path_is_safe(self, path):
        grid, info = self._active_grid()
        if grid is None or info is None or not path.poses:
            return False
        for stamped_pose in path.poses:
            pose = stamped_pose.pose
            px, py = pose.position.x, pose.position.y
            # Rotanın tank/bina pembe kutusu içinden geçmesini kesin engelle
            if self._is_inside_threat_footprint(px, py, extra_margin=0.65):
                return False
            col = int((px - info.origin.position.x) / info.resolution)
            row = int((py - info.origin.position.y) / info.resolution)
            if not (0 <= row < info.height and 0 <= col < info.width):
                return False
            cost = int(grid[row, col])
            if cost >= 96:
                return False
        return True

    def _pop_best_investigation(self):
        """Kuyruktaki nesnelerden en yakın ve sürüş yönüne en uygun olanı seçer."""
        if not self.investigation_queue:
            return None
        if not self.refresh_robot_pose():
            return self.investigation_queue.popleft()
        best_idx = 0
        best_score = float('inf')
        for idx, cand in enumerate(self.investigation_queue):
            dist = math.hypot(cand['x'] - self.robot_x, cand['y'] - self.robot_y)
            ang = math.atan2(cand['y'] - self.robot_y, cand['x'] - self.robot_x)
            diff = abs((ang - self.robot_yaw + math.pi) % (2.0 * math.pi) - math.pi)
            turn_penalty = 0.0 if diff <= 0.785 else diff * 3.5
            score = dist + turn_penalty
            if score < best_score:
                best_score = score
                best_idx = idx
        item = self.investigation_queue[best_idx]
        del self.investigation_queue[best_idx]
        return item

    def investigate(self):
        if (self.path_check_in_progress or self.nav_goal_pending
                or (self.goal_kind == 'INVESTIGATE' and self.goal_handle is not None)):
            return
        if self.engaged or self.drone_detected:
            self.stop_robot()
            return
        if self.active_investigation is None:
            if not self.investigation_queue:
                self.state = 'IDLE'
                return
            self.active_investigation = self._pop_best_investigation()
        if self.goal_kind == 'INVESTIGATE' and (self.goal_handle or self.nav_goal_pending or self.path_check_in_progress):
            return
        if not self.refresh_robot_pose():
            return
        item = self.active_investigation
        class_name = item.get('class', self.target_classes.get(item['id'], ''))
        radius = self._get_standoff_radius(item['id'], class_name)
        if (math.hypot(self.robot_x-item['x'], self.robot_y-item['y']) <= radius + 0.8
                and time.time()-self.target_last_seen.get(item['id'], 0.0) <= 5.0):
            self.get_logger().info(f'Target {item["id"]} already in view at safe distance; marking inspected')
            self.investigated_ids.add(item['id'])
            self.investigated_positions.append(
                (item['x'], item['y'], self.footprint_radii.get(item['id'], 0.0))
            )
            self.active_investigation = None
            self.state = 'INVESTIGATING' if self.investigation_queue else 'IDLE'
            return
        dx, dy = self.robot_x-item['x'], self.robot_y-item['y']
        base_angle = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.01 else self.robot_yaw
        candidates = []
        for r in (radius, radius + 1.2, radius + 2.5):
            for deg in range(0, 360, 15):
                angle = base_angle + math.radians(deg)
                x, y = item['x'] + r * math.cos(angle), item['y'] + r * math.sin(angle)
                cost = self._candidate_cost(x, y)
                if cost is not None:
                    d_robot = math.hypot(x - self.robot_x, y - self.robot_y)
                    ang_robot = math.atan2(y - self.robot_y, x - self.robot_x)
                    ang_diff = abs((ang_robot - self.robot_yaw + math.pi) % (2.0 * math.pi) - math.pi)
                    turn_cost = 0.0 if ang_diff <= 0.785 else ang_diff * 2.5
                    candidates.append(((cost * 0.25) + d_robot + turn_cost, x, y))
        candidates.sort()
        if not candidates:
            self.defer_or_skip_investigation(item['id'], 'no safe costmap candidate')
            return
        if not self.path_client.server_is_ready():
            self.send_investigation_goal(candidates[0][1], candidates[0][2], item)
            return
        self.path_candidates = candidates[:10]
        self.path_check_target = item
        self.path_check_in_progress = True
        self.path_check_token += 1
        self._check_next_path_candidate(self.path_check_token)

    def _check_next_path_candidate(self, token):
        if token != self.path_check_token or self.engaged or self.drone_detected:
            self.path_check_in_progress = False
            return
        if not self.path_candidates:
            self.path_check_in_progress = False
            self.defer_or_skip_investigation(self.path_check_target['id'], 'no planned safe path')
            return
        _, x, y = self.path_candidates.pop(0)
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x, goal.goal.pose.position.y = x, y
        yaw = math.atan2(self.path_check_target['y']-y, self.path_check_target['x']-x)
        goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        goal.planner_id = 'GridBased'
        future = self.path_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._path_goal_response(f, token, x, y))

    def _path_goal_response(self, future, token, x, y):
        if token != self.path_check_token:
            return
        try:
            handle = future.result()
        except Exception:
            self._check_next_path_candidate(token)
            return
        if not handle.accepted:
            self._check_next_path_candidate(token)
            return
        result_future = handle.get_result_async()
        timer = self.create_timer(1.5, lambda: self._path_timeout(token, handle, timer))
        result_future.add_done_callback(lambda f: self._path_result(f, token, x, y, timer))

    def _path_timeout(self, token, handle, timer):
        if token != self.path_check_token:
            return
        timer.cancel()
        handle.cancel_goal_async()
        self.get_logger().debug('ComputePathToPose timed out; trying another candidate')
        self.path_check_token += 1
        self._check_next_path_candidate(self.path_check_token)

    def _path_result(self, future, token, x, y, timer):
        timer.cancel()
        if token != self.path_check_token:
            return
        try:
            result = future.result()
            status = result.status
        except Exception:
            result = None
            status = 0
        if status == 4 and result is not None and self._path_is_safe(result.result.path):
            self.path_check_in_progress = False
            self.send_investigation_goal(x, y, self.path_check_target)
        else:
            self._check_next_path_candidate(token)

    def send_investigation_goal(self, x, y, item):
        if self.engaged or self.drone_detected:
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        yaw = math.atan2(item['y']-y, item['x']-x)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.current_goal = (x, y)
        self.goal_kind = 'INVESTIGATE'
        self.nav_goal_pending = True
        self.nav_anchor_pose = (self.robot_x, self.robot_y)
        self.nav_anchor_time = time.time()
        self.investigation_started_at = time.time()
        self.active_goal_seq += 1
        seq = self.active_goal_seq
        self.state = 'INVESTIGATING'
        self.nav_client.send_goal_async(goal).add_done_callback(lambda f: self.goal_response(f, seq, 'INVESTIGATE'))

    def defer_or_skip_investigation(self, target_id, reason):
        item = self.active_investigation
        if item:
            self.defer_active_investigation(reason)
            return
        self.active_investigation = None
        self.path_check_in_progress = False
        self.state = 'IDLE'

    def defer_active_investigation(self, reason):
        item = self.active_investigation
        if item is None:
            self.state = 'IDLE'
            return
        target_id = item['id']
        retry_count = self.deferred_counts.get(target_id, 0)
        if retry_count >= 1:
            self.get_logger().warn(f'Target {target_id} permanently skipped after retry: {reason}')
            self.investigated_ids.add(target_id)
            self.investigated_positions.append((item['x'], item['y']))
            self.active_investigation = None
            self.goal_handle = None
            self.nav_goal_pending = False
            self.path_check_in_progress = False
            self.investigation_started_at = None
            self.goal_kind = None
            self.state = 'IDLE'
            return
        self.deferred_counts[target_id] = retry_count + 1
        self.deferred_targets[target_id] = {'item': item, 'due': time.time()+18.0}
        self.get_logger().warn(f'Target {target_id} deferred for 18 seconds: {reason}')
        self.active_investigation = None
        self.goal_handle = None
        self.nav_goal_pending = False
        self.path_check_in_progress = False
        self.investigation_started_at = None
        self.goal_kind = None
        self.state = 'IDLE'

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
