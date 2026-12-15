#!/usr/bin/env python3
import os
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker, MarkerArray

from cv_bridge import CvBridge
from ultralytics import YOLO
import tf2_ros


class TrackedTarget:
    def __init__(self, target_id, class_name, threat_score):
        self.target_id = target_id
        self.class_name = class_name
        self.threat_score = threat_score
        self.observations = []
        self.sample_points = []
        self.ray_dirs = []
        self.is_locked = False
        self.final_x = 0.0
        self.final_y = 0.0

        # Dinamik 2D ayak izi (map düzleminde) ve ilk bakış doğrultusu
        self.vis_min_x = float('inf')
        self.vis_max_x = float('-inf')
        self.vis_min_y = float('inf')
        self.vis_max_y = float('-inf')
        self.initial_ray_x = 0.0
        self.initial_ray_y = 0.0
        self.has_ray = False
        self.last_seen_time = 0.0

    def add_footprint_points(self, pts_xy):
        for px, py in pts_xy:
            if px < self.vis_min_x:
                self.vis_min_x = px
            if px > self.vis_max_x:
                self.vis_max_x = px
            if py < self.vis_min_y:
                self.vis_min_y = py
            if py > self.vis_max_y:
                self.vis_max_y = py

    def footprint_size(self):
        if self.vis_min_x > self.vis_max_x:
            return 0.0, 0.0
        return (self.vis_max_x - self.vis_min_x), (self.vis_max_y - self.vis_min_y)

    def footprint_center(self):
        return (self.vis_min_x + self.vis_max_x) / 2.0, (self.vis_min_y + self.vis_max_y) / 2.0


class YoloThreatDetector(Node):
    def __init__(self):
        super().__init__('yolo_threat_detector')
        self.frame_count = 0

        # Genel ve Sınıfa Özel Güven Eşikleri (False Positive Engelleme)
        self.default_conf_threshold = 0.60
        self.class_conf_thresholds = {
            'house': 0.55,
            'fire_station': 0.55,
            'soldier': 0.62,
            'tank': 0.70,
            'stop_sign': 0.55
        }

        self.min_physical_width = {
            'tank': 1.8,
            'house': 2.2,
            'fire_station': 2.2
        }

        self.threat_map = {
            'soldier': 0.70,
            'fire_station': 0.50,
            'house': 0.60,
            'stop_sign': 0.00,
            'tank': 0.95
        }

        # Küçük/standart sınıflar için statik eşleme mesafesi
        self.static_match_thresholds = {
            'soldier': 1.5,
            'stop_sign': 1.2
        }

        # Büyük/uzun sınıflar için Anizotropik Sınırlı Dinamik (Bounded Dynamic) yapılandırması
        self.dynamic_class_config = {
            'tank': {
                'prior_ray_offset': 1.8,
                'footprint_margin': 1.8,
                'r_along_max': 5.8,
                'min_perp_radius': 1.7,
                'max_perp_radius': 2.0,
                'max_long_span': 8.1,
                'max_short_span': 3.8,
                'merge_gap_tolerance': 0.25,
            },
            'house': {
                'prior_ray_offset': 3.0,
                'footprint_margin': 3.5,
                'r_along_max': 11.0,
                'min_perp_radius': 3.5,
                'max_perp_radius': 8.0,
                'max_long_span': 18.0,
                'max_short_span': 14.0,
                'merge_gap_tolerance': 1.0,
            },
            'fire_station': {
                'prior_ray_offset': 3.0,
                'footprint_margin': 3.5,
                'r_along_max': 11.0,
                'min_perp_radius': 3.5,
                'max_perp_radius': 8.0,
                'max_long_span': 18.0,
                'max_short_span': 14.0,
                'merge_gap_tolerance': 1.0,
            }
        }

        self.CONFIRMATION_THRESHOLD = 5
        self.MIN_DEPTH_M = 0.5
        self.MAX_DEPTH_M = 11.5

        self.pending_targets = []
        self.locked_targets = []
        self.deleted_target_ids = []
        self.global_id_counter = 1

        self.get_logger().info('=== [ADIM 1] YOLO Modeli yukleniyor... ===')
        pkg_share = get_package_share_directory('autonomous_security')
        model_path = os.path.join(pkg_share, 'models', 'best.pt')

        self.model = YOLO(model_path)
        self.model.to('cuda')

        self.bridge = CvBridge()
        self.get_logger().info(f'=== [ADIM 1] Model Başarıyla Yüklendi: {model_path} ===')

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        self.camera_frame_id = "camera_color_optical_frame"
        self.latest_depth_image = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.sub_info = self.create_subscription(
            CameraInfo, '/camera/camera/camera_info', self.camera_info_callback, 10)
        self.sub_depth = self.create_subscription(
            Image, '/camera/camera/depth/image_raw', self.depth_callback, 10)
        self.sub_rgb = self.create_subscription(
            Image, '/camera/camera/image_raw', self.rgb_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/detected_threats', 10)
        self.get_logger().info('=== [ADIM 2] Düğüm başlatıldı. Kamera bekleniyor... ===')

    def camera_info_callback(self, msg: CameraInfo):
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]
        self.camera_frame_id = msg.header.frame_id

    def depth_callback(self, msg: Image):
        try:
            self.latest_depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Derinlik donusum hatasi: {e}')

    def _get_map_transform_matrix(self):
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                'map', self.camera_frame_id, rclpy.time.Time(), timeout=Duration(seconds=0.2)
            )
        except Exception:
            return None, None

        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        qx, qy, qz, qw = q.x, q.y, q.z, q.w

        rot = np.array([
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),       2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw),       1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw),       2.0 * (qy * qz + qx * qw),       1.0 - 2.0 * (qx * qx + qy * qy)]
        ], dtype=np.float64)
        trans = np.array([t.x, t.y, t.z], dtype=np.float64)
        return rot, trans

    def _extract_sparse_cam_points(self, x1, y1, x2, y2, depth_m, grid_n=5):
        """
        YOLO kutusunun iç bölgesinden 5x5 seyrek nokta örnekler.
        Ön-arka üst üste binen nesnelerde arka plandaki ikinci nesneyi almamak için
        merkez derinliğinden (depth_m) çok sapan pikselleri eler.
        """
        img_h, img_w = self.latest_depth_image.shape[:2]
        bw = max(1, x2 - x1)
        bh = max(1, y2 - y1)

        u_start = max(0, int(x1 + bw * 0.14))
        u_end = min(img_w - 1, int(x2 - bw * 0.14))
        v_start = max(0, int(y1 + bh * 0.15))
        v_end = min(img_h - 1, int(y2 - bh * 0.18))

        if u_end <= u_start or v_end <= v_start:
            return np.empty((0, 3), dtype=np.float64)

        us = np.linspace(u_start, u_end, grid_n, dtype=int)
        vs = np.linspace(v_start, v_end, grid_n, dtype=int)
        max_diff = min(3.2, max(1.5, depth_m * 0.30))

        pts = []
        for v in vs:
            for u in us:
                d = float(self.latest_depth_image[v, u])
                if not math.isfinite(d) or d <= 0.0:
                    continue
                if d > 100.0:
                    d /= 1000.0
                if d < self.MIN_DEPTH_M or d > self.MAX_DEPTH_M:
                    continue
                if abs(d - depth_m) > max_diff:
                    continue
                x_c = (u - self.cx) * d / self.fx
                y_c = (v - self.cy) * d / self.fy
                pts.append((x_c, y_c, d))

        if not pts:
            return np.empty((0, 3), dtype=np.float64)
        return np.array(pts, dtype=np.float64)

    def rgb_callback(self, msg: Image):
        self.frame_count += 1
        if self.frame_count % 2 != 0:
            return
        if self.fx is None or self.latest_depth_image is None:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        results = self.model(cv_image, verbose=False)[0]
        if len(results.boxes) == 0:
            self.publish_locked_markers()
            return

        rot, trans = self._get_map_transform_matrix()
        if rot is None:
            self.publish_locked_markers()
            return

        for box in results.boxes:
            conf = float(box.conf[0])
            cls_id = int(box.cls[0])
            class_name = self.model.names[cls_id]

            min_conf = self.class_conf_thresholds.get(class_name, self.default_conf_threshold)
            if conf < min_conf:
                continue

            img_h, img_w = self.latest_depth_image.shape[:2]
            x1, y1, x2, y2 = map(int, box.xyxy[0])

            u_center = int((x1 + x2) / 2)
            v_center = int((y1 + y2) / 2)

            # STANDART SAPMA (DEPTH VARIANCE) FILTRESI (Ev/İtfaiye/Duvar ayrımı)
            full_depth_patch = self.latest_depth_image[
                max(0, y1):min(img_h, y2),
                max(0, x1):min(img_w, x2)
            ]
            valid_full_depths = full_depth_patch[
                np.isfinite(full_depth_patch) & (full_depth_patch > 0)
            ].astype(np.float32)

            if len(valid_full_depths) > 0:
                if np.median(valid_full_depths) > 100:
                    valid_full_depths /= 1000.0
                depth_std = float(np.std(valid_full_depths))
                if class_name in ("house", "fire_station"):
                    if depth_std < 0.11:
                        self.get_logger().warn(
                            f"[ELENDI - DUVAR] Hatalı {class_name} Tespiti! Std: {depth_std:.3f} < 0.11"
                        )
                        continue

            # Merkez ROI derinlik hesabı
            h_roi = max(1, int((y2 - y1) * 0.1))
            w_roi = max(1, int((x2 - x1) * 0.1))
            depth_patch = self.latest_depth_image[
                max(0, v_center - h_roi):min(self.latest_depth_image.shape[0], v_center + h_roi),
                max(0, u_center - w_roi):min(self.latest_depth_image.shape[1], u_center + w_roi)
            ]

            valid_depths = depth_patch[np.isfinite(depth_patch) & (depth_patch > 0)]
            if len(valid_depths) == 0:
                continue

            depth_m = float(np.median(valid_depths))
            if depth_m > 100:
                depth_m /= 1000.0

            if depth_m < self.MIN_DEPTH_M or depth_m > self.MAX_DEPTH_M:
                continue

            # Merkez noktasını map düzlemine dönüştür
            X_c = (u_center - self.cx) * depth_m / self.fx
            Y_c = (v_center - self.cy) * depth_m / self.fy
            Z_c = depth_m
            center_map = rot @ np.array([X_c, Y_c, Z_c], dtype=np.float64) + trans
            map_x, map_y = float(center_map[0]), float(center_map[1])

            # Kamera -> Nesne birim bakış vektörü (map XY düzleminde)
            vx = map_x - float(trans[0])
            vy = map_y - float(trans[1])
            v_norm = math.hypot(vx, vy)
            ray_dir = (vx / v_norm, vy / v_norm) if v_norm > 1e-3 else (0.0, 0.0)

            bbox_width_m = (x2 - x1) * depth_m / self.fx
            min_w = self.min_physical_width.get(class_name, 0.0)
            if min_w > 0.0 and bbox_width_m < min_w:
                continue

            sample_map_pts = [(map_x, map_y)]
            if class_name in self.dynamic_class_config:
                pts_cam = self._extract_sparse_cam_points(x1, y1, x2, y2, depth_m)
                if len(pts_cam) > 0:
                    pts_map = (rot @ pts_cam.T).T + trans
                    sample_map_pts = [(float(p[0]), float(p[1])) for p in pts_map]

            self.process_detection(
                class_name, conf, map_x, map_y, depth_m,
                bbox_width_m=bbox_width_m,
                ray_dir=ray_dir,
                sample_map_pts=sample_map_pts
            )

        self.publish_locked_markers()

    def _can_expand_within_bounds(self, target: TrackedTarget, new_pts, cfg):
        """
        Anizotropik en-boy sınırı: Uzun kenar max_long_span'ı, kısa kenar max_short_span'ı
        geçemez. Böylece yan yana iki tank tek kare/dikdörtgen içinde birleşmez.
        """
        if target.vis_min_x > target.vis_max_x:
            tmp_min_x = min(p[0] for p in new_pts)
            tmp_max_x = max(p[0] for p in new_pts)
            tmp_min_y = min(p[1] for p in new_pts)
            tmp_max_y = max(p[1] for p in new_pts)
        else:
            tmp_min_x, tmp_max_x = target.vis_min_x, target.vis_max_x
            tmp_min_y, tmp_max_y = target.vis_min_y, target.vis_max_y
            for px, py in new_pts:
                if px < tmp_min_x:
                    tmp_min_x = px
                if px > tmp_max_x:
                    tmp_max_x = px
                if py < tmp_min_y:
                    tmp_min_y = py
                if py > tmp_max_y:
                    tmp_max_y = py

        w = tmp_max_x - tmp_min_x
        h = tmp_max_y - tmp_min_y
        return max(w, h) <= cfg['max_long_span'] and min(w, h) <= cfg['max_short_span']

    def _compute_dynamic_match_score(self, target: TrackedTarget, x, y, bbox_width_m, cfg):
        """
        Gözlemlenen 2D ayak izine mesafe veya ilk bakış doğrultusu boyunca
        simetrik eliptik kapıyı kontrol eder. Eşleşirse mesafe skoru döner, aksi halde None.
        """
        if target.vis_min_x <= target.vis_max_x:
            dx_fp = max(target.vis_min_x - x, 0.0, x - target.vis_max_x)
            dy_fp = max(target.vis_min_y - y, 0.0, y - target.vis_max_y)
            dist_fp = math.hypot(dx_fp, dy_fp)
            if dist_fp <= cfg['footprint_margin']:
                return dist_fp

        dx = x - target.final_x
        dy = y - target.final_y
        dist_center = math.hypot(dx, dy)

        if target.has_ray:
            rx, ry = target.initial_ray_x, target.initial_ray_y
            d_along = dx * rx + dy * ry
            d_perp = abs(-dx * ry + dy * rx)

            fp_w, fp_h = target.footprint_size()
            observed_short = min(fp_w, fp_h) if (fp_w > 0 and fp_h > 0) else bbox_width_m
            r_perp = max(
                cfg['min_perp_radius'],
                min(cfg['max_perp_radius'], observed_short * 0.55 + 0.6)
            )
            r_along = cfg['r_along_max']

            elliptical_norm = (d_along / r_along) ** 2 + (d_perp / r_perp) ** 2
            if elliptical_norm <= 1.0:
                return dist_center
        else:
            if dist_center < cfg['r_along_max']:
                return dist_center

        return None

    def _consolidate_overlapping_targets(self):
        """
        Aynı sınıftan iki kilitli hedefin ayak izleri kesişiyorsa (veya merge_gap_tolerance
        içindeyse) ve birleşimleri en-boy sınırlarını (max_long_span, max_short_span)
        aşmıyorsa, yeni olanı eski hedefin içine birleştirip RViz'den siler.
        """
        merged_any = True
        while merged_any:
            merged_any = False
            n = len(self.locked_targets)
            for i in range(n):
                a = self.locked_targets[i]
                if a.class_name not in self.dynamic_class_config:
                    continue
                if a.vis_min_x > a.vis_max_x:
                    continue

                cfg = self.dynamic_class_config[a.class_name]
                tol = cfg['merge_gap_tolerance']

                for j in range(i + 1, n):
                    b = self.locked_targets[j]
                    if b.class_name != a.class_name or b.vis_min_x > b.vis_max_x:
                        continue

                    # İki dikdörtgen arasındaki boşluk (<= 0 ise kesişiyorlar)
                    gap_x = max(a.vis_min_x - b.vis_max_x, b.vis_min_x - a.vis_max_x, 0.0)
                    gap_y = max(a.vis_min_y - b.vis_max_y, b.vis_min_y - a.vis_max_y, 0.0)
                    if math.hypot(gap_x, gap_y) > tol:
                        continue

                    # Birleşim boyutunun en-boy sınırlarına uyup uymadığını kontrol et
                    u_min_x = min(a.vis_min_x, b.vis_min_x)
                    u_max_x = max(a.vis_max_x, b.vis_max_x)
                    u_min_y = min(a.vis_min_y, b.vis_min_y)
                    u_max_y = max(a.vis_max_y, b.vis_max_y)
                    uw = u_max_x - u_min_x
                    uh = u_max_y - u_min_y

                    if max(uw, uh) <= cfg['max_long_span'] and min(uw, uh) <= cfg['max_short_span']:
                        a.vis_min_x, a.vis_max_x = u_min_x, u_max_x
                        a.vis_min_y, a.vis_max_y = u_min_y, u_max_y
                        a.final_x, a.final_y = a.footprint_center()
                        self.deleted_target_ids.append(b.target_id)
                        self.locked_targets.pop(j)
                        print(
                            f"[BİRLEŞTİRİLDİ] {b.class_name.upper()}_{b.target_id:03d} -> "
                            f"{a.class_name.upper()}_{a.target_id:03d} (Yeni Alan: {uw:.1f}x{uh:.1f}m)"
                        )
                        merged_any = True
                        break
                if merged_any:
                    break

    def _is_point_inside_target(self, target: TrackedTarget, x: float, y: float, margin: float = 0.0) -> bool:
        if target.class_name in self.dynamic_class_config and target.vis_min_x <= target.vis_max_x:
            return (
                (target.vis_min_x - margin) <= x <= (target.vis_max_x + margin)
                and (target.vis_min_y - margin) <= y <= (target.vis_max_y + margin)
            )
        r = self.static_match_thresholds.get(target.class_name, 1.5)
        return math.hypot(x - target.final_x, y - target.final_y) <= (r + margin)

    def _resolve_cross_class_conflict(self, candidate: TrackedTarget) -> bool:
        """
        Farklı sınıfların iç içe marker oluşturmasını engeller.
        Bina kilitlendiğinde köşesinde yanlış kilitlenmiş tank varsa otomatik siler.
        """
        cx, cy = candidate.final_x, candidate.final_y
        to_remove = []

        for locked in self.locked_targets:
            if locked.class_name == candidate.class_name:
                continue

            if candidate.class_name in ("house", "fire_station") and locked.class_name == "tank":
                if self._is_point_inside_target(candidate, locked.final_x, locked.final_y, margin=0.4):
                    to_remove.append(locked)
                    continue

            if self._is_point_inside_target(locked, cx, cy, margin=0.35):
                return False

        for rem in to_remove:
            self.deleted_target_ids.append(rem.target_id)
            self.locked_targets.remove(rem)
            print(
                f"[TEMİZLENDİ] Bina içine düşen hatalı {rem.class_name.upper()}_{rem.target_id:03d} silindi."
            )

        return True

    def process_detection(self, class_name, conf, x, y, depth_m,
                          bbox_width_m=0.0, ray_dir=(0.0, 0.0), sample_map_pts=None):
        if sample_map_pts is None:
            sample_map_pts = [(x, y)]

        is_dynamic = class_name in self.dynamic_class_config

        # A) Kilitli hedeflerle eşleştirme (En yakın aynı sınıf hedefi seçer)
        best_locked = None
        best_score = float('inf')

        for locked in self.locked_targets:
            if locked.class_name != class_name:
                continue

            if is_dynamic:
                cfg = self.dynamic_class_config[class_name]
                score = self._compute_dynamic_match_score(locked, x, y, bbox_width_m, cfg)
                if score is not None and score < best_score:
                    if self._can_expand_within_bounds(locked, [(x, y)], cfg):
                        best_score = score
                        best_locked = locked
                    elif score <= cfg['footprint_margin'] * 0.7:
                        best_score = score
                        best_locked = locked
            else:
                match_radius = self.static_match_thresholds.get(class_name, 2.0)
                dist = math.hypot(x - locked.final_x, y - locked.final_y)
                if dist < match_radius and dist < best_score:
                    best_score = dist
                    best_locked = locked

        if best_locked is not None:
            if is_dynamic:
                cfg = self.dynamic_class_config[class_name]
                valid_new_pts = [
                    pt for pt in sample_map_pts
                    if self._can_expand_within_bounds(best_locked, [pt], cfg)
                ]
                if valid_new_pts:
                    best_locked.add_footprint_points(valid_new_pts)
                    fp_cx, fp_cy = best_locked.footprint_center()
                    best_locked.final_x = 0.70 * best_locked.final_x + 0.30 * fp_cx
                    best_locked.final_y = 0.70 * best_locked.final_y + 0.30 * fp_cy
                    self._consolidate_overlapping_targets()
                    if best_locked.class_name in ("house", "fire_station"):
                        self._resolve_cross_class_conflict(best_locked)
            return

        # B) Süresi dolmuş (6 sn içinde onaylanmamış) gürültü adaylarını temizle
        now_t = time.time()
        self.pending_targets = [
            c for c in self.pending_targets if (now_t - c.last_seen_time) <= 6.0
        ]

        matched_candidate = None
        best_cand_dist = float('inf')

        for candidate in self.pending_targets:
            if candidate.class_name != class_name:
                continue
            avg_x = sum(p[0] for p in candidate.observations) / len(candidate.observations)
            avg_y = sum(p[1] for p in candidate.observations) / len(candidate.observations)
            dist = math.hypot(x - avg_x, y - avg_y)

            cand_radius = 2.8 if is_dynamic else self.static_match_thresholds.get(class_name, 2.0)
            if dist < cand_radius and dist < best_cand_dist:
                best_cand_dist = dist
                matched_candidate = candidate

        if matched_candidate is not None:
            matched_candidate.last_seen_time = now_t
            matched_candidate.observations.append((x, y))
            matched_candidate.sample_points.extend(sample_map_pts)
            if math.hypot(ray_dir[0], ray_dir[1]) > 0.5:
                matched_candidate.ray_dirs.append(ray_dir)

            req_frames = 3 if class_name in ("house", "fire_station") else (5 if class_name == "tank" else self.CONFIRMATION_THRESHOLD)
            if len(matched_candidate.observations) >= req_frames:
                avg_x = sum(p[0] for p in matched_candidate.observations) / len(matched_candidate.observations)
                avg_y = sum(p[1] for p in matched_candidate.observations) / len(matched_candidate.observations)

                if is_dynamic:
                    cfg = self.dynamic_class_config[class_name]
                    if matched_candidate.ray_dirs:
                        rx = sum(r[0] for r in matched_candidate.ray_dirs) / len(matched_candidate.ray_dirs)
                        ry = sum(r[1] for r in matched_candidate.ray_dirs) / len(matched_candidate.ray_dirs)
                        rnorm = math.hypot(rx, ry)
                        if rnorm > 1e-3:
                            matched_candidate.initial_ray_x = rx / rnorm
                            matched_candidate.initial_ray_y = ry / rnorm
                            matched_candidate.has_ray = True

                    for pt in matched_candidate.sample_points:
                        if self._can_expand_within_bounds(matched_candidate, [pt], cfg):
                            matched_candidate.add_footprint_points([pt])

                    if matched_candidate.has_ray:
                        offset = cfg['prior_ray_offset']
                        matched_candidate.final_x = avg_x + matched_candidate.initial_ray_x * offset
                        matched_candidate.final_y = avg_y + matched_candidate.initial_ray_y * offset
                    else:
                        matched_candidate.final_x = avg_x
                        matched_candidate.final_y = avg_y
                else:
                    matched_candidate.final_x = avg_x
                    matched_candidate.final_y = avg_y

                if not self._resolve_cross_class_conflict(matched_candidate):
                    self.pending_targets.remove(matched_candidate)
                    return

                matched_candidate.is_locked = True
                self.locked_targets.append(matched_candidate)
                self.pending_targets.remove(matched_candidate)

                w_est, h_est = matched_candidate.footprint_size()
                print(
                    f"[KİLİTLENDİ] {matched_candidate.class_name.upper()}_{matched_candidate.target_id:03d} "
                    f"-> X:{matched_candidate.final_x:.2f}, Y:{matched_candidate.final_y:.2f} "
                    f"(Alan: {w_est:.1f}x{h_est:.1f}m)"
                )
                if is_dynamic:
                    self._consolidate_overlapping_targets()
        else:
            threat_score = self.threat_map.get(class_name, 0.40)
            new_target = TrackedTarget(self.global_id_counter, class_name, threat_score)
            new_target.last_seen_time = now_t
            new_target.observations.append((x, y))
            new_target.sample_points.extend(sample_map_pts)
            if math.hypot(ray_dir[0], ray_dir[1]) > 0.5:
                new_target.ray_dirs.append(ray_dir)
            self.pending_targets.append(new_target)
            self.global_id_counter += 1

    def publish_locked_markers(self):
        marker_array = MarkerArray()
        now_stamp = self.get_clock().now().to_msg()

        # Birleştirme sonucu silinen mükerrer marker'ları RViz'den temizle
        while self.deleted_target_ids:
            del_id = self.deleted_target_ids.pop(0)
            for ns, m_id in [
                ("threat_cylinders", del_id),
                ("threat_labels", del_id + 1000),
                ("threat_footprints", del_id + 2000),
            ]:
                del_m = Marker()
                del_m.header.frame_id = "map"
                del_m.header.stamp = now_stamp
                del_m.ns = ns
                del_m.id = m_id
                del_m.action = Marker.DELETE
                marker_array.markers.append(del_m)

        for target in self.locked_targets:
            # 1. Silindir Marker (Hedef Merkezi)
            cyl_marker = Marker()
            cyl_marker.header.frame_id = "map"
            cyl_marker.header.stamp = now_stamp
            cyl_marker.ns = "threat_cylinders"
            cyl_marker.id = target.target_id
            cyl_marker.type = Marker.CYLINDER
            cyl_marker.action = Marker.ADD
            cyl_marker.pose.position.x = target.final_x
            cyl_marker.pose.position.y = target.final_y
            cyl_marker.pose.position.z = 0.2
            cyl_marker.pose.orientation.w = 1.0
            cyl_marker.scale.x = 0.6
            cyl_marker.scale.y = 0.6
            cyl_marker.scale.z = 0.4
            cyl_marker.color.r = float(target.threat_score)
            cyl_marker.color.g = float(1.0 - target.threat_score)
            cyl_marker.color.b = 0.0
            cyl_marker.color.a = 0.8
            marker_array.markers.append(cyl_marker)

            # 2. Dinamik Sınıflar İçin Tahmini Alan (Footprint) Kutusu
            size_label = ""
            if target.class_name in self.dynamic_class_config and target.vis_min_x <= target.vis_max_x:
                fp_w, fp_h = target.footprint_size()
                fp_cx, fp_cy = target.footprint_center()
                box_w = max(0.8, fp_w)
                box_h = max(0.8, fp_h)

                fp_marker = Marker()
                fp_marker.header.frame_id = "map"
                fp_marker.header.stamp = now_stamp
                fp_marker.ns = "threat_footprints"
                fp_marker.id = target.target_id + 2000
                fp_marker.type = Marker.CUBE
                fp_marker.action = Marker.ADD
                fp_marker.pose.position.x = fp_cx
                fp_marker.pose.position.y = fp_cy
                fp_marker.pose.position.z = 0.08
                fp_marker.pose.orientation.w = 1.0
                fp_marker.scale.x = box_w
                fp_marker.scale.y = box_h
                fp_marker.scale.z = 0.16
                fp_marker.color.r = float(target.threat_score)
                fp_marker.color.g = float(1.0 - target.threat_score)
                fp_marker.color.b = 0.2
                fp_marker.color.a = 0.30
                marker_array.markers.append(fp_marker)

                size_label = f"\n({box_w:.1f}x{box_h:.1f}m)"

            # 3. Metin (Text) Marker
            text_marker = Marker()
            text_marker.header.frame_id = "map"
            text_marker.header.stamp = now_stamp
            text_marker.ns = "threat_labels"
            text_marker.id = target.target_id + 1000
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = target.final_x
            text_marker.pose.position.y = target.final_y
            text_marker.pose.position.z = 1.0
            text_marker.scale.z = 0.4
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0
            text_marker.text = (
                f"[{target.class_name.upper()}_{target.target_id:03d}]"
                f"\nThreat: %{int(target.threat_score * 100)}{size_label}"
            )
            marker_array.markers.append(text_marker)

        if len(marker_array.markers) > 0:
            self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = YoloThreatDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()