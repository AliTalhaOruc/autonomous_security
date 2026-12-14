#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float64MultiArray
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformException
import cv2
import numpy as np
from std_msgs.msg import String
import math
from rclpy.duration import Duration
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState

def euler_to_quaternion(roll, pitch, yaw):
    qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
    qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(roll/2)
    qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    return qx, qy, qz, qw

class TargetTracker(Node):
    def __init__(self):
        super().__init__('target_tracker')
        # 1. TF Dinleyici
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 2. Servis İstemcileri
        self.state_client = self.create_client(SetEntityState, '/set_entity_state')
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')

        # 3. Mermi Havuzu (Object Pool) Ayarları
        self.pool_size = 30
        self.bullet_pool = [f"bullet_{i}" for i in range(self.pool_size)]
        self.available_bullets = [] # Boştaki mermiler
        self.active_bullets = set()                       # Uçuşta olan mermiler
        self.bullet_status = {}
        self.active_timers = {}
        self.spawn_index = 0

        self.bullet_speed = 2.0
        self.last_shot_time = self.get_clock().now()

        # 4. FSM Durum Kontrolü (Yeni Eklenen Köprü)
        self.is_engaged = False  
        self.create_subscription(Float64MultiArray, '/system_state', self.system_state_callback, 10)

        # 5. Abonelikler ve Yayıncılar (Yeni İsimlere Güncellendi)
        self.hit_sub = self.create_subscription(
            String,
            '/bullet_hits',
            self.bullet_hit_callback,
            10
        )
        self.sub_target = self.create_subscription(Float64MultiArray, '/drone_target_data', self.target_callback, 10)
        self.pub_gimbal = self.create_publisher(Float64MultiArray, '/turret_controller/commands', 10)

        # 6. Başlangıçta Tüm Havuzu Yarat (Uzakta depola)
        self.init_timer = self.create_timer(1.0, self.initialize_bullet_pool_once)

        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')
        # 100 Hz yayın için periyot: 1.0 / 100.0 = 0.01 saniye
        self.cmd_timer = self.create_timer(0.01, self.publish_gimbal_command)

        self.pool_initialized = False
        self.prev_target_z = None
        self.prev_target_x = None
        self.prev_target_y = None
        self.prev_tf_time = None

        self.vx_world = 0.0
        self.vy_world = 0.0
        self.vz_world = 0.0
        self.center_x = 320.0
        self.center_y = 240.0
        
        self.kp_yaw = 0.00030
        self.kd_yaw = 0.00005
        self.kp_pitch = 0.00030
        self.kd_pitch = 0.00005
        
        self.prev_error_x = 0.0
        self.prev_error_y = 0.0
        self.current_yaw = 0.0
        self.current_pitch = 0.0
        
        # Ayarlar
        self.turret_z = 0.797
        self.turret_z_offset = 0.12
        self.camera_x_offset = 0.06
        self.barrel_length = 0.00
        
        self.lead_multiplier = 1.5
        self.last_frame_time = None
        self.fps = 30.0  
        self.distance_to_target = 20.0

        self.bullet_id = 0
        
        self.active_timers = {}

        self.kf = cv2.KalmanFilter(4, 2)
        self.kf.measurementMatrix = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], np.float32)
        self.kf.transitionMatrix = np.array([[1, 0, 1, 0], [0, 1, 0, 1], [0, 0, 1, 0], [0, 0, 0, 1]], np.float32)
        self.kf.processNoiseCov = np.eye(4, dtype=np.float32) * 0.002
        self.kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * 3.0
        self.kalman_initialized = False
        self.get_logger().info('TF Tabanlı Milimetrik Balistik Takip Devrede!')

    def system_state_callback(self, msg):
        """FSM'den kilitlenme haberi geldiğinde atış modunu açar."""
        if len(msg.data) > 0 and msg.data[0] == 1.0:
            if not self.is_engaged:
                self.is_engaged = True
                self.get_logger().error("🎯🎯 BALİSTİK DÜĞÜM AKTİF! SAVAŞ MODUNA GEÇİLDİ! 🎯🎯")

    def bullet_hit_callback(self, msg):
        """C++ eklentisinden VURMA haberi geldiğinde çalışır."""
        hit_bullet_name = msg.data
        
        if hit_bullet_name in self.active_bullets:
            self.get_logger().info(f"🎯🎯🎯 PYTHON HIT!!! {hit_bullet_name} hedefi başarıyla vurdu!")
            
            self.bullet_status[hit_bullet_name] = "HIT"

            timer_id = f"del_{hit_bullet_name}"
            self.recycle_bullet(hit_bullet_name, timer_id)

    def publish_gimbal_command(self):
        # Sadece FSM kilitlendi durumundaysa motora emir gönderir
        if self.is_engaged:
            cmd_msg = Float64MultiArray()
            cmd_msg.data = [self.current_yaw, self.current_pitch]
            self.pub_gimbal.publish(cmd_msg)

    def get_dynamic_distance(self):
        try:
            # DÜZELTME: moving_target/link yerine iris_drone/base_link yapıldı
            t = self.tf_buffer.lookup_transform(
                'map',
                'iris_drone/link',
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1)
            )
            
            dx = t.transform.translation.x
            dy = t.transform.translation.y
            dz = t.transform.translation.z
            
            distance = math.sqrt(dx**2 + dy**2 + dz**2)
            return distance

        except Exception as e:
            self.get_logger().warn(f"TF Okuma Hatası: {e}", throttle_duration_sec=2.0)
            return 20.0
        
    def fire_bullet(self):
        if not self.pool_initialized or not self.state_client.service_is_ready():
            return

        now = self.get_clock().now()
        if (now - self.last_shot_time).nanoseconds < 900_000_000: 
            return

        if not self.available_bullets:
            return

        try:
            # Taretin odom frame'indeki anlık konumu ve yönelimi
            t = self.tf_buffer.lookup_transform('map', 'turret_barrel_link', rclpy.time.Time())
        except Exception as ex:
            self.get_logger().warn(f"Mermi TF Hatası: {str(ex)}")
            return

        # 1. BURAYA EKLE: TF'den gelen hammmed odom koordinat logu
        self.get_logger().info(
            f"[BARREL TF / ODOM] "
            f"x={t.transform.translation.x:.4f}, "
            f"y={t.transform.translation.y:.4f}, "
            f"z={t.transform.translation.z:.4f}"
        )

        bullet_name = self.available_bullets.pop(0)
        self.active_bullets.add(bullet_name)
        self.last_shot_time = now

        # Taret merkezinin odom'daki konumu
        base_x = t.transform.translation.x
        base_y = t.transform.translation.y
        base_z = t.transform.translation.z

        qx = t.transform.rotation.x
        qy = t.transform.rotation.y
        qz = t.transform.rotation.z
        qw = t.transform.rotation.w

        def rotate_vector(v, qx, qy, qz, qw):
            x, y, z = v
            uv_x = 2.0 * (qy * z - qz * y)
            uv_y = 2.0 * (qz * x - qx * z)
            uv_z = 2.0 * (qx * y - qy * x)
            rx = x + qw * uv_x + (qy * uv_z - qz * uv_y)
            ry = y + qw * uv_y + (qz * uv_x - qx * uv_z)
            rz = z + qw * uv_z + (qx * uv_y - qy * uv_x)
            return rx, ry, rz

        # Kameranın yerel eksen durumuna göre -0.12 offset
        local_barrel_offset = (0.0, 0.0, 0.17)
        rotated_offset_x, rotated_offset_y, rotated_offset_z = rotate_vector(local_barrel_offset, qx, qy, qz, qw)

        local_forward = (1.0, 0.0, 0.0)
        fx, fy, fz = rotate_vector(local_forward, qx, qy, qz, qw)

        husky_spawn_offset_x = 0.0
        
        spawn_x = base_x + rotated_offset_x + husky_spawn_offset_x
        spawn_y = base_y + rotated_offset_y
        spawn_z = base_z + rotated_offset_z

        # 2. BURAYA EKLE: Hesaplanan nihai dünya (world) koordinat logu
        self.get_logger().info(
            f"[BULLET SPAWN / WORLD] "
            f"x={spawn_x:.4f}, "
            f"y={spawn_y:.4f}, "
            f"z={spawn_z:.4f}"
        )

        state_msg = EntityState()
        state_msg.name = bullet_name
        state_msg.reference_frame = "world"
        state_msg.pose.position.x = spawn_x
        state_msg.pose.position.y = spawn_y
        state_msg.pose.position.z = spawn_z
        state_msg.pose.orientation = t.transform.rotation

        state_msg.twist.linear.x = float(self.bullet_speed * fx)
        state_msg.twist.linear.y = float(self.bullet_speed * fy)
        state_msg.twist.linear.z = float(self.bullet_speed * fz)

        req = SetEntityState.Request()
        req.state = state_msg
        
        # 3. BURAYI DEĞİŞTİR: Eski call_async yerine geri çağrılı (callback) yapı
        future = self.state_client.call_async(req)
        
        def on_state_response(future):
            try:
                response = future.result()

                self.get_logger().info(
                    f"Mermi konumlandırma sonucu: "
                    f"success={response.success}"
                )

            except Exception as ex:
                self.get_logger().error(
                    f"Mermi konumlandırma servisi hatası: {ex}"
                )

        future.add_done_callback(on_state_response)
        
        self.bullet_status[bullet_name] = "FLYING"
        timer_id = f"del_{bullet_name}"
        self.active_timers[timer_id] = self.create_timer(
            2.0, 
            lambda b_name=bullet_name, t_id=timer_id: self.recycle_bullet(b_name, t_id)
        )
    def recycle_bullet(self, bullet_name, timer_id):
        """
        2 saniye süre dolduğunda veya hit alındığında çalışır.
        Mermi yok edilmez, depoya geri taşınır.
        """
        # 1. Timer Temizliği
        if timer_id in self.active_timers:
            self.active_timers[timer_id].cancel()
            del self.active_timers[timer_id]

        # 2. ISKA KONTROLÜ
        if self.bullet_status.get(bullet_name) == "FLYING":
            self.get_logger().warn(f'❌ ISKA... Mermi hedefe değmeden yok oldu. ({bullet_name})')

        # 3. MERMİYİ PASİF ALANA (-1000, -1000, -1000) TAŞI VE HIZINI SIFIRLA
        if bullet_name in self.active_bullets:
            state_msg = EntityState()
            state_msg.name = bullet_name
            state_msg.pose.position.x = -1000.0
            state_msg.pose.position.y = -1000.0
            state_msg.pose.position.z = -1000.0
            state_msg.twist.linear.x = 0.0
            state_msg.twist.linear.y = 0.0
            state_msg.twist.linear.z = 0.0
            state_msg.reference_frame = "world"

            req = SetEntityState.Request()
            req.state = state_msg
            self.state_client.call_async(req)

            # 4. HAVUZ BELLEK TEMİZLİĞİ
            self.active_bullets.remove(bullet_name)
            self.available_bullets.append(bullet_name)
            self.bullet_status[bullet_name] = "IDLE"

    def initialize_bullet_pool_once(self):
        """Havuz yüklemesini güvenli zincirleme şekilde başlatır."""
        if self.pool_initialized:
            return

        if not self.spawn_client.service_is_ready():
            self.get_logger().info("Spawn servisi bekleniyor...")
            return

        self.init_timer.cancel()
        self.get_logger().info("📦 Mermi havuzu Gazebo'ya sırayla yükleniyor...")
        self.spawn_next_bullet()

    def spawn_next_bullet(self):
        """Mermileri Gazebo'yu kilitlemeden zincirleme sırayla oluşturur."""
        if self.spawn_index >= self.pool_size:
            self.pool_initialized = True
            self.get_logger().info(f"✅ Mermi havuzu başarıyla yüklendi! Toplam {len(self.available_bullets)} mermi hazır.")
            return

        b_name = self.bullet_pool[self.spawn_index]
        
        bullet_xml = f"""
        <sdf version="1.6">
          <model name="{b_name}">
            <static>false</static> 
            <link name="link">
              <gravity>false</gravity>
              <inertial>
                <mass>0.05</mass>
                <inertia>
                  <ixx>0.000018</ixx><ixy>0</ixy><ixz>0</ixz>
                  <iyy>0.000018</iyy><iyz>0</iyz>
                  <izz>0.000018</izz>
                </inertia>
              </inertial>
              <visual name="visual">
                <geometry><sphere><radius>0.03</radius></sphere></geometry>
                <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material>
              </visual>
              <collision name="collision">
                <geometry><sphere><radius>0.03</radius></sphere></geometry>
                <surface>
                  <contact><collide_without_contact>true</collide_without_contact></contact>
                </surface>
              </collision>
            </link>
            <!-- DÜZELTME: C++ derleme standartlarına göre kütüphane adı libbullet_plugin.so yapıldı -->
            <plugin name="bullet_plugin" filename="libbullet_plugin.so"/>
          </model>
        </sdf>
        """

        req = SpawnEntity.Request()
        req.name = b_name
        req.xml = bullet_xml
        req.initial_pose.position.x = -1000.0
        req.initial_pose.position.y = -1000.0
        req.initial_pose.position.z = -1000.0

        future = self.spawn_client.call_async(req)
        future.add_done_callback(lambda f, name=b_name: self._on_bullet_spawned(f, name))

    def _on_bullet_spawned(self, future, bullet_name):
        try:
            response = future.result()
            if response.success:
                self.available_bullets.append(bullet_name)
                self.bullet_status[bullet_name] = "IDLE"
            else:
                self.get_logger().error(f"❌ {bullet_name} spawn edilemedi: {response.status_message}")
        except Exception as e:
            self.get_logger().error(f"Spawn servisi hatası: {e}")

        self.spawn_index += 1
        self.spawn_next_bullet()

    def check_and_remove_bullet(self, bullet_name, timer_id):
        from gazebo_msgs.srv import DeleteEntity
        
        if self.bullet_status.get(bullet_name) == "FLYING":
            self.get_logger().warn(f'❌ ISKA... Mermi hedefe değmeden yok oldu. ({bullet_name})')
        
        req_del = DeleteEntity.Request()
        req_del.name = bullet_name
        if self.delete_client.service_is_ready():
            self.delete_client.call_async(req_del)

        if timer_id in self.active_timers:
            self.active_timers[timer_id].cancel()
            del self.active_timers[timer_id]
        if bullet_name in self.bullet_status:
            del self.bullet_status[bullet_name]

    def target_callback(self, msg):
        if not self.is_engaged:
            return  # Gimbal tracker işini bitirene kadar burası tamamen sessiz kalır

        measured_x = np.float32(msg.data[0])
        measured_y = np.float32(msg.data[1])

        # 1. FPS HESAPLAMA (Otomatik)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_frame_time is not None:
            dt = now - self.last_frame_time
            if dt > 0:
                instant_fps = 1.0 / dt
                self.fps = (0.9 * self.fps) + (0.1 * instant_fps)
        self.last_frame_time = now

        self.distance_to_target = self.get_dynamic_distance()

        # ======================================================================
        # TEK VE TEMİZ TF SORGUSU (Sadece base_link referansı)
        # ======================================================================
        try:
            tf_local = self.tf_buffer.lookup_transform(
                "base_link",
                "iris_drone/link",
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1)
            )

            base_x = tf_local.transform.translation.x
            base_y = tf_local.transform.translation.y
            base_z = tf_local.transform.translation.z

        except Exception as e:
            self.get_logger().warn(f"TF base_link Lookup Error: {str(e)}")
            return

        # ======================================================================
        # GEÇİCİ TEŞHİS: Hız tahminini sıfırlıyoruz (Ön nirengi kapalı)
        # ======================================================================
        vx_local = 0.0
        vy_local = 0.0
        vz_local = 0.0
        tof = self.distance_to_target / self.bullet_speed

        lead_tx = base_x + (vx_local * tof)
        lead_ty = base_y + (vy_local * tof)
        lead_tz = base_z + (vz_local * tof)
        effective_x = lead_tx - self.camera_x_offset
        effective_y = lead_ty  # Eğer Y'de de (sağda/solda) montaj kayması varsa buraya ek ofiset gelebilir
        # Taretin doğrudan hedef konuma göre açıları
        target_yaw = math.atan2(effective_y, effective_x)
        
        distance_xy = math.sqrt(effective_x**2 + effective_y**2)
        distance_xy = max(distance_xy, 0.5)  # Yakın mesafe koruması
        
        total_turret_z = self.turret_z + self.turret_z_offset  # 0.797 + 0.12 = 0.917 gibi
        
        delta_z = lead_tz - total_turret_z

        target_pitch = -math.atan2(delta_z, distance_xy)
        pitch_trim = 0.0  # Gerekirse -0.01 ile -0.04 arasında test edebilirsin
        target_pitch += pitch_trim
        # TEŞHİS LOGU: Dikey yükseklik hatasını görelim
        """
        self.get_logger().info(f"base_z: {base_z:.2f} | lead_tz: {lead_tz:.2f} | delta_z: {delta_z:.2f} | pitch: {target_pitch:.3f}")
        """
        image_error_y = measured_y - self.center_y
        camera_pitch_trim = 0.0
        measurement = np.array([[measured_x], [measured_y]], np.float32)

        if not self.kalman_initialized:
            self.kf.statePre = np.array(
                [[measured_x],
                [measured_y],
                [0.0],
                [0.0]],
                np.float32
            )

            self.kf.statePost = self.kf.statePre.copy()
            self.kalman_initialized = True
            self.get_logger().info("Kalman initialized")
            return
       
    
        prediction = self.kf.predict()
        self.kf.correct(measurement)

        # Hız Sınırlandırması
        max_vel_px = 25.0
        try:
            clean_x = float(self.kf.statePost[0][0])
            clean_y = float(self.kf.statePost[1][0])
        except (IndexError, TypeError):
            clean_x = measured_x
            clean_y = measured_y

        vel_x_px = np.clip(prediction[2][0], -max_vel_px, max_vel_px)
        vel_y_px = np.clip(prediction[3][0], -max_vel_px, max_vel_px)

        # ======================================================================
        # İLK ÇALIŞMA ANI SENKRONİZASYONU (KAFANIN FIRLAMASINI ÖNLEYEN HAYATİ KISIM)
        # ======================================================================
        if not getattr(self, 'yaw_initialized', False):
            self.current_yaw = target_yaw
            self.current_pitch = target_pitch
            self.yaw_initialized = True
            self.get_logger().info("Taret açıları ilk hedef açısıyla senkronize edildi.")
            return

        # Açı Hataları ve 2PI Sınır Filtreleri
        yaw_error = target_yaw - self.current_yaw
        while yaw_error > math.pi:
            yaw_error -= 2.0 * math.pi
        while yaw_error < -math.pi:
            yaw_error += 2.0 * math.pi

        # Pitch Hatası
        pitch_error = target_pitch - self.current_pitch
        while pitch_error > math.pi:
            pitch_error -= 2.0 * math.pi
        while pitch_error < -math.pi:
            pitch_error += 2.0 * math.pi

        # Ham ölçüm yerine Kalman'ın temiz süzülmüş çıktısını aim olarak kullanıyoruz
        aim_x = measured_x
        aim_y = measured_y
     
        error_x = self.center_x - aim_x
        error_y = self.center_y - aim_y

        d_error_x = error_x - self.prev_error_x
        d_error_y = error_y - self.prev_error_y

        yaw_ready = abs(yaw_error) < 0.03
        pitch_ready = (abs(pitch_error) < 0.03) and (abs(self.center_y - clean_y) < 15)

        if yaw_ready and pitch_ready:
            self.fire_bullet()
               
        # 4. GİMBAL HAREKET HIZINI SINIRLA
        delta_yaw = np.clip(
            1.5 * yaw_error,
            -0.20,
            0.20
        )  

        delta_pitch = np.clip(
            0.5 * pitch_error,
            -0.03,
            0.03
        )
        self.current_yaw += delta_yaw
        self.current_pitch += delta_pitch

        self.current_yaw = max(min(self.current_yaw, 2.5), -2.5)
        self.current_pitch = max(min(self.current_pitch, 0.6), -0.6)

        self.prev_error_x = error_x
        self.prev_error_y = error_y
def main(args=None):
    rclpy.init(args=args)
    node = TargetTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
