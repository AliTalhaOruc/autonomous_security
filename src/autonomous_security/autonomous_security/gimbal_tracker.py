#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import time
import math

class SimpleGimbalTracker(Node):
    def __init__(self):
        super().__init__('simple_gimbal_tracker')
        
        self.subscription = self.create_subscription(
            Float64MultiArray,
            '/drone_target_data',
            self.target_callback,
            10
        )
        
        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/turret_controller/commands',
            10
        )
        
        # --- YENİ: FSM DURUM YAYINCI ---
        self.fsm_pub = self.create_publisher(
            Float64MultiArray,
            '/system_state',
            10
        )
        
        self.center_x = 320.0
        self.center_y = 240.0
        
        self.k_p = 0.001          
        self.max_step = 0.12       
        self.smooth_factor = 0.75  
        
        self.pitch_direction_invert = False 
        
        self.default_yaw = 0.0
        self.default_pitch = -0.2  
        
        self.current_yaw = self.default_yaw
        self.current_pitch = self.default_pitch

        self.last_detection_time = time.time()
        self.timeout_duration = 1.0  

        self.lock_start_time = None      
        self.required_lock_duration = 2.0 
        self.max_firing_distance = 13.0    
        
        self.last_valid_target_time = time.time()
        self.target_lost_tolerance = 0.3  
        self.last_valid_depth = 3.0  

        self.timer = self.create_timer(0.1, self.check_timeout_and_publish)
        self.get_logger().info("Dinamik FSM Tetikleyicili Gimbal Takipçisi Başlatıldı.")

    def target_callback(self, msg):
        if len(msg.data) < 4:
            return

        self.last_detection_time = time.time()
        
        cx = msg.data[0]
        cy = msg.data[1]
        depth = msg.data[2]
        confidence = msg.data[3]

        if depth > 0.1 and not math.isinf(depth) and not math.isnan(depth):
            self.last_valid_depth = depth

        error_x_abs = abs(self.center_x - cx)
        error_y_abs = abs(self.center_y - cy)

        # Uzaklığa göre dinamik kilitlenme süresi (Tabela koruması)
        if self.last_valid_depth < 6.0:
            current_required_duration = 1.5  
        else:
            current_required_duration = 4.5  

        if confidence >= 0.65 and self.last_valid_depth <= self.max_firing_distance and error_x_abs < 40.0 and error_y_abs < 40.0:
            self.last_valid_target_time = time.time()
            
            if self.lock_start_time is None:
                self.lock_start_time = time.time()
                self.get_logger().info(f"Hedef Merkezde. Kilit Sayacı Başladı... (Mesafe: {self.last_valid_depth:.2f}m, Gerekli Süre: {current_required_duration}sn)")
            else:
                lock_duration = time.time() - self.lock_start_time
                if lock_duration >= current_required_duration:
                    self.get_logger().warn("==================================================")
                    self.get_logger().warn(f" HEDEF KİLİTLENDİ! KESİN MESAFE: {self.last_valid_depth:.2f}m")
                    self.get_logger().warn(" NAV2 İPTAL EDİLİYOR, KALMANA GEÇİLİYOR!")
                    self.get_logger().warn("==================================================")
                    
                    # --- FSM DURUMUNU DEĞİŞTİR (1.0 = KİLİTLENDİ/DUR) ---
                    fsm_msg = Float64MultiArray()
                    fsm_msg.data = [1.0, float(self.last_valid_depth)]
                    self.fsm_pub.publish(fsm_msg)
                    
                    rclpy.shutdown()
                    return
        else:
            if self.lock_start_time is not None:
                time_since_lost = time.time() - self.last_valid_target_time
                if time_since_lost > self.target_lost_tolerance:
                    self.lock_start_time = None

        # HİZALAMA MOTORU AYNEN DEVAM
        error_x = self.center_x - cx  
        if self.pitch_direction_invert:
            error_y = self.center_y - cy  
        else:
            error_y = cy - self.center_y  
        
        if abs(error_x) < 20.0:
            target_step_x = 0.0
        else:
            target_step_x = error_x * self.k_p
            target_step_x = max(min(target_step_x, self.max_step), -self.max_step)

        if abs(error_y) < 10.0:
            target_step_y = 0.0
        else:
            target_step_y = error_y * self.k_p
            target_step_y = max(min(target_step_y, self.max_step), -self.max_step)

        self.current_yaw += target_step_x * self.smooth_factor
        self.current_pitch += target_step_y * self.smooth_factor
        self.current_yaw = math.atan2(math.sin(self.current_yaw), math.cos(self.current_yaw))  
        self.current_pitch = max(min(self.current_pitch, 1.57), -1.57) 

    def check_timeout_and_publish(self):
        if not rclpy.ok():
            return
        elapsed_time = time.time() - self.last_detection_time
        if elapsed_time > self.timeout_duration:
            self.current_yaw += (self.default_yaw - self.current_yaw) * 0.1
            self.current_pitch += (self.default_pitch - self.current_pitch) * 0.1
            self.lock_start_time = None 

        cmd_msg = Float64MultiArray()
        cmd_msg.data = [float(self.current_yaw), float(self.current_pitch)]
        self.publisher.publish(cmd_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SimpleGimbalTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()

