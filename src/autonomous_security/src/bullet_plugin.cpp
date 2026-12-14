#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <ignition/math/Vector3.hh> 
#include <ignition/math/Pose3.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/string.hpp>
#include <iostream>
#include <string>

namespace gazebo
{
  class BulletPlugin : public ModelPlugin
  {
    private: physics::ModelPtr model;
    private: physics::WorldPtr world;
    private: physics::ModelPtr target_model;
    private: event::ConnectionPtr updateConnection;
    private: double vx, vy, vz;
    private: bool hit_registered = false;
    
    // ROS 2 Tanımlamaları
    private: gazebo_ros::Node::SharedPtr ros_node;
    private: rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hit_pub;
    private: bool last_active = false;
    private: std::string target_name;
    
    public: void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
    {
      this->model = _model;
      this->world = _model->GetWorld();

      this->vx = _sdf->HasElement("vx") ? _sdf->Get<double>("vx") : 0.0;
      this->vy = _sdf->HasElement("vy") ? _sdf->Get<double>("vy") : 0.0;
      this->vz = _sdf->HasElement("vz") ? _sdf->Get<double>("vz") : 0.0;

      // HEDEF DRONUN ADI: SDF'ten oku, yoksa varsayılan olarak "drone" yap
      this->target_name = _sdf->HasElement("target_name") ? _sdf->Get<std::string>("target_name") : "iris_drone";
      this->target_model = this->world->ModelByName(this->target_name);

      std::string unique_node_name = "bullet_plugin_" + this->model->GetName();

      this->ros_node = gazebo_ros::Node::Get(_sdf, unique_node_name);

      this->hit_pub = this->ros_node->create_publisher<std_msgs::msg::String>("/bullet_hits", 10);
      
      this->updateConnection = event::Events::ConnectWorldUpdateBegin(
          std::bind(&BulletPlugin::OnUpdate, this));
          
      // Spawn Loglama
      ignition::math::Pose3d spawn_pose = this->model->WorldPose();
      RCLCPP_INFO(this->ros_node->get_logger(),
        "🔴 [GZ SPAWN] %s -> Pos:(%.3f, %.3f, %.3f) Yaw: %.3f",
        this->model->GetName().c_str(),
        spawn_pose.Pos().X(), spawn_pose.Pos().Y(), spawn_pose.Pos().Z(),
        spawn_pose.Rot().Yaw());
    }

    public: void OnUpdate()
    {
      // Eğer simülasyon başında hedef drone henüz yüklenmediyse tekrar aramayı dene
      if (!this->target_model)
      {
        this->target_model = this->world->ModelByName(this->target_name);
        return;
      }

      ignition::math::Vector3d bullet_pos = this->model->WorldPose().Pos();
      
      // Mermi depoda (-900 metre altında) değilse aktiftir
      bool active = bullet_pos.Z() > -900.0;

      // Depodan sahneye yeni fırlatıldıysa (Pasiften Aktife geçiş)
      if (active && !last_active)
      {
        this->hit_registered = false; // Hit durumunu sıfırla
        
        RCLCPP_INFO(
          this->ros_node->get_logger(),
          "🔄 [RESET HIT] %s tekrar sahneye çıktı, vurmaya hazır!",
          this->model->GetName().c_str()
        );
      }
      
      this->last_active = active;

      if (!active || hit_registered)
        return;

      ignition::math::Vector3d target_pos = this->target_model->WorldPose().Pos();
      double distance = bullet_pos.Distance(target_pos);

      // İsabet yarıçapı kontrolü (30 cm)
      if (distance < 0.30)
      {
        auto message = std_msgs::msg::String();
        message.data = this->model->GetName(); // Vuran merminin adını gönder
        this->hit_pub->publish(message);
        
        this->model->SetLinearVel(ignition::math::Vector3d(0, 0, 0));
        this->hit_registered = true;
        
        RCLCPP_WARN(this->ros_node->get_logger(), "🎯 HEDEF VURULDU! Mermi: %s", this->model->GetName().c_str());
      }
    }
  };
  GZ_REGISTER_MODEL_PLUGIN(BulletPlugin)
}

