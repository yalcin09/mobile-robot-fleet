/**
 * @file wheel_odometry.cpp
 * @brief Differential Drive Mobile Robot Wheel Encoder and Odometry Node
 * 
 * Bu node, differential drive mobile robot için kapsamlı encoder ve odometry sistemi sağlar.
 * 
 * TEMEL FONKSİYONLAR:
 * ==================
 * 1. ENCODER VERİ İŞLEME:
 *    - Sol/sağ tekerlek açısal pozisyonları (radyan cinsinden)
 *    - Sol/sağ tekerlek açısal hızları (rad/s cinsinden)
 *    - Encoder pulse sayıları (4096 PPR resolution ile)
 * 
 * 2. ODOMETRY HESAPLAMA:
 *    - Differential drive kinematiği kullanarak robot pozisyonu hesaplama
 *    - Dead reckoning yöntemi ile kümülatif hareket takibi
 *    - Zaman bazlı hassas hız hesaplaması
 * 
 * 3. TF BROADCASTING:
 *    - odom -> base_footprint transform yayını
 *    - ROS2 navigation stack uyumluluğu
 * 
 * FİZİKSEL PARAMETreler:
 * =====================
 * - Tekerlek Çapı: 270mm (Yarıçap: 135mm, CAD tekerlek mesh'inden; gerçek robotta ölçülecek)
 * - Tekerlek Arası Mesafe: 662.47mm (Center-to-center)
 * - Encoder Resolution: 4096 PPR (Pulses Per Revolution)
 * - Sampling Rate: 50 Hz (20ms döngü)
 * 
 * KULLANILAN ALGORİTMALAR:
 * =======================
 * 1. Differential Drive Kinematics:
 *    - Linear velocity: v = (v_left + v_right) / 2
 *    - Angular velocity: ω = (v_right - v_left) / wheel_separation
 *    - Position update: Numerical integration with trapezoidal rule
 * 
 * 2. Dead Reckoning Integration:
 *    - x(t+1) = x(t) + v * cos(θ + Δθ/2) * Δt
 *    - y(t+1) = y(t) + v * sin(θ + Δθ/2) * Δt  
 *    - θ(t+1) = θ(t) + ω * Δt
 * 
 * TOPIC ARAYÜZÜ:
 * ==============
 * Subscriber:
 *   - /joint_states (sensor_msgs/JointState): Gazebo'dan gelen tekerlek pozisyon/hız verileri
 * 
 * Publishers:
 *   - /wheel_encoder/left_wheel/* : Sol tekerlek encoder verileri
 *   - /wheel_encoder/right_wheel/* : Sağ tekerlek encoder verileri  
 *   - /wheel_encoder/wheels_* : Birleşik tekerlek verileri
 *   - /encoder_odometry : Hassas odometry verisi
 * 
 * @author Yalçın OLGAÇ, Mekatronik Mühendisi
 * @title Savunma Teknolojileri Alanında Yüksek Lisans
 * @affiliation Mobile Robot Development Team
 * @version 2.0.0
 * @date 2025
 * @note Bu implementasyon production-ready seviyede hassaslık ve performans için optimize edilmiştir
 * @expertise Differential Drive Systems, Real-time Control, Defense Technologies
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <memory>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <chrono>

/**
 * @class WheelEncoder
 * @brief Differential Drive Mobile Robot için Wheel Encoder ve Odometry Node'u
 * 
 * Bu sınıf, differential drive mobile robot'un tekerlek encoder verilerini işler ve
 * hassas odometry hesaplamaları yapar. Aşağıdaki temel bileşenleri içerir:
 * 
 * TASARIM PRENSİPLERİ:
 * ===================
 * 1. MODULARITY: Her fonksiyon tek bir sorumluluğa sahip
 * 2. REAL-TIME: 50Hz döngü ile gerçek zamanlı veri işleme  
 * 3. ACCURACY: Yüksek hassasiyetli numerical integration
 * 4. ROBUSTNESS: Hata kontrolü ve edge case handling
 * 5. PERFORMANCE: Memory allocation minimize edilmiş
 * 
 * VERİ AKIŞI:
 * ===========
 * /joint_states → joint_state_callback() → encoder data extraction →
 * → publish_encoder_data() → calculate_and_publish_odometry() →
 * → /encoder_odometry + TF broadcast
 * 
 * ENCODER CALCULATION METHODOLOGY:
 * ================================
 * - Encoder Ticks = (angular_position_rad * encoder_resolution) / (2π)
 * - Linear Distance = angular_position_rad * wheel_radius
 * - Robot Center Distance = (left_distance + right_distance) / 2
 * - Angular Change = (right_distance - left_distance) / wheel_separation
 * 
 * COORDINATE SYSTEMS:
 * ==================
 * - Robot Frame: X-forward, Y-left, Z-up (REP-103 standard)
 * - Odom Frame: Global odometry coordinate system
 * - Base Frame: Robot's base_footprint
 */
class WheelEncoder : public rclcpp::Node
{
public:
    /**
     * @brief Constructor - Node ve tüm ROS2 bileşenlerini initialize eder
     * 
     * Bu constructor aşağıdaki kritik işlemleri gerçekleştirir:
     * 
     * 1. PARAMETRE YÖNETİMİ:
     *    - Robot fiziksel parametrelerini declare eder (wheel_radius, wheel_separation)
     *    - Encoder teknik parametrelerini ayarlar (resolution: 4096 PPR)
     *    - Frame isimlerini konfigüre eder (odom_frame, base_frame)
     *    - Joint isimlerini belirler (leftWheelJoint, rightWheelJoint)
     * 
     * 2. İLETİŞİM ALTYAPISI:
     *    - Subscriber: /joint_states topic'ini dinler (Gazebo'dan tekerlek verileri)
     *    - Publishers: 8 farklı topic üzerinden encoder/odometry verileri yayınlar
     *    - TF Broadcaster: Transform tree'ye odometry bilgisi ekler
     * 
     * 3. ZAMAN YÖNETİMİ:
     *    - 50Hz timer oluşturur (gerçek zamanlı işlem için optimum frekans)
     *    - Başlangıç zaman damgasını ayarlar
     * 
     * 4. MEMORY İNİTİALİZATİON:
     *    - Tüm encoder/odometry değişkenlerini sıfırlar
     *    - Previous position değerlerini başlatır
     * 
     * PARAMETRE AÇIKLAMALARI:
     * =======================
     * - encoder_resolution: 4096 PPR - Yüksek hassasiyetli encoder
     * - wheel_radius: 0.135m - 270mm tekerlek çapından hesaplanan yarıçap  
     * - wheel_separation: 0.66247m - Tekerlek merkezleri arası mesafe
     * - 50Hz sampling: Real-time control için ideal frekans
     */
    explicit WheelEncoder(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("wheel_encoder_node", options)
    {
        // =====================================================================
        // PARAMETRE DEKLARASYONLARİ - Runtime'da değiştirilebilir konfigürasyon
        // =====================================================================
        
        // ENCODER TEKNİK PARAMETRELERİ
        this->declare_parameter<double>("encoder_resolution", 4096.0);  
        // NEDEN: 4096 PPR yüksek hassasiyetli encoder - 0.088° açısal çözünürlük
        // KULLANIM: Tick sayısından radyan dönüşümü için kullanılır
        
        // FİZİKSEL ROBOT PARAMETRELERİ
        this->declare_parameter<double>("wheel_radius", 0.135);         
        // NEDEN: 270mm tekerlek çapı → 135mm yarıçap (metre cinsinden)
        // KULLANIM: Açısal hareket → linear mesafe dönüşümü (s = r×θ)
        
        this->declare_parameter<double>("wheel_separation", 0.66247);   
        // NEDEN: 662.47mm tekerlek merkez arası mesafe (metre cinsinden)
        // KULLANIM: Differential drive kinematiği için kritik parametre
        
        // GAZEBO SİMÜLASYON PARAMETRELERİ
        this->declare_parameter<std::string>("left_joint_name", "leftWheelJoint");
        this->declare_parameter<std::string>("right_joint_name", "rightWheelJoint");
        // NEDEN: URDF'deki joint isimleri ile eşleşmeli
        // KULLANIM: /joint_states mesajında doğru joint'leri bulmak için
        
        // ROS2 FRAME PARAMETRELERİ  
        this->declare_parameter<std::string>("base_frame", "base_footprint");
        this->declare_parameter<std::string>("odom_frame", "odom");
        publish_rate_ = this->declare_parameter<double>("publish_rate", 50.0);
        // NEDEN: ROS2 REP-105 standardına uyum (navigation stack uyumluluğu)
        // KULLANIM: TF transform ve odometry message header'ları için
        
        // Parametreleri oku
        encoder_resolution_ = this->get_parameter("encoder_resolution").as_double();
        wheel_radius_ = this->get_parameter("wheel_radius").as_double();
        wheel_separation_ = this->get_parameter("wheel_separation").as_double();
        left_joint_name_ = this->get_parameter("left_joint_name").as_string();
        right_joint_name_ = this->get_parameter("right_joint_name").as_string();
        base_frame_ = this->get_parameter("base_frame").as_string();
        odom_frame_ = this->get_parameter("odom_frame").as_string();
        
        // Encoder değişkenlerini initialize et
        left_wheel_position_ = 0.0;
        right_wheel_position_ = 0.0;
        left_wheel_velocity_ = 0.0;
        right_wheel_velocity_ = 0.0;
        left_encoder_ticks_ = 0;
        right_encoder_ticks_ = 0;
        
        // Odometry değişkenlerini initialize et
        robot_x_ = 0.0;
        robot_y_ = 0.0;
        robot_theta_ = 0.0;
        robot_vx_ = 0.0;
        robot_vy_ = 0.0;
        robot_vtheta_ = 0.0;
        
        // Önceki tekerlek pozisyonları (odometry hesabı için)
        prev_left_position_ = 0.0;
        prev_right_position_ = 0.0;
        
        // Zaman damgası
        last_time_ = this->now();
        
        // TF broadcaster kaldırıldı - odom->base_footprint TF'i EKF yayınlıyor
        
        // Subscriber: Joint states'i dinle
        joint_state_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 
            10,
            std::bind(&WheelEncoder::joint_state_callback, this, std::placeholders::_1)
        );
        
        // Publishers: Tekerlek verilerini yayınla
        
        // Sol tekerlek publishers
        left_wheel_velocity_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "wheel_encoder/left_wheel/velocity", 10);
        left_wheel_position_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "wheel_encoder/left_wheel/position", 10);
        left_encoder_ticks_pub_ = this->create_publisher<std_msgs::msg::Int32>(
            "wheel_encoder/left_wheel/ticks", 10);
            
        // Sağ tekerlek publishers
        right_wheel_velocity_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "wheel_encoder/right_wheel/velocity", 10);
        right_wheel_position_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "wheel_encoder/right_wheel/position", 10);
        right_encoder_ticks_pub_ = this->create_publisher<std_msgs::msg::Int32>(
            "wheel_encoder/right_wheel/ticks", 10);
            
        // Birleşik data publisher (her iki tekerlek için)
        wheels_data_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
            "wheel_encoder/wheels_velocity", 10);  // x: left, y: right, z: angular_diff
        wheels_position_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
            "wheel_encoder/wheels_position", 10);  // x: left, y: right, z: position_diff
            
        // Odometry publisher
        encoder_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "encoder_odometry", 10);
        
        // Timer: Düzenli olarak encoder verilerini yayınla (50 Hz)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),  // 50 Hz = 20ms
            std::bind(&WheelEncoder::publish_encoder_data, this)
        );
        
        RCLCPP_INFO(this->get_logger(), "Wheel Encoder Node initialized");
        RCLCPP_INFO(this->get_logger(), "Encoder resolution: %.0f PPR", encoder_resolution_);
        RCLCPP_INFO(this->get_logger(), "Wheel radius: %.3f m", wheel_radius_);
        RCLCPP_INFO(this->get_logger(), "Wheel separation: %.3f m", wheel_separation_);
        RCLCPP_INFO(this->get_logger(), "Left joint: %s, Right joint: %s", 
                    left_joint_name_.c_str(), right_joint_name_.c_str());
        RCLCPP_INFO(this->get_logger(), "Frames - Base: %s, Odom: %s", 
                    base_frame_.c_str(), odom_frame_.c_str());
        RCLCPP_INFO(this->get_logger(), "Subscribing to /joint_states topic...");
        RCLCPP_INFO(this->get_logger(), "Publishing encoder_odometry at 50 Hz...");
    }

private:
    /**
     * @brief Joint States Callback - Gazebo'dan gelen tekerlek verilerini işler
     * 
     * Bu kritik callback fonksiyonu aşağıdaki işlemleri gerçekleştirir:
     * 
     * VERİ KAYNAĞI:
     * =============
     * - Gazebo simülasyonu /joint_states topic'i üzerinden tekerlek verilerini gönderir
     * - Bu veriler Gazebo'nun physics engine'inden gerçek zamanlı gelir
     * - msg->name[]: Joint isim listesi (leftWheelJoint, rightWheelJoint, trayJoint, vb.)
     * - msg->position[]: Joint pozisyonları radyan cinsinden (kümülatif)
     * - msg->velocity[]: Joint hızları radyan/saniye cinsinden (anlık)
     * 
     * VERİ İşLEME ALGORİTMASI:
     * =======================
     * 1. std::find() ile joint isimlerini arar (O(n) kompleksitesi)
     * 2. std::distance() ile array indeksini bulur
     * 3. Bounds checking yapar (array overflow koruması)
     * 4. Raw encoder data'yı class member'lara kopyalar
     * 5. Encoder tick sayısını hesaplar: ticks = (position * resolution) / (2π)
     * 
     * GÜVENLİK KONTROLLERİ:
     * ===================
     * - Joint isim eşleşmesi kontrolü (robot.urdf ile consistency)
     * - Array bounds checking (segmentation fault koruması) 
     * - Index validation (msg->position.size() kontrolü)
     * 
     * PERFORMANS OPTİMİZASYONU:
     * ========================
     * - Single-pass search (her joint için ayrı arama)
     * - Direct memory access (pointer indirection minimize)
     * - No dynamic allocation (real-time constraints)
     * 
     * @param msg Gazebo'dan gelen joint_states mesajı (sensor_msgs::JointState)
     * @note Bu callback 1000Hz'e kadar çağrılabilir (Gazebo physics rate'e bağlı)
     */
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // DEBUG: Joint states callback çağrıldı
        static int callback_counter = 0;
        if (++callback_counter % 25 == 0) {  // Her 0.5 saniyede bir log (50Hz'de)
            RCLCPP_DEBUG(this->get_logger(), 
                       "Joint states callback called %d times. Available joints:", callback_counter);
            for (const auto& name : msg->name) {
                RCLCPP_DEBUG(this->get_logger(), "  - %s", name.c_str());
            }
            RCLCPP_DEBUG(this->get_logger(), "Looking for: left='%s', right='%s'", 
                       left_joint_name_.c_str(), right_joint_name_.c_str());
            RCLCPP_DEBUG(this->get_logger(), "Current wheel positions: Left=%.3f rad, Right=%.3f rad", 
                       left_wheel_position_, right_wheel_position_);
            RCLCPP_DEBUG(this->get_logger(), "Current wheel velocities: Left=%.3f rad/s, Right=%.3f rad/s", 
                       left_wheel_velocity_, right_wheel_velocity_);
        }
        
        // =================================================================
        // SOL TEKERLEK VERİ ÇIKARMA - leftWheelJoint processing
        // =================================================================
        
        auto left_it = std::find(msg->name.begin(), msg->name.end(), left_joint_name_);
        // NEDEN std::find(): O(n) linear search, ancak joint sayısı az olduğundan acceptable
        // ALTERNATİF: std::unordered_map kullanılabilir ama memory overhead var
        
        if (left_it != msg->name.end()) {
            size_t left_index = std::distance(msg->name.begin(), left_it);
            // NEDEN std::distance(): Iterator aritmeği ile indeks hesaplama
            
            // POZİSYON VERİSİ İŞLEME
            if (left_index < msg->position.size()) {
                // NEDEN bounds check: Array overflow koruması (segfault prevention)
                
                left_wheel_position_ = msg->position[left_index];
                // Değer: Radyan cinsinden kümülatif pozisyon (-∞ to +∞)
                // Kaynak: Gazebo physics simulation continuous rotation
                
                // ENCODER TICK HESAPLAMA FORMULÜ:
                // ticks = (angular_position_rad * encoder_resolution) / (2π)
                // Neden: 1 tam tur (2π radyan) = encoder_resolution ticks
                left_encoder_ticks_ = static_cast<int32_t>(
                    left_wheel_position_ * encoder_resolution_ / (2.0 * M_PI)
                );
                // static_cast: Double'dan int32'ye güvenli dönüşüm
            }
            
            // HIZ VERİSİ İŞLEME
            if (left_index < msg->velocity.size()) {
                // NEDEN ayrı bounds check: position ve velocity array boyutları farklı olabilir
                
                left_wheel_velocity_ = msg->velocity[left_index];
                // Değer: Radyan/saniye cinsinden anlık açısal hız
                // Kaynak: Gazebo physics engine kinematic calculation
            }
        } else {
            // DEBUG: Sol tekerlek joint'i bulunamadı
            static bool left_warning_shown = false;
            if (!left_warning_shown) {
                RCLCPP_WARN(this->get_logger(), "Left wheel joint '%s' not found in /joint_states!", 
                           left_joint_name_.c_str());
                left_warning_shown = true;
            }
        }
        
        // =================================================================
        // SAĞ TEKERLEK VERİ ÇIKARMA - rightWheelJoint processing
        // =================================================================
        
        auto right_it = std::find(msg->name.begin(), msg->name.end(), right_joint_name_);
        // AYNI ALGİORMA: Sol tekerlek ile aynı işlem adımları
        
        if (right_it != msg->name.end()) {
            size_t right_index = std::distance(msg->name.begin(), right_it);
            
            // SAĞ TEKERLEK POZİSYON İŞLEME
            if (right_index < msg->position.size()) {
                right_wheel_position_ = msg->position[right_index];
                // Differential drive: Sağ tekerlek bağımsız hareket eder
                
                // ENCODER TICK HESAPLAMA (SAĞ)
                right_encoder_ticks_ = static_cast<int32_t>(
                    right_wheel_position_ * encoder_resolution_ / (2.0 * M_PI)
                );
                // FARK: Sağ tekerlek pozitif yönde döndüğünde robot sağa döner
            }
            
            // SAĞ TEKERLEK HIZ İŞLEME
            if (right_index < msg->velocity.size()) {
                right_wheel_velocity_ = msg->velocity[right_index];
                // Differential kinematics: v_right - v_left = angular velocity
            }
        } else {
            // DEBUG: Sağ tekerlek joint'i bulunamadı
            static bool right_warning_shown = false;
            if (!right_warning_shown) {
                RCLCPP_WARN(this->get_logger(), "Right wheel joint '%s' not found in /joint_states!", 
                           right_joint_name_.c_str());
                right_warning_shown = true;
            }
        }
        
        // VERİ TUTARLILIK KONTROLÜ (OPTIONAL DEBUG)
        // Bu kod production'da disable edilebilir
        #ifdef DEBUG_ENCODER_DATA
        if (std::abs(left_wheel_velocity_) > 50.0 || std::abs(right_wheel_velocity_) > 50.0) {
            RCLCPP_WARN(this->get_logger(), "Abnormal wheel velocity detected: L=%.2f R=%.2f", 
                       left_wheel_velocity_, right_wheel_velocity_);
        }
        #endif

        // Odometriyi ölçüm zaman damgasıyla HER joint_states mesajında hesapla.
        // (Timer tabanlı hesap: mesaj/timer faz kayması → hız sıçramaları, yanlış stamp.)
        rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());
        if (stamp.nanoseconds() == 0) {
            stamp = this->now();
        }
        calculate_and_publish_odometry(stamp);
    }
    
    /**
     * @brief Publisher Timer Callback - Tüm encoder ve odometry verilerini yayınlar
     * 
     * Bu ana fonksiyon 50Hz frekansta çağrılır ve aşağıdaki kritik görevleri yerine getirir:
     * 
     * İŞLEM SİRASI VE NEDENİ:
     * =========================
     * 1. Individual wheel data publishing (debug ve monitoring için)
     * 2. Combined wheel data publishing (differential analysis için)
     * 3. Odometry calculation and publishing (navigation için)
     * 4. TF broadcasting (ROS2 ecosystem integration)
     * 5. Debug logging (development ve troubleshooting)
     * 
     * TOPIC YAYIN STRATEJİSİ:
     * ========================
     * - Her tekerlek için ayrı topic'ler: Granular monitoring
     * - Birleşik topic'ler: System-level analysis 
     * - Vector3 format: Compact data representation (x=left, y=right, z=diff)
     * 
     * PERFORMANCE CONSİDERATİONS:
     * =============================
     * - Message allocation: Auto variables (stack allocation)
     * - Publisher reuse: Class member publishers (no dynamic creation)
     * - Batch publishing: Tüm mesajlar tek döngüde gönderilir
     * 
     * REAL-TIME GARANİLERİ:
     * =======================
     * - Fixed execution time: No dynamic allocation
     * - Deterministic flow: No conditional branches in main path
     * - Memory bounded: Stack-only variables
     * 
     * @note Bu fonksiyon 50Hz'de çalışır (20ms cycle time)
     * @warning Doğrudan main thread'de çalışır, blocking operations yasak
     */
    void publish_encoder_data()
    {
        // =====================================================================
        // SOL TEKERLEK DATA YAYINLAMA - Individual wheel monitoring
        // =====================================================================
        
        // SOL TEKERLEK AÇISAL HIZ (rad/s)
        auto left_velocity_msg = std_msgs::msg::Float64();
        left_velocity_msg.data = left_wheel_velocity_;
        left_wheel_velocity_pub_->publish(left_velocity_msg);
        // KULLANIM: Motor control feedback, velocity profiling
        // DEĞER ARALIĞI: Typically [-50, +50] rad/s for mobile robots
        
        // SOL TEKERLEK KÜMÜLATİF POZİSYON (rad)
        auto left_position_msg = std_msgs::msg::Float64();
        left_position_msg.data = left_wheel_position_;
        left_wheel_position_pub_->publish(left_position_msg);
        // KULLANIM: Dead reckoning, position tracking
        // ÖZELLİK: Kümülatif değer, sıfırlanmaz (accumulated rotation)
        
        // SOL ENCODER TICK SAYISI (pulses)
        auto left_ticks_msg = std_msgs::msg::Int32();
        left_ticks_msg.data = left_encoder_ticks_;
        left_encoder_ticks_pub_->publish(left_ticks_msg);
        // KULLANIM: Low-level motor control, calibration
        // ÇÖZÜNÜRLÜK: 4096 PPR = 0.088° per tick
        
        // =====================================================================
        // SAĞ TEKERLEK DATA YAYINLAMA - Symmetric processing
        // =====================================================================
        
        // SAĞ TEKERLEK AÇISAL HIZ (rad/s)
        auto right_velocity_msg = std_msgs::msg::Float64();
        right_velocity_msg.data = right_wheel_velocity_;
        right_wheel_velocity_pub_->publish(right_velocity_msg);
        // DIFFERENTIAL DRIVE: right_velocity - left_velocity = turning rate
        
        // SAĞ TEKERLEK KÜMÜLATİF POZİSYON (rad) 
        auto right_position_msg = std_msgs::msg::Float64();
        right_position_msg.data = right_wheel_position_;
        right_wheel_position_pub_->publish(right_position_msg);
        // ASYMİETRİ: Sağ-sol pozisyon farkı robot'un heading angle'ını belirler
        
        // SAĞ ENCODER TICK SAYISI (pulses)
        auto right_ticks_msg = std_msgs::msg::Int32();
        right_ticks_msg.data = right_encoder_ticks_;
        right_encoder_ticks_pub_->publish(right_ticks_msg);
        // EŞ ZAMANLI: Sol ile aynı anda okunur (synchronous measurement)
        
        // =====================================================================
        // BİRLEŞİK TEKERLEK ANALIİZİ - Differential drive analysis
        // =====================================================================
        
        // TEKERLEK HIZ ANALIİZİ (Vector3 format)
        auto wheels_velocity_msg = geometry_msgs::msg::Vector3();
        wheels_velocity_msg.x = left_wheel_velocity_;   
        // X-AXIS: Sol tekerlek hızı - pozitif = İLERI hareket
        
        wheels_velocity_msg.y = right_wheel_velocity_;  
        // Y-AXIS: Sağ tekerlek hızı - pozitif = İLERI hareket
        
        wheels_velocity_msg.z = left_wheel_velocity_ - right_wheel_velocity_;  
        // Z-AXIS: Velocity difference - KRITIK differential drive parameter
        // Pozitif z: Sol > Sağ = Robot sola döner
        // Negatif z: Sağ > Sol = Robot sağa döner
        // Sıfır z: Düz hareket
        wheels_data_pub_->publish(wheels_velocity_msg);
        // KULLANIM: Control algorithms, motion analysis
        
        // TEKERLEK POZİSYON ANALIİZİ (Vector3 format)
        auto wheels_position_msg = geometry_msgs::msg::Vector3();
        wheels_position_msg.x = left_wheel_position_;   
        // X-AXIS: Sol tekerlek toplam rotasyon (rad)
        
        wheels_position_msg.y = right_wheel_position_;  
        // Y-AXIS: Sağ tekerlek toplam rotasyon (rad)
        
        wheels_position_msg.z = left_wheel_position_ - right_wheel_position_;  
        // Z-AXIS: Position difference - robot'un toplam dönüş ölçüsü
        // Bu değer robot'un başlangıçtan beri ne kadar döndüğünü gösterir
        wheels_position_pub_->publish(wheels_position_msg);
        // KULLANIM: Path tracking, heading estimation
        
        // =====================================================================
        // ODOMETRY HESAPLAMA VE YAYIN - Navigation core functionality
        // =====================================================================
        // Bu kritik fonksiyon:
        // 1. Encoder data'dan robot pozisyonu hesaplar
        // 2. /encoder_odometry topic'ine nav_msgs::Odometry yayınlar
        // 3. TF transform (odom->base_footprint) broadcast eder
        // 4. ROS2 navigation stack ile uyumlu format sağlar
        
        // Debug log (her 2 saniyede bir)
        static int counter = 0;
        if (++counter >= 100) {  // 50 Hz * 2 sec = 100
            counter = 0;
            RCLCPP_DEBUG(this->get_logger(), 
                        "Left: %.3f rad/s, %.3f rad, %d ticks | Right: %.3f rad/s, %.3f rad, %d ticks",
                        left_wheel_velocity_, left_wheel_position_, left_encoder_ticks_,
                        right_wheel_velocity_, right_wheel_position_, right_encoder_ticks_);
        }
    }
    
    /**
     * @brief Differential drive odometry hesapla ve yayınla
     */
    void calculate_and_publish_odometry(const rclcpp::Time & current_time)
    {
        // Şimdiki zamanı al
        // İlk ölçüm: referans al, sıçrama üretme (tekerlek pozisyonu sıfır olmayabilir)
        if (!odom_initialized_) {
            prev_left_position_ = left_wheel_position_;
            prev_right_position_ = right_wheel_position_;
            last_time_ = current_time;
            odom_initialized_ = true;
            return;
        }
        double dt = (current_time - last_time_).seconds();
        
        // Çok kısa zaman aralıklarında hesap yapma (ilk çalıştırmada dt=0 olabilir)
        // Yayını publish_rate ile sınırla. joint_states ~250 Hz geliyor; her mesajda
        // yayın yapınca arkadaki Python node'ları ve EKF'ler boşuna yükleniyordu.
        // Mutlak tekerlek açısından fark alındığı için ara mesajları atlamak bilgi
        // kaybettirmiyor, hız da daha uzun pencerede daha az gürültülü çıkıyor.
        if (dt < 1.0 / publish_rate_) {
            return;
        }
        
        // Tekerlek pozisyon değişimini hesapla (delta_position)
        double delta_left = left_wheel_position_ - prev_left_position_;
        double delta_right = right_wheel_position_ - prev_right_position_;
        
        // Tekerlek linear hareket mesafesini hesapla (s = r * theta)
        double left_distance = delta_left * wheel_radius_;
        double right_distance = delta_right * wheel_radius_;
        
        // Robot'un ortalama linear hızını hesapla
        double distance_center = (left_distance + right_distance) / 2.0;
        
        // Robot'un açısal hareket miktarını hesapla (differential drive kinematics)
        double delta_theta = (right_distance - left_distance) / wheel_separation_;
        
        // Robot'un pozisyonunu güncelle (numerical integration)
        robot_x_ += distance_center * cos(robot_theta_ + delta_theta / 2.0);
        robot_y_ += distance_center * sin(robot_theta_ + delta_theta / 2.0);
        robot_theta_ += delta_theta;
        
        // Açıyı [-pi, pi] aralığında normalize et
        robot_theta_ = atan2(sin(robot_theta_), cos(robot_theta_));
        
        // Robot hızlarını hesapla (v = distance / time)
        robot_vx_ = distance_center / dt;  // Linear velocity
        robot_vy_ = 0.0;                   // Differential drive - yan hareket yok
        robot_vtheta_ = delta_theta / dt;  // Angular velocity
        
        // Odometry mesajını oluştur
        auto odom_msg = nav_msgs::msg::Odometry();
        
        // Header bilgileri
        odom_msg.header.stamp = current_time;
        odom_msg.header.frame_id = odom_frame_;
        odom_msg.child_frame_id = base_frame_;
        
        // Position bilgileri (x, y, z)
        odom_msg.pose.pose.position.x = robot_x_;
        odom_msg.pose.pose.position.y = robot_y_;
        odom_msg.pose.pose.position.z = 0.0;
        
        // Orientation bilgileri (quaternion)
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, robot_theta_);
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();
        
        // Velocity bilgileri
        odom_msg.twist.twist.linear.x = robot_vx_;
        odom_msg.twist.twist.linear.y = robot_vy_;
        odom_msg.twist.twist.linear.z = 0.0;
        odom_msg.twist.twist.angular.x = 0.0;
        odom_msg.twist.twist.angular.y = 0.0;
        odom_msg.twist.twist.angular.z = robot_vtheta_;
        
        // Covariance matrisleri (encoder tabanlı odometry için tahmin)
        // Pose covariance - diagonal terms (uncertainty in x, y, theta)
        // Pozisyon: dead-reckoning — sınırsız büyüyen hata, EKF bunu KULLANMAZ
        odom_msg.pose.covariance[0] = 1e3;
        odom_msg.pose.covariance[7] = 1e3;
        odom_msg.pose.covariance[35] = 1e3;
        // Hız: hıza bağlı belirsizlik (çap toleransı, zemin, yük değişimi)
        //   σ_vx   = 0.005 + 0.02·|vx|            [m/s]
        //   σ_vyaw = 0.005 + 0.05·|ω| + 0.02·|vx| [rad/s]  (dönüşte tekerlek kayması)
        const double s_vx = 0.005 + 0.02 * std::abs(robot_vx_);
        const double s_w = 0.005 + 0.05 * std::abs(robot_vtheta_) + 0.02 * std::abs(robot_vx_);
        odom_msg.twist.covariance[0] = s_vx * s_vx;
        odom_msg.twist.covariance[7] = 1e-4;     // vy: diff-drive kısıtı (lateral ≈ 0)
        odom_msg.twist.covariance[14] = 1e3;
        odom_msg.twist.covariance[21] = 1e3;
        odom_msg.twist.covariance[28] = 1e3;
        odom_msg.twist.covariance[35] = s_w * s_w;
        
        // Odometry mesajını yayınla
        encoder_odom_pub_->publish(odom_msg);
        
        // Önceki değerleri güncelle
        prev_left_position_ = left_wheel_position_;
        prev_right_position_ = right_wheel_position_;
        last_time_ = current_time;
        
        // Debug log (her 5 saniyede bir)
        static int odom_counter = 0;
        if (++odom_counter >= 250) {  // 50 Hz * 5 sec = 250
            odom_counter = 0;
            RCLCPP_INFO(this->get_logger(), 
                       "Encoder Odometry - Pos: [%.3f, %.3f, %.3f°] | Vel: [%.3f m/s, %.3f rad/s]",
                       robot_x_, robot_y_, robot_theta_ * 180.0 / M_PI,
                       robot_vx_, robot_vtheta_);
        }
    }
    
    // ROS2 Communication
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
    
    // Individual wheel publishers
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_wheel_velocity_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_wheel_position_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr left_encoder_ticks_pub_;
    
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_wheel_velocity_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_wheel_position_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr right_encoder_ticks_pub_;
    
    // Combined data publishers
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr wheels_data_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr wheels_position_pub_;
    
    // Odometry publisher
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr encoder_odom_pub_;
    
    // tf_broadcaster kaldırıldı - EKF yayınlıyor
    
    rclcpp::TimerBase::SharedPtr timer_;
    
    // Parameters
    double encoder_resolution_;  // Pulses per revolution
    double wheel_radius_;        // Tekerlek yarıçapı (m) - 0.135m (270mm diameter)
    double wheel_separation_;    // Tekerlek arası mesafe (m) - 0.66247m
    std::string left_joint_name_;
    std::string right_joint_name_;
    std::string base_frame_;     // base_footprint
    std::string odom_frame_;     // odom
    
    // Encoder Data
    double left_wheel_position_;   // Sol tekerlek açısal pozisyonu (rad)
    double right_wheel_position_;  // Sağ tekerlek açısal pozisyonu (rad)
    double left_wheel_velocity_;   // Sol tekerlek açısal hızı (rad/s)
    double right_wheel_velocity_;  // Sağ tekerlek açısal hızı (rad/s)
    int32_t left_encoder_ticks_;   // Sol encoder tick sayısı
    int32_t right_encoder_ticks_;  // Sağ encoder tick sayısı
    
    // Odometry Data
    double robot_x_;             // Robot X pozisyonu (m)
    double robot_y_;             // Robot Y pozisyonu (m) 
    double robot_theta_;         // Robot açısal pozisyonu (rad)
    double robot_vx_;            // Robot linear hızı (m/s)
    double robot_vy_;            // Robot lateral hızı (m/s) - diff drive için 0
    double robot_vtheta_;        // Robot açısal hızı (rad/s)
    
    // Previous wheel positions for odometry calculation
    double prev_left_position_;  // Önceki sol tekerlek pozisyonu
    double prev_right_position_; // Önceki sağ tekerlek pozisyonu
    
    // Time management
    rclcpp::Time last_time_;     // Son hesaplama zamanı (ölçüm stamp'i)
    bool odom_initialized_{false};
    double publish_rate_{50.0};  // Hz, odometri yayın sınırı
};

// Bileşen olarak kayıtlı (bkz. marker_localizer_node.cpp); yürütülebiliri CMake üretiyor.
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(WheelEncoder)
