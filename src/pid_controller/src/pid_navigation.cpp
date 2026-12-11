#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <sensor_msgs/msg/laser_scan.hpp>

// Navigation vers une position (x,y) dans le repère odom.
class PIDNavigation : public rclcpp::Node {
public:
    PIDNavigation() : Node("pid_navigation") {
        // Le paramètre reel choisit le type de message moteur.
        reel = declare_parameter("reel", false);
        if (reel) pub_reel = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        else pub_sim = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
        xc = declare_parameter("x", 2.0);
        yc = declare_parameter("y", 1.0);
        odom = create_subscription<nav_msgs::msg::Odometry>(
            "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::SharedPtr m) {
            x = m->pose.pose.position.x;
            y = m->pose.pose.position.y;
            // Transformer le quaternion en angle autour de Z.
            auto q = m->pose.pose.orientation;
            angle = std::atan2(2*(q.w*q.z + q.x*q.y),
                               1-2*(q.y*q.y + q.z*q.z));
            derniere_odom = std::chrono::steady_clock::now();
        });
        scan = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::SharedPtr m) {
            obstacle = false;
            bool mesure = false;
            // Examiner le secteur avant (environ +/- 20 degrés).
            for (size_t i = 0; i < m->ranges.size(); ++i) {
                double a = m->angle_min + i*m->angle_increment;
                if (std::abs(std::atan2(std::sin(a),std::cos(a))) > 0.35) continue;
                double d = m->ranges[i];
                if (std::isinf(d) && d > 0) mesure = true;
                if (std::isfinite(d) && d >= m->range_min && d <= m->range_max) {
                    mesure = true;
                    if (d < 0.30) obstacle = true;
                }
            }
            if (mesure) dernier_scan = std::chrono::steady_clock::now();
            else obstacle = true;
        });
        timer = create_wall_timer(std::chrono::milliseconds(50), [this]() { calculer(); });
    }
private:
    double x = 0, y = 0, angle = 0, xc = 0, yc = 0;
    double ancien_e = 0, ancienne_d = 0;
    bool obstacle = true, fini = false, premier = true;
    std::chrono::steady_clock::time_point dernier_scan{};
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan;

    void calculer() {
        // Arrêt si obstacle ou si les données des capteurs sont trop anciennes.
        auto t = std::chrono::steady_clock::now();
        if (fini || obstacle || t-derniere_odom > std::chrono::milliseconds(500)
            || t-dernier_scan > std::chrono::milliseconds(500)) {
            premier = true; envoyer(0,0); return;
        }
        double dx = xc-x, dy = yc-y;
        double d = std::hypot(dx,dy); // distance restante
        if (d < 0.10) {
            fini = true; envoyer(0,0);
            RCLCPP_INFO(get_logger(), "Cible atteinte"); return;
        }
        double e = std::atan2(dy,dx)-angle;
        e = std::atan2(std::sin(e),std::cos(e)); // erreur angulaire
        // Deux PD : rotation et distance (Ki = 0 dans le code original).
        double de = premier ? 0 : std::atan2(std::sin(e-ancien_e),std::cos(e-ancien_e))/0.05;
        double dd = premier ? 0 : (d-ancienne_d)/0.05;
        double w = 1.5*e + 0.2*de;
        double v = std::abs(e)<0.3 ? 0.5*d + 0.1*dd : 0;
        ancien_e = e; ancienne_d = d; premier = false;
        // Avancer lentement, sans marche arrière.
        envoyer(std::clamp(v,0.0,0.10), std::clamp(w,-0.5,0.5));
    }

    // En simulation : TwistStamped. Sur le robot réel : Twist.
    void envoyer(double v, double w) {
        geometry_msgs::msg::Twist msg;
        msg.linear.x = v;   // vitesse en m/s
        msg.angular.z = w;  // vitesse en rad/s
        if (reel) pub_reel->publish(msg);
        else {
            geometry_msgs::msg::TwistStamped m;
            m.header.stamp = now();
            m.header.frame_id = "base_link";
            m.twist = msg;
            pub_sim->publish(m);
        }
    }

    bool reel;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_reel;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_sim;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom;
    rclcpp::TimerBase::SharedPtr timer;
    std::chrono::steady_clock::time_point derniere_odom{};
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PIDNavigation>());
    rclcpp::shutdown();
    return 0;
}
