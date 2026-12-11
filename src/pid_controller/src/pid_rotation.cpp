#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <algorithm>
#include <cmath>
#include <chrono>

// Rotation relative : la consigne est mesurée depuis l'orientation initiale.
class PIDRotation : public rclcpp::Node {
public:
    PIDRotation() : Node("pid_rotation") {
        // Le paramètre reel choisit le type de message moteur.
        reel = declare_parameter("reel", false);
        if (reel) pub_reel = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        else pub_sim = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
        cible_deg = declare_parameter("angle_deg", 90.0);
        odom = create_subscription<nav_msgs::msg::Odometry>(
            "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::SharedPtr m) {
            // Transformer le quaternion en angle autour de Z.
            auto q = m->pose.pose.orientation;
            angle = std::atan2(2*(q.w*q.z + q.x*q.y),
                               1-2*(q.y*q.y + q.z*q.z));
            derniere_odom = std::chrono::steady_clock::now();
            if (!pret) {
                cible = angle + cible_deg * 3.141592653589793 / 180.0;
                pret = true;
            }
        });
        // Une commande toutes les 50 ms (20 Hz).
        timer = create_wall_timer(std::chrono::milliseconds(50), [this]() { calculer(); });
    }
private:
    double angle = 0, cible = 0, cible_deg = 90;
    double somme = 0, precedente = 0;
    bool pret = false, fini = false, premier = true;

    void calculer() {
        // Ne pas bouger sans mesure récente, ni après la fin du test.
        if (!pret || fini || std::chrono::steady_clock::now()-derniere_odom >
            std::chrono::milliseconds(500)) {
            premier = true; somme = 0; envoyer(0,0); return;
        }
        // Erreur ramenée entre -pi et pi.
        double e = std::atan2(std::sin(cible-angle), std::cos(cible-angle));
        if (std::abs(e) < 0.02) {
            fini = true; envoyer(0,0);
            RCLCPP_INFO(get_logger(), "Rotation terminee"); return;
        }
        // PID : P = erreur, I = somme, D = variation.
        const double Kp = 1.0, Ki = 0.0, Kd = 0.0, dt = 0.05;
        somme = std::clamp(somme + e*dt, -1.0, 1.0);
        double derivee = premier ? 0 : (e-precedente)/dt;
        double w = Kp*e + Ki*somme + Kd*derivee;
        precedente = e; premier = false;
        // Limiter la vitesse pour les premiers essais.
        envoyer(0, std::clamp(w, -0.5, 0.5));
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
    rclcpp::spin(std::make_shared<PIDRotation>());
    rclcpp::shutdown();
    return 0;
}
