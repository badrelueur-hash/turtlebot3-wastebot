#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <thread>
#include <memory>

using namespace std;
using Horloge = chrono::steady_clock;

class ObstacleAvoidance : public rclcpp::Node {
    const double pi = 3.141592653589793;
    double avant=0, gauche=0, droite=0, proche=0;
    bool scan_ok=false, tourner=false, panne=false, started=false;
    int sens=1;
    Horloge::time_point dernier_scan;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan;
    rclcpp::TimerBase::SharedPtr timer;

    // Lire les distances minimales dans les trois secteurs.
    void lire_scan(const sensor_msgs::msg::LaserScan &m) {
        avant=gauche=droite=proche=m.range_max;
        int na=0, ng=0, nd=0, nr=0;
        for (size_t i=0; i<m.ranges.size(); ++i) {
            double a=m.angle_min+i*m.angle_increment;
            a=atan2(sin(a),cos(a));
            double d=m.ranges[i];

            // Sur ce LiDAR, zero signifie une mesure invalide.
            if (isinf(d) && d>0) d=m.range_max;
            if (!isfinite(d) || d<=0 || d>m.range_max) continue;
            // Une distance positive tres courte reste dangereuse.
            ++nr;
            proche=min(proche,d);
            if (abs(a)<=pi/4) { avant=min(avant,d); ++na; }
            else if (a<=3*pi/4 && a>pi/4) {
                gauche=min(gauche,d); ++ng;
            } else if (a>=-3*pi/4 && a<-pi/4) {
                droite=min(droite,d); ++nd;
            }
        }
        // Exiger plusieurs mesures dans chaque secteur.
        scan_ok=na>=5 && ng>=5 && nd>=5 && nr>=30;
        dernier_scan=Horloge::now();
    }

    // Boucle de commande a 20 Hz.
    void commande() {
        // Arret si les mesures sont absentes ou trop anciennes.
        if (!scan_ok || chrono::duration<double>(
            Horloge::now()-dernier_scan).count()>0.5) {
            if (started) panne=true;
            envoyer(0,0);
            return;
        }
        if (panne) { envoyer(0,0); return; }

        // Ne pas tourner si un obstacle est trop proche du robot.
        if (proche<0.25) {
            panne=true;
            envoyer(0,0);
            RCLCPP_WARN(get_logger(),"Obstacle trop proche : arret");
            return;
        }

        // Choisir une direction et la conserver pendant le virage.
        if (!tourner && avant<0.40) {
            tourner=true;
            sens=(gauche>=droite)?1:-1;
        }
        // Reprendre la marche seulement si le passage est assez libre.
        if (tourner && avant>0.50) tourner=false;

        started=true;
        if (tourner) {
            envoyer(0, sens*0.35);
        } else {
            // Ralentir a l'approche d'un obstacle.
            double v=clamp(0.5*(avant-0.30),0.0,0.10);
            envoyer(v,0);
        }
    }

public:
    ObstacleAvoidance():Node("obstacle_avoidance") {
        pub=create_publisher<geometry_msgs::msg::Twist>("/cmd_vel",10);
        scan=create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::LaserScan::SharedPtr m){lire_scan(*m);});
        timer=create_wall_timer(chrono::milliseconds(50),
            [this](){commande();});
    }

    // Publier la vitesse lineaire et la vitesse angulaire.
    void envoyer(double v,double w) {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x=v;
        cmd.angular.z=w;
        pub->publish(cmd);
    }
};

// Intercepter Ctrl+C avant de fermer ROS2.
volatile std::sig_atomic_t continuer=1;
void interruption(int) { continuer=0; }

int main(int argc,char **argv) {
    rclcpp::init(argc,argv,rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT,interruption);
    std::signal(SIGTERM,interruption);
    auto node=make_shared<ObstacleAvoidance>();
    while (rclcpp::ok() && continuer) {
        rclcpp::spin_some(node);
        this_thread::sleep_for(chrono::milliseconds(10));
    }
    // Envoyer plusieurs commandes nulles avant la fermeture.
    for (int i=0;i<10;++i) {
        node->envoyer(0,0);
        this_thread::sleep_for(chrono::milliseconds(50));
    }
    rclcpp::shutdown();
    return 0;
}
