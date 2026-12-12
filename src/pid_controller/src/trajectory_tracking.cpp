#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

using namespace std;
using Horloge = chrono::steady_clock;

class TrajectoryTracking : public rclcpp::Node {
    // Pose mesuree et pose de depart (metres, radians).
    double x=0, y=0, theta=0, x0=0, y0=0, theta0=0;
    const double pi=3.141592653589793;
    const double V=0.08, R=0.5;
    const double kx=1.0, ky=4.0, kt=4.0;
    bool odom_ok=false, scan_ok=false, obstacle=true;
    bool started=false, fini=false;
    Horloge::time_point odom_time, scan_time, depart;
    string forme;
    ofstream csv;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan;
    rclcpp::TimerBase::SharedPtr timer;

    // Ramener un angle entre -pi et pi.
    double angle(double a) { return atan2(sin(a), cos(a)); }

    // Envoyer les vitesses lineaire et angulaire.
    void envoyer(double v, double w) {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x=v;
        cmd.angular.z=w;
        pub->publish(cmd);
    }

    // Lire la position et convertir le quaternion en angle.
    void lire_odom(const nav_msgs::msg::Odometry &m) {
        x=m.pose.pose.position.x;
        y=m.pose.pose.position.y;
        auto q=m.pose.pose.orientation;
        theta=atan2(2*(q.w*q.z+q.x*q.y),
                    1-2*(q.y*q.y+q.z*q.z));
        odom_ok=isfinite(x)&&isfinite(y)&&isfinite(theta);
        odom_time=Horloge::now();
    }

    // Surveiller le secteur avant du LiDAR (+/- 45 degres).
    void lire_scan(const sensor_msgs::msg::LaserScan &m) {
        obstacle=false;
        scan_ok=false;
        for (size_t i=0; i<m.ranges.size(); ++i) {
            double a=angle(m.angle_min+i*m.angle_increment);
            if (abs(a)>pi/4) continue;
            double d=m.ranges[i];
            if (isfinite(d) && d>=m.range_min && d<=m.range_max) {
                scan_ok=true;
                if (d<0.30) obstacle=true;
            } else if (isinf(d) && d>0) {
                scan_ok=true;
            } else if (isfinite(d) && d<m.range_min) {
                obstacle=true;
            }
        }
        scan_time=Horloge::now();
    }

    // Calcul de la reference dans le repere initial du robot.
    void reference(double t, double &X, double &Y, double &a,
                   double &vr, double &wr, double &T) {
        if (forme=="ligne") {
            X=V*t; Y=0; a=0;
            vr=V; wr=0; T=1.0/V;
        } else if (forme=="cercle") {
            double W=V/R;
            X=R*sin(W*t); Y=R*(1-cos(W*t));
            a=W*t; vr=V; wr=W; T=2*pi/W;
        } else {
            // Huit parametrique : calcul des derivees.
            const double A=0.5, B=0.25, b=0.06;
            double u=A*sin(b*t), z=B*sin(2*b*t);
            double dx=A*b*cos(b*t), dy=2*B*b*cos(2*b*t);
            double ddx=-A*b*b*sin(b*t);
            double ddy=-4*B*b*b*sin(2*b*t);
            // Aligner la tangente initiale sur le robot.
            double alpha=atan2(2*B,A);
            X=u*cos(alpha)+z*sin(alpha);
            Y=-u*sin(alpha)+z*cos(alpha);
            a=atan2(dy,dx)-alpha;
            vr=hypot(dx,dy);
            wr=(dx*ddy-dy*ddx)/(dx*dx+dy*dy);
            T=2*pi/b;
        }
    }

    void arreter(const char *raison) {
        envoyer(0,0);
        fini=true;
        csv.flush();
        RCLCPP_INFO(get_logger(), "%s", raison);
    }

    // Boucle de commande : une execution toutes les 50 ms.
    void commande() {
        if (fini) { envoyer(0,0); return; }
        auto maintenant=Horloge::now();
        // Arret definitif si les capteurs sont perdus en mouvement.
        bool capteurs=odom_ok && scan_ok &&
            chrono::duration<double>(maintenant-odom_time).count()<0.5 &&
            chrono::duration<double>(maintenant-scan_time).count()<0.5;
        if (!capteurs || obstacle) {
            if (started) arreter("Arret de securite");
            else envoyer(0,0);
            return;
        }
        if (!started) {
            x0=x; y0=y; theta0=theta;
            depart=maintenant;
            started=true;
        }

        // Temps reel ecoule depuis le depart.
        double t=chrono::duration<double>(maintenant-depart).count();
        double X,Y,a,vr,wr,T;
        reference(t,X,Y,a,vr,wr,T);
        if (t>=T) { arreter("Trajectoire terminee"); return; }

        // Transformer la reference vers le repere odometrique.
        double xr=x0+X*cos(theta0)-Y*sin(theta0);
        double yr=y0+X*sin(theta0)+Y*cos(theta0);
        double tr=angle(theta0+a);

        // Erreurs exprimees dans le repere du robot.
        double ex=cos(theta)*(xr-x)+sin(theta)*(yr-y);
        double ey=-sin(theta)*(xr-x)+cos(theta)*(yr-y);
        double et=angle(tr-theta);

        // Loi de commande non lineaire et limites de vitesse.
        double v=clamp(vr*cos(et)+kx*ex,0.0,0.10);
        double w=clamp(wr+vr*(ky*ey+kt*sin(et)),-0.5,0.5);
        envoyer(v,w);

        // Donnees pour tracer les courbes et calculer la RMSE.
        csv<<t<<","<<x<<","<<y<<","<<theta<<","<<xr<<","<<yr
           <<","<<tr<<","<<v<<","<<w<<","<<hypot(xr-x,yr-y)<<"\n";
        csv.flush();
    }

public:
    TrajectoryTracking():Node("trajectory_tracking") {
        forme=declare_parameter<string>("trajectoire","ligne");
        if (forme!="ligne" && forme!="cercle" && forme!="huit")
            throw invalid_argument("Choisir ligne, cercle ou huit");

        // Un fichier different pour chaque essai.
        string nom="resultats_"+forme+"_"+
            to_string(chrono::system_clock::now().time_since_epoch().count())+".csv";
        csv.open(nom);
        if (!csv) throw runtime_error("Impossible de creer le CSV");
        csv<<"t,x,y,theta,xr,yr,thetar,v,w,erreur\n";
        RCLCPP_INFO(get_logger(),"CSV : %s",nom.c_str());

        pub=create_publisher<geometry_msgs::msg::Twist>("/cmd_vel",10);
        odom=create_subscription<nav_msgs::msg::Odometry>(
            "/odom",rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::SharedPtr m){lire_odom(*m);});
        scan=create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::LaserScan::SharedPtr m){lire_scan(*m);});
        timer=create_wall_timer(chrono::milliseconds(50),
            [this](){commande();});
    }
};

int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(make_shared<TrajectoryTracking>());
    rclcpp::shutdown();
    return 0;
}
