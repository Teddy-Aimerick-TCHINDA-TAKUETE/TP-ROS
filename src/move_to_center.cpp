#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <math.h>
#include <sensor_msgs/LaserScan.h>
#include <tp_ros/mvmt_en_cours.h>
#include <tp_ros/stop_bouger.h>
#include <tp_ros/stop_point_and_shoot.h>

int duration = 1;
double x_ref = 0, y_ref = 0, angle_ref = 0;
double x_last = 0, y_last = 0;
bool apasbouger = false;
bool atteint = false;
bool distancenull = false;
bool frist = true;
bool printdistance = true;
bool centre = false;
bool printcentre = true;
double incertitudedistance = 0.05;
double incertitudeposition = 0.05;

typedef struct {
    double x;
    double y;
} point;

point pr;
point po;

typedef struct {
    double devant;
    double derriere;
    double gauche;
    double droite;
} lesdistances;

lesdistances distances;

point toRepereOdom(double x,double y){
    double xo = x*cos(angle_ref) - y*sin(angle_ref);
    double yo = x*sin(angle_ref) + y*cos(angle_ref);
    xo += x_ref;
    yo += y_ref;

    point p = {xo, yo};
    return p;
}

void callback(const sensor_msgs::LaserScan& msg){
    distances.devant = msg.ranges[0];
    distances.derriere = msg.ranges[180];
    distances.gauche  = msg.ranges[90];
    distances.droite = msg.ranges[270];
    if((distances.devant > msg.range_max) || (distances.devant < (-1)*msg.range_max)){
        distances.devant = msg.range_max;
    }
    if((distances.derriere > msg.range_max) || (distances.derriere < (-1)*msg.range_max)){
        distances.derriere = msg.range_max;
    }
    if((distances.gauche > msg.range_max) || (distances.gauche < (-1)*msg.range_max)){
        distances.gauche = msg.range_max;
    }
    if((distances.droite > msg.range_max) || (distances.droite < (-1)*msg.range_max)){
        distances.droite = msg.range_max;
    }
}

point calcul(){
    point p = {0,0};
    double x = (distances.devant + distances.derriere)/2;
    double y = (distances.gauche + distances.droite)/2;
    double dx = distances.devant - distances.derriere;
    double dy = distances.gauche - distances.droite;

    if((abs(dx) > incertitudedistance) && dx >= 0){
        p.x = (x-distances.derriere);
    } else if((abs(dx) > incertitudedistance) && dx < 0){
        p.x = (-1)*(x-distances.devant);
    }
    if((abs(dy) > incertitudedistance) && dy >= 0){
        p.y = (y-distances.droite);
    } else if((abs(dy) > incertitudedistance) && dy < 0){
        p.y = (-1)*(y-distances.gauche);
    }
    return p;
}

int main(int argc,char ** argv){

    ros::init(argc,argv,"move_to_center");

    ros::NodeHandle nh;

    ros::Publisher pub=nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal",1000);
    ros::Subscriber sub=nh.subscribe("/scan",1000,&callback);
    ros::ServiceClient client = nh.serviceClient<tp_ros::mvmt_en_cours>("mvmt_en_cours");
    ros::ServiceClient clientSB = nh.serviceClient<tp_ros::stop_bouger>("stop_bouger");
    ros::ServiceClient clientSP = nh.serviceClient<tp_ros::stop_point_and_shoot>("stop_point_and_shoot");

    tp_ros::mvmt_en_cours srv;
    srv.request.duration = duration;

    tp_ros::stop_bouger srvSB;
    tp_ros::stop_point_and_shoot srvSP;

    ros::Rate loop_rate(2);
    
    while(ros::ok()){
        geometry_msgs::PoseStamped msg;

        if(client.call(srv)){
            distancenull = (distances.devant == 0) && (distances.derriere == 0) && (distances.gauche == 0) && (distances.droite == 0);
            if(distancenull){
                ROS_INFO_STREAM("Entrer ici !!!!");
                ROS_INFO_STREAM("Distance obstacle devant "<<distances.devant);
                ROS_INFO_STREAM("Distance obstacle derriere "<<distances.derriere);
                ROS_INFO_STREAM("Distance obstacle gauche "<<distances.gauche );
                ROS_INFO_STREAM("Distance obstacle droite "<<distances.droite);
            }
            if((srv.response.bouger == 0) && !distancenull){
                x_ref = srv.response.x;
                y_ref = srv.response.y;
                angle_ref = srv.response.angle;

                apasbouger = (abs(x_ref-x_last) < incertitudeposition) && (abs(y_ref-y_last) < incertitudeposition);
                atteint = (abs(x_ref-po.x) < incertitudeposition) && (abs(y_ref-po.y) < incertitudeposition);

                pr = calcul();

                if((abs(pr.x) < incertitudeposition) && (abs(pr.y) < incertitudeposition)){
                    clientSB.call(srvSB);
                    clientSP.call(srvSP);
                    centre = true;
                    if(printcentre){
                        ROS_INFO_STREAM("C'est bon centre atteind !!!!");
                        ROS_INFO_STREAM("Distance obstacle devant "<<distances.devant);
                        ROS_INFO_STREAM("Distance obstacle derriere "<<distances.derriere);
                        ROS_INFO_STREAM("Distance obstacle gauche "<<distances.gauche );
                        ROS_INFO_STREAM("Distance obstacle droite "<<distances.droite);
                        printcentre = false;
                    }
                    if(printdistance){
                        printdistance = false;
                    }
                } else {
                    if(centre){
                        apasbouger = false;
                        atteint = true;
                    }
                    centre = false;
                    printcentre = true;

                    if(frist){
                        apasbouger = false;
                        atteint = true;
                    }

                    if(!apasbouger && atteint){
                        pr = calcul();
                        po = toRepereOdom(pr.x,pr.y);

                        ROS_INFO_STREAM("Le point a atteindre dans le repere du robot est   :  "<<pr.x<<", "<<pr.y);
                        ROS_INFO_STREAM("Le point a atteindre dans le repere odom est       :  "<<po.x<<", "<<po.y);

                        msg.pose.position.x = po.x;
                        msg.pose.position.y = po.y;

                        pub.publish(msg);

                        x_last = x_ref;
                        y_last = y_ref;
                        frist = false;
                    }
                    
                    if(!apasbouger && !atteint){
                        ROS_INFO_STREAM("Envoie a nouveau du point a atteindre dans le repere odom est   :  "<<po.x<<", "<<po.y);
                        msg.pose.position.x = po.x;
                        msg.pose.position.y = po.y;
                        pub.publish(msg);

                        x_last = x_ref;
                        y_last = y_ref;
                    }

                }

            }
        } else {
            ROS_INFO_STREAM("Aucune reponse recue");
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

}