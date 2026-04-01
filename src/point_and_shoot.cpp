#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <math.h>
#include <queue>
#include <string.h>

#include <tp_ros/mvmt_en_cours.h>
#include <tp_ros/stop_point_and_shoot.h>

bool first = true;
int duration = 1;
double distance = 0, angle = 0;
double x_ref = 0, y_ref = 0, angle_ref = 0;
std::string etat = "";
bool stopaction = false, printmessagestop = true;

typedef struct {
    double x;
    double y;
} position;

std::queue<position> position_list;

typedef struct {
    double x;
    double y;
} point;

point toRepereRobot(double x,double y){
    
    x -= x_ref;
    y -= y_ref;

    double xr = x*cos(angle_ref) + y*sin(angle_ref);
    double yr = (-1)*x*sin(angle_ref) + y*cos(angle_ref);

    point p = {xr, yr};
    return p;
}

double bonInterval(double ang){
    while (ang > 2*M_PI)
    {
        ang -= 2*M_PI;
    }
    while (ang < 0)
    {
        ang += 2*M_PI;
    }
    return ang;
}

void calcul(){

    position current;
    current = position_list.front();

    double x, y, alphat;
    x = current.x;
    y = current.y;

    distance = sqrt(pow(x - x_ref,2) + pow(y - y_ref,2));

    if((x - x_ref) != 0){
        alphat = atan((y - y_ref)/(x - x_ref));
    }

    if((x - x_ref) < 0){
        alphat += M_PI;
    } else if(((x - x_ref) == 0) && ((y - y_ref) > 0)){
        alphat = M_PI/2;
    } else if(((x - x_ref) == 0) && ((y - y_ref) < 0)){
        alphat = (-1)*M_PI/2;
    }

    alphat = bonInterval(alphat);
    angle_ref = bonInterval(angle_ref);

    angle = alphat - angle_ref;

    if(distance < 0.01){
        distance = 0;
        angle = 0;
    }
}

void callback(const geometry_msgs::PoseStamped& msg){

    position_list.push({msg.pose.position.x, msg.pose.position.y});

}

bool stop_point_and_shoot(tp_ros::stop_point_and_shoot::Request &req,tp_ros::stop_point_and_shoot::Response &res){
    stopaction = true;
    return true;
}

int main(int argc,char ** argv){

    ros::init(argc,argv,"point_and_shoot");

    ros::NodeHandle nh;
    ros::Publisher pub=nh.advertise<std_msgs::Float32>("/avancer",1000);
    ros::Publisher pub2=nh.advertise<std_msgs::Float32>("/tourner",1000);
    ros::Subscriber sub=nh.subscribe("/move_base_simple/goal",1000,&callback);
    ros::ServiceClient client = nh.serviceClient<tp_ros::mvmt_en_cours>("mvmt_en_cours");
    ros::ServiceServer serviceStop = nh.advertiseService("stop_point_and_shoot", stop_point_and_shoot);

    tp_ros::mvmt_en_cours srv;
    srv.request.duration = duration;


    ros::Rate loop_rate(1);
    int i =0;
    
    while(ros::ok()){
        std_msgs::Float32 msgd;
        std_msgs::Float32 msga;

        //ros::Duration(5.0).sleep();
        if(stopaction){
            if(printmessagestop){
                ROS_INFO_STREAM("Message de stop recue je suis point and shoot !!!!!!!!!");
                printmessagestop = false;
            }
            while(!position_list.empty()){
                position_list.pop();
            }
            stopaction = false;
        }

        if(client.call(srv)){
            if(strcmp(etat.c_str(),srv.response.etat.c_str()) != 0){
                etat = srv.response.etat;
                ROS_INFO_STREAM("Etat de bouger : "<<etat);
            }
            if((srv.response.bouger == 0) && (!position_list.empty())){
                printmessagestop = true;
                x_ref = srv.response.x;
                y_ref = srv.response.y;
                angle_ref = srv.response.angle;

                calcul();

                msgd.data = distance;
                msga.data = angle;
                
                pub2.publish(msga);
                ROS_INFO_STREAM("Angle envoyer !!!!! ");
                ros::Duration(1.0).sleep();
                pub.publish(msgd);
                ROS_INFO_STREAM("Distance envoyer !!!!! ");

                position_list.pop();
            }
        } else {
            ROS_INFO_STREAM("Aucune reponse recue");
        }
        
        i++;


        ros::spinOnce();
        loop_rate.sleep();
    }

}


