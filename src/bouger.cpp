#include <ros/ros.h>
#include <std_msgs/String.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include <math.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Float32.h>
#include <queue>
#include <iostream>
#include <sensor_msgs/LaserScan.h>
//#include <string.h>

#include <tp_ros/mvmt_en_cours.h>
#include <tp_ros/stop_bouger.h>

double x_ref,y_ref;
nav_msgs::Odometry global_msg;
int i =0;
std_msgs::Float32 distance;
std_msgs::Float32 angle;
bool firstcal = true, stopavancer = false, stopreculer = false, stoptourner = false, printscan = true, printmessagestop = true;
typedef  enum ActionType {AVANCER, TOURNER} actionType;

typedef struct Action{
    ActionType type;
    double valeur;
    int sens = 1;
}action;

std::queue<Action> action_list;

std::string etatLocal = "Rien";
int bouger = 0;
int tempspause ;
bool stopAction = false;

double bonInterval(double ang){
    while (ang > M_PI)
    {
        ang -= 2*M_PI;
    }
    while (ang < (-1)*M_PI)
    {
        ang += 2*M_PI;
    }
    return ang;
}


double angleCourant(const nav_msgs::Odometry& msg){

    tf::Quaternion q(msg.pose.pose.orientation.x,
        msg.pose.pose.orientation.y,
        msg.pose.pose.orientation.z,
        msg.pose.pose.orientation.w);
    
    tf::Matrix3x3 m(q);

    double roll, pitch, yaw;

    m.getRPY(roll, pitch, yaw);

    return yaw;
}

double distanceParcourue(const nav_msgs::Odometry& msg){

    double d,x,y;
    x = msg.pose.pose.position.x;
    y = msg.pose.pose.position.y;

    d = sqrt(pow(x_ref - x,2) + pow(y_ref - y,2));

    return d;

}

void afficher(){
    ROS_INFO_STREAM("Distance a parcourir : "<<distance.data);
    ROS_INFO_STREAM("Angle a atteindre : "<<angle.data);
}

void resetDepart(const nav_msgs::Odometry& msg){
    x_ref = msg.pose.pose.position.x;
    y_ref = msg.pose.pose.position.y;
}

bool notavance(){
    if(global_msg.twist.twist.linear.x > 0.01 || global_msg.twist.twist.linear.y > 0.01 || global_msg.twist.twist.linear.z > 0.01){
        return false;
    } else if(global_msg.twist.twist.angular.x > 0.01 || global_msg.twist.twist.angular.y > 0.01 || global_msg.twist.twist.angular.z > 0.01){
        return false;
    }
    return true;
}

void callback(const nav_msgs::Odometry& msg){
    if(i==0){
        x_ref = msg.pose.pose.position.x;
        y_ref = msg.pose.pose.position.y;
    }
    double position,x,y;
    x = msg.pose.pose.position.x;
    y = msg.pose.pose.position.y;

    global_msg = msg;
    
    i++;

}

void callback2(const std_msgs::Float32& msg){
    if(msg.data < 0){
        action_list.push({AVANCER, msg.data, -1});
    } else {
        action_list.push({AVANCER, msg.data, 1});
    }
    ROS_INFO_STREAM("Distance enregister !!!!! "<<msg.data);
}

void callback3(const std_msgs::Float32& msg){
    action_list.push({TOURNER, msg.data, 1});
    ROS_INFO_STREAM("Angle enregistrer !!!!! "<<msg.data);
}

action calculangle(action current){
    angle.data = angleCourant(global_msg);
    double tempangle = angle.data;
    double courantangle = angle.data;

    angle.data += current.valeur;
    if((abs(courantangle) <= 0.1)){
        tempangle = M_PI;
    } else{
        tempangle += M_PI;
    }

    angle.data = bonInterval(angle.data);
    tempangle = bonInterval(tempangle);

    if((tempangle < angle.data) || ((angle.data < 0) && (abs(courantangle) <= 0.1)) ){
        current = {TOURNER, angle.data, -1};
    } else {
        current = {TOURNER, angle.data, 1};
    }
    return current;
}

void callback4(const sensor_msgs::LaserScan& msg){
    if(printscan){
        // ROS_INFO_STREAM("Start angle of the scan "<<msg.angle_min);
        // ROS_INFO_STREAM("End angle of the scan "<<(msg.angle_max/M_PI)<<"*PI");
        // ROS_INFO_STREAM("Angular distance between measurements "<<(msg.angle_increment/M_PI)<<"*PI");
        // ROS_INFO_STREAM("Minimum range valuer "<<msg.range_min);
        // ROS_INFO_STREAM("Maximum range valeur "<<msg.range_max);
        // ROS_INFO_STREAM("Range data size "<<msg.ranges.size());
        ROS_INFO_STREAM("Distance obstacle devant "<<msg.ranges[0]);
        ROS_INFO_STREAM("Distance obstacle derriere "<<msg.ranges[180]);
        ROS_INFO_STREAM("Distance obstacle gauche "<<msg.ranges[90]);
        ROS_INFO_STREAM("Distance obstacle droite "<<msg.ranges[270]);
        printscan = false;
    }
    stopavancer = false;
    stopreculer = false;
    // devant
    for(int i = 0; i<26; i++){
        if(msg.ranges[i] < 0.3){
            stopavancer = true;
        }
    }
    for(int i = 335; i<360; i++){
        if(msg.ranges[i] < 0.3){
            stopavancer = true;
        }
    }
    // derriere
    for(int i = 155; i<206; i++){
        if(msg.ranges[i] < 0.3){
            stopreculer = true;
        }
    }
    // // gauche
    // for(int i = 65; i<116; i++){
    //     if(msg.ranges[i] < 0.3){
    //         stopavancer = true;
    //     }
    // }
    // // droite
    // for(int i = 245; i<296; i++){
    //     if(msg.ranges[i] < 0.3){
    //         stopavancer = true;
    //     }
    // }
}

bool mvmt_en_cours(tp_ros::mvmt_en_cours::Request &req,tp_ros::mvmt_en_cours::Response &res){
    tempspause = req.duration;
    res.etat = etatLocal;
    res.bouger = bouger;
    res.x = global_msg.pose.pose.position.x;
    res.y = global_msg.pose.pose.position.y;
    res.angle = angleCourant(global_msg);
    return true;
}

bool stop_bouger(tp_ros::stop_bouger::Request &req,tp_ros::stop_bouger::Response &res){
    stopAction = true;
    return true;
}

int main(int argc,char ** argv){
    ros::init(argc,argv,"bouger");
    ros::NodeHandle nh;
    ros::Subscriber sub=nh.subscribe("/odom",1000,&callback);
    ros::Subscriber sub2=nh.subscribe("/avancer",1000,&callback2);
    ros::Subscriber sub3=nh.subscribe("/tourner",1000,&callback3);
    ros::Subscriber sub4=nh.subscribe("/scan",1000,&callback4);
    ros::Publisher pub=nh.advertise<geometry_msgs::Twist>("/cmd_vel",1000);
    ros::ServiceServer service = nh.advertiseService("mvmt_en_cours", mvmt_en_cours);
    ros::ServiceServer serviceStop = nh.advertiseService("stop_bouger", stop_bouger);
    ros::Rate loop_rate(10);
    
    
    
    Action current;
    int il=1, ia=1;
    double d, vl=0.1, a, va=0.3;
    bool vide = action_list.empty(), firsta=true, firstl=true, firstv=true, stop = false, getfirst = true;
    
    while(ros::ok()){    
        
        geometry_msgs::Twist geo_msg;

        if(stop) {
            ros::Duration(tempspause*1.0).sleep();
            stop = false;
        }
        
        if(stopAction){
            if(printmessagestop){
                ROS_INFO_STREAM("Message de stop recue je suis bouger !!!!!!!!!");
                printmessagestop = false;
            }
            while(!action_list.empty()){
                action_list.pop();
            }
            geo_msg.linear.x=0.0;
            geo_msg.angular.z=0.0;
            bouger = 0;
            if((current.type==AVANCER) && (current.sens != 0)){
                resetDepart(global_msg);
                geo_msg.linear.x=0.0;
                firstl=true;
                stop = true;
                getfirst = true;
                il++;
                etatLocal = "Rien";
            }
            if((current.type==TOURNER) && (current.sens != 0)){
                geo_msg.angular.z=0.0;
                firsta=true;
                stop = true;
                getfirst = true;
                ia++;
                etatLocal = "Rien";
            }
            current.sens = 0;
            stopAction = false;
        }
        
        vide = action_list.empty();
        
        if(!vide){
            bouger = 1;
            printmessagestop = true;

            if(getfirst){
                current = action_list.front();
                getfirst = false;
                printscan = false;
            }
            firstv=true;
        

            if(current.type==AVANCER){
                etatLocal = "Avancer";
                if((stopavancer && (current.sens == 1))){
                    ROS_INFO_STREAM("Stop Avancer !!!");
                }
                if((stopreculer && (current.sens == -1))){
                    ROS_INFO_STREAM("Stop Reculer !!!");
                }
                if ((firstl && !stopavancer && (current.sens == 1)) || (firstl && !stopreculer && (current.sens == -1))){
                    ROS_INFO_STREAM("Vitesse lineaire envoyer !!!!! "<<il<<" sens "<<current.sens);
                    resetDepart(global_msg);
                    firstl=false;
                }
                d = distanceParcourue(global_msg);
                if(d < abs(current.valeur) && !stopavancer && (current.sens == 1)){
                    ros::param::get("/vitesse_lineaire", vl);
                    geo_msg.linear.x = current.sens*vl;
                } else if(d < abs(current.valeur) && !stopreculer && (current.sens == -1)){
                    ros::param::get("/vitesse_lineaire", vl);
                    geo_msg.linear.x = current.sens*vl;
                }
                else{
                    resetDepart(global_msg);
                    geo_msg.linear.x=0.0;
                    firstl=true;
                    stop = true;
                    getfirst = true;
                    il++;
                    action_list.pop();
                    etatLocal = "Rien";
                }
            } 
            if(current.type==TOURNER){
                etatLocal = "Tourner";
                if (firsta){
                    current = calculangle(current);
                    ROS_INFO_STREAM("Vitesse angulaire envoyer !!!!! "<<ia<<" sens "<<current.sens);
                    ROS_INFO_STREAM("Et l'angle atteindre est "<<current.valeur);
                    firsta=false;
                }
                a = angleCourant(global_msg);
                if( (current.sens==1) && ((a < current.valeur) || (a*current.valeur < 0))){
                    ros::param::get("/vitesse_angulaire", va);
                    geo_msg.angular.z = current.sens*va;
                } else if( (current.sens==-1) && ((a > current.valeur) || (a*current.valeur < 0))){
                    ros::param::get("/vitesse_angulaire", va);
                    geo_msg.angular.z = current.sens*va;
                } else{
                    geo_msg.angular.z=0.0;
                    firsta=true;
                    stop = true;
                    getfirst = true;
                    ia++;
                    action_list.pop();
                    etatLocal = "Rien";
                }
            }

        } else {
            geo_msg.linear.x=0.0;
            geo_msg.angular.z=0.0;
            bouger = 0;
            if (firstv){
                ROS_INFO_STREAM("La file est vide !!!!! ");
                ROS_INFO_STREAM("Mon angle est "<<angleCourant(global_msg)<<" et je suis au point "<<global_msg.pose.pose.position.x<<", "<<global_msg.pose.pose.position.y);
                firstv=false;
                printscan = true;
            }
        }

        pub.publish(geo_msg);

        ros::spinOnce();
        loop_rate.sleep();

    }

}


