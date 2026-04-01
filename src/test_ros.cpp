#include <ros/ros.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Twist.h>




void genererCommande(geometry_msgs::Twist& msg, int frequence, int inc){

    if(inc <= 5 * frequence ){
        msg.linear.x=0.1;
        msg.linear.y=msg.linear.z=0;
        msg.angular.x=msg.angular.y=msg.angular.z=0;
    }else if(inc >5 * frequence && inc <= 9* frequence){
        msg.linear.x=msg.linear.y=msg.linear.z=0;
        msg.angular.x=msg.angular.y=0;
        msg.angular.z = M_PI/ 8;
    }else if(inc >9 * frequence && inc <= 12* frequence){
        msg.linear.x=0.1;
        msg.linear.y=msg.linear.z=0;
        msg.angular.x=msg.angular.y=0;
        msg.angular.z = M_PI/4;
    }else if(inc >12 * frequence && inc <= 13* frequence){
        msg.linear.x=msg.linear.y=msg.linear.z=0;
        msg.angular.x=msg.angular.y=0;
        msg.angular.z = -3 * M_PI/4;
    }else if(inc > 13* frequence && inc <= 15* frequence){
        msg.linear.x=0.1;
        msg.linear.y=msg.linear.z=0;
        msg.angular.x=msg.angular.y=msg.angular.z=0;
    }else {
        msg.linear.x=msg.linear.y=msg.linear.z=0;
        msg.angular.x=msg.angular.y=msg.angular.z=0;

    }
}

int main(int argc,char ** argv){

    ros::init(argc,argv,"test_ros");

    ros::NodeHandle nh;

    ros::Publisher pub=nh.advertise<geometry_msgs::Twist>("/cmd_vel",1000);

    int frequence = 10;
    ros::Rate loop_rate(frequence);
    int inc =0;
    while(ros::ok()){
        geometry_msgs::Twist msg;
        inc +=1;


        genererCommande(msg,frequence,inc);

        pub.publish(msg);

        
        ros::spinOnce();
        loop_rate.sleep();
    }


}


