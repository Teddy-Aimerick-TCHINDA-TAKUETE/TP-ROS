rostopic info /odom

rosmsg show nav_msgs/Odometry


    Covariance : À quel point ROS est sûr de ses valeurs
        Matrice 6×6 (36 valeurs)
        Plus la valeur est grande → moins c’est fiable

    Pose : position + orientation (quaternion ou euleur)

    Twist : Comment le robot bouge 
        linear : vitesse en ligne droite
            x : avance / recule
        angular : vitesse de rotation
            z : tourne à gauche / droite

    Position : Où se trouve le robot dans l’espace x y z 

    Quaternion : Façon mathématique de représenter une rotation (orientation du robot)

    Angles d’Euler : Orientation mais en angles “humains” 
        roll : penche à gauche/droite
        pitch : penche avant/arrière
        yaw : tourne sur lui-même (direction)