# 1. Contrôleur, navigation manuelle et PID

[← Retour au projet](../README.md)

Commandes de vitesse, machine à états, odométrie et asservissements.

## Le contrôleur

Le nœud `controleur.cpp` publie une commande de vitesse sur `/cmd_vel` à chaque tour de boucle. Les fonctions de base sont `avancer(v)`, `reculer(v)`, `pivoter(z)` et `arreter()` : chacune remplit un message `geometry_msgs::Twist` et le publie. Les vitesses sont limitées (0,07 m/s et 4 rad/s dans la version finale), et un gestionnaire de <span class="kbd">CTRL+C</span> arrête le robot proprement.

    void avancer(double v) {
      geometry_msgs::Twist twist;
      if (v > MAX_LINEAR_SPEED)  v = MAX_LINEAR_SPEED;
      if (v < -MAX_LINEAR_SPEED) v = -MAX_LINEAR_SPEED;
      twist.linear.x = v;
      cmd_vel_pub.publish(twist);
    }

## Navigation manuelle

Une **machine à états finis** (un `switch` dans `move()`) gère les modes : manuel, autonome standard et, avec le service, autonome turbo. Le clavier est lu par `key_input_node` et le contrôleur garde la dernière touche reçue.

| Touche      | Action                                        |
|-------------|-----------------------------------------------|
| m           | passer en mode manuel                         |
| a           | passer en mode autonome                       |
| z / s       | avancer / reculer                             |
| q / d       | pivoter à gauche / à droite                   |
| o ou espace | arrêt                                         |
| \+ / -      | vitesse linéaire ±0,02 m/s (0,01 m/s mini)    |
| \* / /      | vitesse angulaire ±0,1 rad/s (0,1 rad/s mini) |

On peut donc régler la vitesse pendant que le robot roule, sans dépasser les valeurs maximales du TurtleBot3.

## Localisation par odométrie

La position est calculée par la carte OpenCR et publiée sur `/odom`. Le contrôleur en tire (x, y) et convertit le quaternion en angle de lacet avec `tf::getYaw`.

    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg) {
      x = msg->pose.pose.position.x;
      y = msg->pose.pose.position.y;
      theta = tf::getYaw(msg->pose.pose.orientation);
      current_speed = msg->twist.twist.linear.x;
    }

## Aller vers un point

Pour atteindre un point (x<sub>c</sub>, y<sub>c</sub>), le robot fait deux étapes : **pivoter vers la cible**, puis **avancer en ligne droite**. À chaque tour de boucle, il recalcule la distance restante et l'angle à viser :

d = √((x<sub>c</sub> − x)² + (y<sub>c</sub> − y)²)  
θ<sub>c</sub> = atan2(y<sub>c</sub> − y, x<sub>c</sub> − x)

![Trajectoire du robot vers la cible (1 ; 1)](images/trajectoire.jpg)

Trajectoire vers la cible (1 ; 1) en mode standard (0,15 m/s) et turbo (0,22 m/s) : une ligne droite dans les deux cas.

## Asservissement en angle

Un correcteur PID donne la vitesse de rotation à partir de l'écart d'angle, ramené dans \[−π, π\] par la fonction fournie `cal_delta_Theta` pour que le robot tourne toujours dans le sens le plus court. La rotation s'arrête quand l'erreur est inférieure à 0,05 rad (environ 3°).

    double delta_theta = cal_delta_Theta(theta_target, theta);
    double P = Kp_angle * delta_theta;
    integral_angle += delta_theta * dt;
    double I = Ki_angle * integral_angle;
    double D = Kd_angle * (delta_theta - prev_error_angle) / dt;
    pivoter(P + I + D);

## Asservissement en position

Quand le robot est bien orienté, un deuxième PID calcule la vitesse linéaire à partir de la distance restante. Comme la commande est proportionnelle à cette distance, le robot **ralentit en approchant**. L'étape se termine à moins de 2 cm de la cible. La commande est bornée entre 0 et la vitesse maximale du mode actif (le robot ne recule jamais en autonome), et l'intégrale n'est calculée que si la commande n'est pas déjà saturée (anti-windup).

| Paramètre             | Valeur                                |
|-----------------------|---------------------------------------|
| Tolérance de position | ±0,02 m                               |
| Tolérance d'angle     | ±0,05 rad                             |
| Gains de position     | Kp = 0,5 ; Ki = 0,05 ; Kd = 0,05      |
| Gains d'angle         | Kp = 0,5 ; Ki = 0 ; Kd = 0,05         |
| Vitesse max. autonome | 0,15 m/s (standard), 0,22 m/s (turbo) |
| Anti-windup           | intégrale de position bornée à 0,4    |

## Pourquoi ces gains

- **Kp = 0,5.** On commande une vitesse, donc le robot se comporte comme un intégrateur : un P seul donne une approche exponentielle sans dépassement, de constante de temps 1/Kp = 2 s. Plus fort, le robot freine plus tard ; plus faible, la fin de l'approche devient très lente.
- **Ki position = 0,05.** Près de la cible, le terme P est trop faible pour vaincre les frottements : sans Ki, le robot peut se bloquer à quelques centimètres en simulation. On le garde petit (environ Kp/10) pour éviter le dépassement.
- **Ki angle = 0.** La rotation s'arrête avec le critère de tolérance, et un Ki élevé (0,5) fait sortir le robot de la tolérance en simulation.
- **Kd = 0,05.** Il amortit un peu, mais amplifie le bruit de l'odométrie (division par dt). Un Kd = 2 double presque le temps d'arrivée.

## Améliorations de la précision

Pendant les premiers essais, le robot dérivait pendant l'avance (inertie en fin de rotation). Deux corrections ont été ajoutées :

- **correction de cap** pendant l'avance : une vitesse angulaire proportionnelle à l'erreur de cap (gain 1,5, limitée à ±1 rad/s), coupée à moins de 10 cm de la cible ;
- **ré-alignement** : si l'erreur de cap dépasse 0,6 rad à plus de 15 cm de la cible, le contrôleur repasse à l'étape de rotation.

> **Résultat :** pour la cible (1 ; 1), le robot pivote d'environ 45°, parcourt √2 ≈ 1,41 m et s'arrête en (0,99 ; 1,00), à moins de 2 cm. Avant les corrections, la position finale était (1,40 ; 1,53).
