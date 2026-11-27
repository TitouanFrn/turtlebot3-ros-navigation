# 4. SLAM, planification et limites

[← Retour au projet](../README.md)

Cartographie avec Gmapping, trajectoire A\* simplifiée et limites du projet.

## Cartographie (SLAM)

Le SLAM construit une carte de l'environnement en même temps que le robot se localise. La méthode par défaut du package `turtlebot3_slam`, **Gmapping**, a été utilisée avec le modèle burger. Le robot explore la zone en téléopération au clavier, en évitant de changer trop vite les vitesses :

    export TURTLEBOT3_MODEL=burger
    roslaunch turtlebot3_slam turtlebot3_slam.launch
    roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
    rosrun map_server map_saver -f ~/map

La carte est une grille d'occupation (`map.pgm` et `map.yaml`) : blanc pour une zone libre, noir pour une zone occupée et gris pour une zone inconnue.

![Carte obtenue par SLAM](images/carte-slam.jpg)

Carte de l'environnement obtenue avec le SLAM (grille d'occupation).

## Navigation avec une trajectoire planifiée

Le sujet fournit un package de planification avec l'algorithme **A\*** (`path_generator`). On place le robot avec « 2D Pose Estimate » dans RViz, puis on indique la destination avec « 2D Nav Goal ». La trajectoire calculée est publiée sur un topic de type `Path` que `client_action` suit jusqu'au point final : conversion dans le repère `odom`, simplification, puis envoi des points un par un à l'action.

## Trajectoire plus lisse

Une trajectoire planifiée contient beaucoup de petits points, et le robot s'arrêterait et tournerait à chaque point. Un filtre sur la trajectoire reçue ne garde que les points qui s'écartent de plus d'une tolérance du segment qui les entoure, avec deux fonctions : `distSegment` (distance d'un point à un segment) et `simplifier`, récursive (même principe que l'algorithme de Ramer–Douglas–Peucker).

    void simplifier(const std::vector &pts, size_t i0, size_t i1,
                    std::vector &garde) {
      if (i1 <= i0 + 1) return;
      double dmax = 0.0; size_t imax = i0;
      for (size_t i = i0 + 1; i < i1; i++) {
        double d = distSegment(pts[i], pts[i0], pts[i1]);
        if (d > dmax) { dmax = d; imax = i; }
      }
      if (dmax > TOLERANCE) {
        garde[imax] = true;
        simplifier(pts, i0, imax, garde);
        simplifier(pts, imax, i1, garde);
      }
    }

Le premier et le dernier point sont toujours gardés : la destination finale est conservée.

## Obstacles

Seul l'**arrêt** devant l'obstacle est implémenté. Pour qu'il ne se déclenche pas à cause des murs déjà présents sur la carte, `detector` ignore les points du lidar qui tombent sur un mur connu : seul un obstacle absent de la carte arrête le robot.

## Limites

- **Évitement :** la politique `contournement` est acceptée par le service mais n'a pas d'effet (faute de temps).
- **Arrêt :** il n'a pas de délai maximal et ne surveille que le secteur avant (±15°).
- **Batterie :** le niveau est simulé (2 % par mètre), car la lecture du capteur n'a pas été implémentée.
