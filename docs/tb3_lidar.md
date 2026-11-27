# 2. Perception avec le lidar

[← Retour au projet](../README.md)

Détection d'obstacles en 8 régions, affichage RViz et filtrage de la carte.

## Principe

Le lidar donne 360 mesures de distance (une par degré) sur le topic `/scan`. Le nœud `detector` découpe le tour complet en **8 régions de 45°**. Pour chaque région, il garde la distance du point le plus proche ; sous le seuil de 0,5 m, la région est déclarée *dangereuse*.

1.  copier les 360 mesures ;
2.  filtrer les mesures non valides ;
3.  calculer la distance minimale de chaque région ;
4.  comparer cette distance au seuil ;
5.  stocker les résultats et publier les marqueurs pour RViz.

## Choix d'implémentation

- **Filtrage :** les valeurs infinies, `nan` ou hors de `[range_min, range_max]` sont mises à 0, car la fonction fournie `get_minimum` ignore déjà les valeurs inférieures ou égales à 0.
- **Minimum plutôt que moyenne :** un obstacle fin ne touche que quelques mesures et serait caché dans une moyenne.
- **Robustesse :** si le scan reçu est trop court, il est ignoré.

<!-- -->

    for (int i = 0; i < NBR_REGION; i++) {
      int debut = i * ANGLE_REGION;
      int fin   = debut + ANGLE_REGION - 1;
      min_region_i = get_minimum(data, debut, fin, &indice_min);
      bool obstacle = (min_region_i <= SEUIL);
      min_distances.push_back(min_region_i);
      obstacles.push_back(obstacle);
    }

## Visualisation dans RViz

Pour chaque scan, le nœud publie un `MarkerArray` sur `/lidar_visualization` : un **texte par région** (numéro, distance minimale, « OK » ou « DANGER ») placé à 0,8 m du robot, vert si la région est sûre, et une **sphère rouge** sur le point le plus proche des régions dangereuses.

![Robot et trois cylindres dans Gazebo](images/gazebo.jpg)

Robot et trois cylindres dans Gazebo (vue du dessus).

![RViz : huit régions sûres](images/rviz-sur.jpg)

Toutes les régions sont sûres : distances minimales de 0,56 m à 1,34 m.

![RViz : trois régions en danger](images/rviz-danger.jpg)

Trois régions en danger : R0 à 0,29 m, R6 à 0,23 m et R7 à 0,17 m, avec des sphères rouges.

Quand le robot s'éloigne de l'obstacle, tout redevient vert.

## Filtrage des murs connus de la carte

Quand une carte est disponible sur `/map`, le détecteur **ignore les points du lidar qui tombent sur un mur connu**. Chaque mesure est transformée dans le repère `map` avec TF, puis comparée à la grille d'occupation : le point est écarté s'il est sur une case occupée (valeur ≥ 50) ou à moins de 3 cases d'une telle case (environ 15 cm avec des cases de 5 cm).

    bool surUnMur(double px, double py) {
      double res = carte.info.resolution;
      int ci = (int)floor((px - carte.info.origin.position.x) / res);
      int cj = (int)floor((py - carte.info.origin.position.y) / res);
      for (int dj = -MARGE; dj <= MARGE; dj++)
        for (int di = -MARGE; di <= MARGE; di++) {
          /* ... bornes ... */
          if (carte.data[j * carte.info.width + i] >= 50) return true;
        }
      return false;
    }

Le détecteur publie aussi sur `/obstacle_front` la distance minimale du secteur avant (±15°), après filtrage. Seuls les obstacles **absents de la carte** (par exemple un obstacle dynamique) peuvent donc arrêter le robot. S'il n'y a pas de carte ou pas de transformation TF, on ne filtre rien, ce qui est plus sûr.
