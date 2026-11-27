# 3. Service, action et trajectoires

[← Retour au projet](../README.md)

Un service sécurisé, une action avec feedback et un gestionnaire de trajectoires.

## Pourquoi trois mécanismes

Pour communiquer de façon claire et sûre avec le robot, trois mécanismes de ROS sont utilisés, car ils ne servent pas à la même chose :

| Mécanisme | Usage dans le projet                       |
|-----------|--------------------------------------------|
| Topic     | `/cmd_vel`, `/odom`, `/scan`               |
| Service   | changer de mode (rapide et ponctuel)       |
| Action    | aller vers une position (long, avec suivi) |

Les fichiers `srv/set_behavior.srv` et `action/Move.action` sont déclarés dans le `CMakeLists.txt`. La compilation se fait en deux temps : un premier `catkin_make` génère les messages, un second construit les nœuds qui les utilisent.

## Le service /set_behavior

Il change le comportement du robot à tout moment : **manuel**, **auto_standard** (0,15 m/s max) ou **auto_turbo** (0,22 m/s, limite du burger). Il permet aussi de choisir la politique d'évitement (`arret` ou `contournement`).

    string behavior
    int8 mode
    ---
    bool success
    int8 current_mode
    string message

Le service est **sécurisé** : le passage en turbo est refusé si la batterie est inférieure à 20 % ou si un obstacle est à moins de 0,5 m devant le robot. La réponse contient alors `success: False` et un message qui explique le refus.

    if (mode == MODE_AUTO_TURBO) {
      if (battery_level < 20.0)             { res.message = "Refuse : batterie inferieure a 20 %"; return true; }
      if (obstacle_front < OBSTACLE_TURBO_DIST) { res.message = "Refuse : obstacle trop proche"; return true; }
    }

> **Bug corrigé :** dans la première version, le champ `mode` était testé d'abord. Comme il vaut 0 par défaut, un appel avec seulement `behavior: auto_turbo` faisait passer le robot en manuel. Maintenant, `behavior` est testé en premier et `mode` n'est utilisé que s'il est vide.

**Batterie :** le niveau réel du robot n'a pas pu être lu. Le contrôleur utilise un niveau *simulé*, qui baisse de 2 % par mètre parcouru, pour le refus du turbo et le feedback de l'action.

## L'action Move

Pour les déplacements longs, le client envoie un objectif, reçoit des retours réguliers pendant le trajet et obtient un résultat à la fin. Le fichier de départ ne contenait qu'une position ; il a été remplacé par une version adaptée à la navigation dans le plan :

    float32 x
    float32 y
    ---
    bool reached
    float32 distance_totale
    float32 temps_ecoule
    ---
    float32 x_actuel
    float32 y_actuel
    float32 vitesse
    float32 distance_restante
    float32 batterie

Le mécanisme a d'abord été testé avec le client et le serveur d'exemple fournis (un compteur de 1 à 10).

## Serveur d'action dans le contrôleur

Le serveur `move_action` fixe la cible, remet à zéro les drapeaux et les intégrales des PID, puis boucle en publiant le feedback. C'est la boucle principale (15 Hz) qui pilote vraiment le robot ; la fonction `execute` tourne dans un autre thread et **surveille seulement**.

- **Feedback :** position, vitesse (odométrie), distance restante et batterie.
- **Résultat :** distance totale parcourue (somme des petits déplacements) et temps écoulé.
- **Annulation :** le robot s'arrête et l'action renvoie `PREEMPTED`. Il faut mettre `target_reached` à vrai avant l'arrêt, sinon `move()` continue de viser l'ancienne cible et le robot repart.
- **Passage en manuel :** l'objectif est abandonné (`setAborted`) : le clavier et l'action ne commandent jamais le robot en même temps.

## Gestion des trajectoires avec client_action

`client_action` est le gestionnaire de mission. Il s'abonne à `/consigne_trajectoire` (type `nav_msgs/Path`), convertit les points dans le repère `odom` avec TF si besoin, **simplifie** la trajectoire, puis envoie les points un par un à l'action. Quand un point est atteint, il le retire de la file et envoie le suivant, jusqu'à ce que la file soit vide.

    void doneCb(const SimpleClientGoalState &s, const MoveResultConstPtr &result) {
      if (s == SimpleClientGoalState::SUCCEEDED) {
        distance_mission += result->distance_totale;
        temps_mission += result->temps_ecoule;
        points_atteints++;
        trajectoire.erase(trajectoire.begin());   // point suivant
        point_termine = true;
      } else {
        trajectoire.clear();                      // mission abandonnée
        mission_en_cours = false;
      }
    }

Si une mission est déjà en cours, une nouvelle trajectoire est ignorée.

## Arrêt devant un obstacle

Le contrôleur ne lit pas `/scan` lui-même : `detector` publie sur `/obstacle_front` la distance minimale du secteur avant. Un seul traitement du lidar sert donc à l'affichage et à la sécurité. En mode autonome avec la politique `arret`, le robot s'arrête à moins de 0,3 m. Cet arrêt est **temporaire** : l'objectif reste actif et le robot repart dès que l'obstacle a disparu.

> Si `detector` n'est pas lancé, `obstacle_front` reste à 10 m et le robot ne s'arrête jamais : il faut lancer les deux nœuds.

## Tests et résultats

On lance Gazebo, puis le contrôleur, `detector`, `client_action`, et enfin `rostopic echo /move_action/result` avant d'envoyer une trajectoire :

    rostopic pub -1 /consigne_trajectoire nav_msgs/Path "{poses: [
      {pose: {position: {x: -1.0, y: -0.5}}},
      {pose: {position: {x:  0.0, y: -0.5}}}]}"

Le robot atteint les points les uns après les autres, que la trajectoire vienne de `rostopic pub` ou d'un pilotage au clavier. Cas testés : trajectoire de plusieurs points, passage en turbo en cours de route, abandon par passage en manuel, annulation d'un objectif, refus du turbo et arrêt devant un obstacle (une boîte ajoutée dans Gazebo). À l'arrivée, le résultat publie `status: 3` (SUCCEEDED) et `reached: True`.
