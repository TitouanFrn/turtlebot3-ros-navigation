# Contrôle et navigation autonome du TurtleBot3

> Projet d'ingénierie documenté sur mon portfolio : **https://titouanfrn.github.io/turtlebot3.html**
> Mots-clés : ROS, C++, PID, lidar, SLAM, Gazebo, RViz

Robotique mobile avec ROS : PID, lidar, service, action et SLAM.

## Présentation du projet

Ce projet de 4<sup>e</sup> année à l'ESIEE Paris (E4SE) consiste à piloter un **TurtleBot3 burger** avec ROS. Le robot se déplace et tourne sur lui-même grâce à ses roues ; sa carte OpenCR mesure l'odométrie et un lidar à 360° scanne l'environnement.

Le travail est fait par étapes, et chaque étape ajoute une fonction au nœud principal, le **contrôleur**. Les essais ont été faits sous Gazebo et avec le robot.

## Objectifs

- envoyer des commandes de vitesse (`/cmd_vel`) et piloter le robot au clavier ;
- lire sa position grâce à l'odométrie (`/odom`) ;
- l'envoyer vers un point (x, y) avec un asservissement PID en angle et en distance ;
- détecter les obstacles avec le lidar et les afficher dans RViz ;
- organiser l'application avec un service, une action et un topic de trajectoire ;
- cartographier l'environnement (SLAM) et suivre une trajectoire planifiée.

## Architecture

L'application est composée de plusieurs nœuds qui communiquent avec des topics, un service et une action :

| Nœud             | Rôle                                  | Échanges                                                              |
|------------------|---------------------------------------|-----------------------------------------------------------------------|
| `controleur`     | PID, modes, service, serveur d'action | publie `/cmd_vel` ; lit `/odom`, `/keyboard_input`, `/obstacle_front` |
| `detector`       | Traitement du lidar                   | lit `/scan` ; publie `/obstacle_front` et `/lidar_visualization`      |
| `client_action`  | Gestionnaire de mission               | lit `/consigne_trajectoire` ; appelle l'action `move_action`          |
| `key_input_node` | Clavier                               | publie `/keyboard_input`                                              |

Le package s'appelle `tb3_projet_lb`. Le contrôleur tourne à 15 Hz.

## Pages du projet

[1. Contrôleur, navigation manuelle et PID](docs/tb3_pilotage.md)

Commandes de vitesse, machine à états, clavier, odométrie et asservissements en angle et en position.

[2. Perception avec le lidar](docs/tb3_lidar.md)

Découpage en 8 régions, marqueurs RViz et filtrage des murs connus de la carte.

[3. Service, action et trajectoires](docs/tb3_ros.md)

/set_behavior sécurisé, action Move, gestion de trajectoires et arrêt devant un obstacle.

[4. SLAM, planification et limites](docs/tb3_slam.md)

Cartographie avec Gmapping, trajectoire A\* simplifiée et limites du projet.

## Fichiers du projet

Le code source du package est téléchargeable :

| Fichier                                                                      | Rôle                                                                            |
|------------------------------------------------------------------------------|---------------------------------------------------------------------------------|
| [controleur.cpp](src/controleur.cpp)                                         | Contrôleur : modes, PID, service, serveur d'action                              |
| [detector.cpp](src/detector.cpp)                                             | Lidar : 8 régions, marqueurs RViz, /obstacle_front, filtre de carte             |
| [client_action.cpp](src/client_action.cpp)                                   | Gestionnaire de mission : file de points, /consigne_trajectoire, simplification |
| [key_input_node.cpp](src/key_input_node.cpp)                                 | Lecture du clavier (nœud fourni)                                                |
| [serveur_action.cpp](src/serveur_action.cpp)                                 | Serveur d'action d'exemple (compteur), utilisé pour les premiers tests          |
| [Move.action](src/Move.action)                                               | Définition de l'action de déplacement                                           |
| [set_behavior.srv](src/set_behavior.srv)                                     | Définition du service de changement de mode                                     |
| [run.launch](src/run.launch)                                                 | Lancement du contrôleur                                                         |
| [rviz_tb3.launch](src/rviz_tb3.launch)                                       | Robot, detector et RViz                                                         |
| [run_controleur_and_detector.launch](src/run_controleur_and_detector.launch) | Contrôleur et detector ensemble                                                 |
| [tb3_lidar.rviz](src/tb3_lidar.rviz)                                         | Configuration RViz                                                              |
| [CMakeLists.txt](src/CMakeLists.txt)                                         | Compilation                                                                     |
| [package.xml](src/package.xml)                                               | Dépendances du package                                                          |

---

## Auteur

Titouan Fourneau, étudiant ingénieur en systèmes embarqués à l'ESIEE Paris
([LinkedIn](https://www.linkedin.com/in/titouan-fourneau-4245a0288/) · [Portfolio](https://titouanfrn.github.io)).

## Licence

Distribué sous licence MIT, voir [LICENSE](LICENSE).
