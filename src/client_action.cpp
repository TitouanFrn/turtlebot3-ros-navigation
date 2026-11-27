#include "ros/init.h"
#include <actionlib/client/simple_action_client.h>
#include <boost/thread.hpp>
#include <geometry_msgs/Pose2D.h>
#include <nav_msgs/Path.h>
#include <tb3_projet_lb/MoveAction.h>
#include <vector>
#include <tf/transform_listener.h>
#include <cmath>
#include <algorithm>
#include <string>

tf::TransformListener *listener_ptr = NULL;
const double ESPACEMENT = 0.3; // distance mini entre deux points gardes (m)
const double TOLERANCE = 0.08; // ecart max a la droite (m)

using namespace actionlib;
using namespace ros;
using namespace std;
using namespace geometry_msgs;
using namespace tb3_projet_lb;

typedef SimpleActionClient<MoveAction> Client;

Pose2D position;
MoveGoal goal;// objectif envoye a l'action (x, y)
Client *client_ptr =
    NULL; // pointeur vers le client, utilise dans les callbacks

/**
###  Vecteur pour y stocker des positions
###  Operations possibles :
    trajectoire.size() : retourne la taille du vecteur
    trajectoire.push_back(position) : insere une position a la fin du vecteur
    trajectoire.erase(trajectoire.begin()) : supprime le premier element du
                                             vecteur
    trajectoire[0] : permet l'acces au premier element du vecteur (position
                     de type Pose2D)
**/
std::vector<Pose2D> trajectoire;

bool mission_en_cours = false;
bool point_termine = false;

// Bilan de la mission (cumul des results)
double distance_mission = 0.0;
double temps_mission = 0.0;
int points_atteints = 0;

void spinThread() { ros::spin(); }

void envoyerPointSuivant();

// Callback de fin d'objectif

void doneCb(const SimpleClientGoalState &s, const MoveResultConstPtr &result) {
  if (s == SimpleClientGoalState::SUCCEEDED) {
    
    ROS_INFO("Point atteint : %.2f m parcourus en %.1f s",
             result->distance_totale, result->temps_ecoule);
    distance_mission += result->distance_totale;
    temps_mission += result->temps_ecoule;
    points_atteints++;

    // Objectif valide : on retire le premier point et on envoie le suivant
    trajectoire.erase(trajectoire.begin());
    point_termine = true;
  } else {
    // Echec
    ROS_WARN("Objectif non atteint (%s) : mission abandonnee",
             s.toString().c_str());
    trajectoire.clear();
    mission_en_cours = false;
  }
}

/*
 This method is called when the goal becomes active
*/
void activeCb() { ROS_INFO("Goal just went active"); }

/*
This method is called whenever there is data present on feedback channel
*/
void feedback_callback(const MoveFeedbackConstPtr &feedback) {
  ROS_INFO_THROTTLE(
      1.0, "Pos (%.2f, %.2f) | v = %.2f m/s | reste %.2f m | batterie %.0f%%",
      feedback->x_actuel, feedback->y_actuel, feedback->vitesse,
      feedback->distance_restante, feedback->batterie);
}

// Envoie le premier point de la file, ou termine la mission si elle est vide
void envoyerPointSuivant() {
  if (trajectoire.empty()) {
    ROS_INFO("Trajectoire terminee : %d point(s), %.2f m, %.1f s",
             points_atteints, distance_mission, temps_mission);
    mission_en_cours = false;
    return;
  }
  goal.x = trajectoire[0].x;
  goal.y = trajectoire[0].y;
  ROS_INFO("Envoi du point (%.2f, %.2f) | %zu point(s) dans la file", goal.x,
           goal.y, trajectoire.size());
  client_ptr->sendGoal(goal, &doneCb, &activeCb, &feedback_callback);
  mission_en_cours = true;
}

void timerCb(const ros::TimerEvent &) {
  if (!point_termine)
    return;
  point_termine = false;
  envoyerPointSuivant();
}

// Distance du point p au segment [a, b]
double distSegment(const Pose2D &p, const Pose2D &a, const Pose2D &b) {
  double dx = b.x - a.x, dy = b.y - a.y;
  double len2 = dx * dx + dy * dy;
  if (len2 < 1e-9)
    return std::hypot(p.x - a.x, p.y - a.y);
  double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
  t = std::max(0.0, std::min(1.0, t));
  return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

//on garde les points de [i0, i1] qui comptent
void simplifier(const std::vector<Pose2D> &pts, size_t i0, size_t i1,
                std::vector<bool> &garde) {
  if (i1 <= i0 + 1)
    return;
  double dmax = 0.0;
  size_t imax = i0;
  for (size_t i = i0 + 1; i < i1; i++) {
    double d = distSegment(pts[i], pts[i0], pts[i1]);
    if (d > dmax) {
      dmax = d;
      imax = i;
    }
  }
  if (dmax > TOLERANCE) {
    garde[imax] = true;
    simplifier(pts, i0, imax, garde);
    simplifier(pts, imax, i1, garde);
  }
}

// Callback du topic de trajectoire (nav_msgs/Path)

void pathCallback(const nav_msgs::Path::ConstPtr &msg) {
  if (msg->poses.empty())
    return;

  if (mission_en_cours) {
    ROS_WARN("Mission en cours : nouvelle trajectoire ignoree");
    return;
  }

  std::string frame = msg->header.frame_id;
  bool convertir = (!frame.empty() && frame != "odom");
  tf::StampedTransform T;
  if (convertir) {
    try {
      listener_ptr->lookupTransform("odom", frame, ros::Time(0), T);
    } catch (tf::TransformException &ex) {
      ROS_WARN("Transformation %s -> odom impossible : %s", frame.c_str(),
               ex.what());
      return;
    }
  }

  std::vector<Pose2D> pts;
  for (size_t i = 0; i < msg->poses.size(); i++) {
    double px = msg->poses[i].pose.position.x;
    double py = msg->poses[i].pose.position.y;
    if (convertir) {
      tf::Vector3 v = T * tf::Vector3(px, py, 0.0);
      px = v.x();
      py = v.y();
    }
    Pose2D p;
    p.x = px;
    p.y = py;
    pts.push_back(p);
  }

  std::vector<bool> garde(pts.size(), false);
  garde[0] = true;
  garde[pts.size() - 1] = true;
  simplifier(pts, 0, pts.size() - 1, garde);

  for (size_t i = 0; i < pts.size(); i++)
    if (garde[i])
      trajectoire.push_back(pts[i]);
  ROS_INFO("Trajectoire recue : %zu point(s) bruts -> %zu gardes",
           msg->poses.size(), trajectoire.size());

  distance_mission = 0.0;
  temps_mission = 0.0;
  points_atteints = 0;
  envoyerPointSuivant();
}


int main(int argc, char **argv) {
  ros::init(argc, argv, "planner");
  ros::NodeHandle nh;
  
  tf::TransformListener listener;
  listener_ptr = &listener;

  boost::thread spin_thread(&spinThread);

  // callbacks de l'action par le meme thread que celui du topic : la file
  // trajectoire n'est jamais utilisee par deux threads a la fois.
  Client client("move_action", false);
  client_ptr = &client;

  ROS_INFO("Attente du serveur d'action move_action");
  client.waitForServer();
  ROS_INFO("Serveur connecte. En attente d'une trajectoire sur "
           "/robot_path");
  ROS_INFO("Serveur connecte. En attente d'une trajectoire sur "
           "/consigne_trajectoire");
  // Abonnement au topic de trajectoire (nav_msgs/Path)
  ros::Subscriber sub = nh.subscribe("/robot_path", 10, pathCallback);
  ros::Subscriber sub2 = nh.subscribe("/consigne_trajectoire", 10, pathCallback);
  ros::Timer timer = nh.createTimer(ros::Duration(0.1), timerCb);

  spin_thread.join();
  return 0;
}