#include <algorithm>
#include <cfloat>
#include <cmath>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Float32.h>
#include <string>
#include <tf/transform_listener.h>
#include <vector>
#include <visualization_msgs/MarkerArray.h>

using namespace ros;
using namespace std;

// VARIABLES GLOBALES
int NBR_REGION = 8;
int SCAN_SAMPLE = 360;
int ANGLE_REGION = 45;
float SEUIL = 0.5;

//Resultats stockes pour chaque region 

std::vector<float> min_distances;
std::vector<bool> obstacles;

Publisher obstacle_pub;
Publisher marker_pub;

// Filtre des murs connus
nav_msgs::OccupancyGrid carte; //recupere la derniere carte 

bool carte_ok = false; 

tf::TransformListener *listener_ptr = NULL;
const int MARGE = 3; // 5 cm autour d'un mur a ignorer

float get_minimum(vector<float> data, int debut, int fin, int *indiceMin);

//Callback de /map

void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &m) {
  carte = *m;
  carte_ok = true;
}

// Vrai si le point (px, py), exprime dans le repere map, est sur un mur
// de la carte ou a moins de MARGE cases d'un mur.
bool surUnMur(double px, double py) {
  
   // on convertit la position en metres en indices de case de la grille
  double res = carte.info.resolution;
  
  int ci = (int)floor((px - carte.info.origin.position.x) / res);
  int cj = (int)floor((py - carte.info.origin.position.y) / res);
  
  //regarde les case autour 
  for (int dj = -MARGE; dj <= MARGE; dj++)
    for (int di = -MARGE; di <= MARGE; di++) {
      int i = ci + di, j = cj + dj;
      if (i < 0 || j < 0 || i >= (int)carte.info.width ||
          j >= (int)carte.info.height)
        continue;
      if (carte.data[j * carte.info.width + i] >= 50)
        return true;
    }
  return false;
}

void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan) {

  float min_region_i = FLT_MAX;

  min_distances.clear();
  obstacles.clear();

  if ((int)scan->ranges.size() < SCAN_SAMPLE)
    return;

//on copie les 360 mesures 
  vector<float> data = scan->ranges;
  
//filtre 
  for (int i = 0; i < SCAN_SAMPLE; i++) {
    if (!isfinite(data[i]) || data[i] < scan->range_min ||
        data[i] > scan->range_max)
      data[i] = 0.0;
  }

  // Ignore les points du lidar qui tombent sur un mur de la carte
  // (si la carte ou la TF manquent, on ne filtre pas : comportement sur)
  if (carte_ok) {
    tf::StampedTransform T;
    bool ok = true;
    try {
      listener_ptr->lookupTransform("map", scan->header.frame_id,
                                    ros::Time(0), T);
    } catch (tf::TransformException &ex) {
      ROS_WARN_THROTTLE(2.0, "TF map -> %s indisponible : pas de filtrage",
                        scan->header.frame_id.c_str());
      ok = false;
    }
    if (ok) {
      for (int i = 0; i < SCAN_SAMPLE; i++) {
        if (data[i] <= 0.0)
          continue;
        double a = scan->angle_min + i * scan->angle_increment;
        tf::Vector3 p =
            T * tf::Vector3(data[i] * cos(a), data[i] * sin(a), 0.0);
        if (surUnMur(p.x(), p.y()))
          data[i] = 0.0; // 0 = point ignore
      }
    }
  }
  // Utiliser pour le fonctionement de l'arret automatique 
  // Distance minimale dans le secteur avant (+/- 15 deg), apres filtrage 
  double m_front = 10.0;
  for (int k = -15; k <= 15; k++) {
    int i = (k + SCAN_SAMPLE) % SCAN_SAMPLE;
    float r = data[i];
    if (r > 0.0 && r < m_front)
      m_front = r;
  }
  std_msgs::Float32 obs_msg;
  obs_msg.data = m_front;
  obstacle_pub.publish(obs_msg);

//8 regions 
  visualization_msgs::MarkerArray markers;
  for (int i = 0; i < NBR_REGION; i++) {
    int debut = i * ANGLE_REGION;
    int fin = debut + ANGLE_REGION - 1;
    int indice_min = -1;

    min_region_i = get_minimum(data, debut, fin, &indice_min);
    
//obstacle si la distance est sous le seil 
    bool obstacle = (min_region_i <= SEUIL);

    min_distances.push_back(min_region_i);
    obstacles.push_back(obstacle);

    float angle =
        scan->angle_min + (debut + ANGLE_REGION / 2) * scan->angle_increment;
        
    //AFFICHAGE DES MESSAGES DONC (marquer texte , place , couleur)

    visualization_msgs::Marker label;
    label.header.frame_id = scan->header.frame_id;
    label.header.stamp = Time::now();
    label.ns = "labels";
    label.id = i;
    label.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::Marker::ADD;

    label.pose.position.x = 0.8 * cos(angle);
    label.pose.position.y = 0.8 * sin(angle);
    label.pose.orientation.w = 1.0;
    label.scale.z = 0.1;

    label.color.r = obstacle ? 1.0 : 0.0;
    label.color.g = obstacle ? 0.0 : 1.0;
    label.color.b = 0.0;
    label.color.a = 1.0;

    char texte[40];
    snprintf(texte, sizeof(texte), "R%d: %.2f m %s", i, min_region_i,
             obstacle ? "DANGER" : "OK");
    label.text = texte;
    label.lifetime = Duration(0.5);
    markers.markers.push_back(label);
    
 // dangereuse
    if (obstacle && indice_min >= 0) {
      visualization_msgs::Marker sphere;
      sphere.header = label.header;
      sphere.ns = "lidar_points";
      sphere.id = i;
      sphere.type = visualization_msgs::Marker::SPHERE;
      sphere.action = visualization_msgs::Marker::ADD;

      float a = scan->angle_min + indice_min * scan->angle_increment;
      sphere.pose.position.x = min_region_i * cos(a);
      sphere.pose.position.y = min_region_i * sin(a);
      sphere.pose.orientation.w = 1.0;

      sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.1;

      sphere.color.r = 1.0;
      sphere.color.g = 0.0;
      sphere.color.b = 0.0;
      sphere.color.a = 1.0;
      sphere.lifetime = Duration(0.5);
      markers.markers.push_back(sphere);
    }
  }

  marker_pub.publish(markers); // On publie tous les marqueurs d'un coup pour RViz
}

int main(int argc, char **argv) {
  init(argc, argv, "detector");
  NodeHandle nh;

  tf::TransformListener listener;
  listener_ptr = &listener;

  Subscriber map_sub = nh.subscribe("/map", 1, mapCallback);
  Subscriber odom_sub = nh.subscribe("/scan", 100, scanCallback);
  marker_pub =
  
  nh.advertise<visualization_msgs::MarkerArray>("/lidar_visualization", 10);
  obstacle_pub = nh.advertise<std_msgs::Float32>("/obstacle_front", 10);

  spin();

  return 0;
}

float get_minimum(vector<float> data, int debut, int fin, int *indice_min) {

  float min = FLT_MAX;

  for (int i = debut; i <= fin; i++) {
    if (data[i] < min && data[i] > 0.0) {
      min = data[i];
      *indice_min = i;
    }
  }
  return std::min(10.0f, min);
}