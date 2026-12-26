<p align="center"><img src="docs/images/banner.webp" alt="Le robot porte un plateau avec un portoir de tubes" width="100%"></p>

<p align="center">
  <a href="README.md">English version</a> ·
  <a href="#la-mission">La mission</a> ·
  <a href="#comment-ça-marche">Comment ça marche</a> ·
  <a href="#interface-web">Interface web</a> ·
  <a href="#installation">Installation</a> ·
  <a href="#résultats-et-limites">Résultats et limites</a>
</p>

Un TurtleBot2 qui prend des portoirs de tubes, les transporte de salle en salle et les dépose, sans personne aux commandes. Il se repère avec un LiDAR, s'aligne devant chaque station avec une caméra, déplace le portoir avec un petit bras élévateur, puis retourne sur son chargeur à la fin de la tournée. Le personnel le commande depuis une page web.

C'est un projet étudiant de robotique, testé dans un bâtiment d'école avec des tubes de démonstration. Ce n'est pas un dispositif médical.

<p align="center"><img src="docs/images/mission-replay.gif" alt="Animation de la mission complète sur la carte du bâtiment" width="100%"></p>
<p align="center"><sub>La tournée complète sur la carte construite par le robot avec son LiDAR. Le trajet est calculé pour cette animation ; ce n'est pas un enregistrement.</sub></p>

## La mission

Le robot apporte un portoir vide au premier labo, prend le portoir plein qui l'attend, le livre au deuxième labo et retourne se charger. Chaque station est un bac bleu posé sur un support, avec un marqueur ArUco au mur juste au-dessus.

<p align="center"><img src="docs/images/stations.webp" alt="Les quatre stations et leurs marqueurs ArUco détectés" width="100%"></p>

| Arrêt | Marqueur | Action |
|---|---|---|
| Stockage | 0 | Prend un portoir vide |
| Labo 1, premier bac | 1 | Dépose le portoir vide |
| Labo 1, deuxième bac | 2 | Prend un portoir plein |
| Labo 2 | 3 | Dépose le portoir plein |
| Chargeur | aucun | S'accoste par infrarouge et se charge |

Si le robot ne peut pas atteindre un arrêt, il lance une alerte et essaie de retourner seul à son chargeur.

<p align="center"><img src="docs/images/doorway.gif" alt="Le robot sort d'une salle par une porte, à côté de la vue RViz" width="82%"></p>
<p align="center"><sub>Sortie de la salle de départ, vitesse x4. À gauche : le robot. À droite : la même porte dans RViz, avec la carte de coût locale et le chemin prévu.</sub></p>

## Comment ça marche

<p align="center"><img src="docs/images/architecture.png" alt="Architecture : navigateur, logiciel du Raspberry Pi, matériel" width="100%"></p>

Tout tourne sur le Raspberry Pi embarqué, sans aucun service en ligne.

**Navigation.** La carte vient de SLAM Toolbox. AMCL y localise le robot, Nav2 calcule le chemin avec NavFn et le suit avec Regulated Pure Pursuit. Quand le bras porte un plateau, le programme de mission indique à Nav2 que le robot est devenu plus long et plus large.

**Accostage à une station.** Nav2 arrive à quelques centimètres près, ce qui ne suffit pas pour le bras. À partir de 1,2 m environ, la caméra prend le relais.

<p align="center"><img src="docs/images/docking.png" alt="Accostage : arrêt Nav2, courbe, ligne droite, arrêt" width="100%"></p>

Le cap vient des encodeurs des roues, corrigé par la caméra, et le retard de l'image est compensé. Chaque marqueur a sa propre cible, enregistrée une fois avec le robot posé à la main dans la position idéale.

**Le bras.** Un Arduino pilote un rail vertical et un vérin. Le nœud ROS envoie `grasp` ou `deposit` et attend la confirmation du bras avant que le robot reparte.

<table>
<tr>
<td width="46%"><img src="docs/images/charging.jpg" alt="Le robot sur son chargeur, vu de dessus"></td>
<td>

**La charge.** Le chargeur Kobuki émet des faisceaux infrarouges. `kobuki_dock.py` est un portage en Python de l'algorithme officiel de Kobuki, écrit parce que le paquet d'origine ne se compilait pas sur cette installation.

Deux choses ont été ajoutées. La base ignore une partie des petites vitesses, donc chaque commande est corrigée avec une table de réponse mesurée. Et si le robot touche le chargeur sans charger, il tourne doucement sur place jusqu'à ce que les contacts se touchent.

</td>
</tr>
</table>

Les problèmes rencontrés et leurs solutions sont dans les [notes techniques](docs/engineering-notes.md) (en anglais).

## Interface web

Le robot sert son propre site sur le réseau local, en français et en anglais.

<p align="center"><img src="docs/images/web-dashboard.png" alt="Tableau de bord avec position en direct et batterie" width="100%"></p>

**Pour les soignants**, sans mot de passe : voir l'état du robot, lancer une tournée, la suivre étape par étape, regarder par sa caméra.

<table>
<tr>
<td width="64%"><img src="docs/images/web-mission.png" alt="Page mission avec carte et progression"></td>
<td><img src="docs/images/web-start.png" alt="Vérifications avant le départ"><br><br>Quelques vérifications sont demandées avant chaque départ. L'arrêt d'urgence reste visible sur toutes les pages.</td>
</tr>
</table>

<p align="center"><img src="docs/images/web-camera.png" alt="Page de la caméra en direct" width="80%"></p>

**Pour les techniciens**, avec un code : créer une carte en conduisant le robot, placer les stations, choisir l'action du bras à chacune et calibrer son marqueur. Sans terminal et sans connaître ROS.

<p align="center"><img src="docs/images/web-maps.png" alt="Gestion des cartes" width="100%"></p>
<p align="center"><img src="docs/images/web-stations.png" alt="Réglage des stations et calibration" width="100%"></p>

## Matériel

<p align="center"><img src="docs/images/hardware.webp" alt="Photo annotée du robot" width="100%"></p>

| Élément | Rôle |
|---|---|
| TurtleBot2 (base Kobuki) | Roues, encodeurs, pare-chocs, récepteurs infrarouges, contacts de charge |
| Raspberry Pi 5 | Fait tourner tout le logiciel |
| RPLIDAR A1 | Cartographie et localisation |
| Intel RealSense D435 | Détection des marqueurs (image couleur seulement) |
| Arduino, carte moteur, rail, vérin | Bras élévateur |
| Plateau en mousse, environ 35 × 15 × 7 cm | Porte un portoir |
| Quatre marqueurs ArUco de 10 cm, `DICT_4X4_50` | Un par station |

<p align="center"><img src="docs/images/station-kit.jpg" alt="Éléments des stations : bacs, marqueurs, plateaux, portoirs, supports" width="62%"></p>

## Installation

Il faut un TurtleBot2 avec le matériel ci-dessus, Ubuntu 24.04 et ROS 2 Jazzy.

**1. Installer les paquets**

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-rplidar-ros ros-jazzy-realsense2-camera ros-jazzy-cv-bridge \
  python3-opencv python3-yaml python3-numpy tmux
```

Le pilote Kobuki ([kobuki_ros](https://github.com/kobuki-base/kobuki_ros)) se compile dans `~/kobuki_ws`, et le paquet du bras dans `~/ros2_ws`. Le lanceur charge aussi `~/turtlebot2_ws` pour la caméra. Les ports série doivent s'appeler `/dev/kobuki` et `/dev/rplidar`.

**2. Copier le projet sur le robot**

```bash
git clone https://github.com/ayoubihadi/hospital-sample-robot.git
cd hospital-sample-robot
bash install.sh          # copie tout dans ~/turtlebot2_config
```

**3. Démarrer le robot, posé sur son chargeur**

```bash
cd ~/turtlebot2_config
bash tb2_all.sh start    # un seul écran tmux, une case par composant
```

**4. Lancer une mission**

Depuis le site :

```bash
python3 ihm_robot.py     # puis ouvrir http://ADRESSE_DU_ROBOT:8080
```

Ou depuis le terminal :

```bash
python3 nav_cycle.py                                            # affiche le plan, rien ne bouge
python3 nav_cycle.py --go --aruco --curve --arm --charge --wait 0   # mission complète
```

La carte, les stations et les cibles des marqueurs dans `config/` sont celles de notre bâtiment. Créez les vôtres depuis l'espace technique du site avant de lancer une mission.

## Dépôt

| Dossier | Contenu |
|---|---|
| [`robot/`](robot) | Mission, accostages, lanceur, pont Nav2 vers Kobuki |
| [`web/`](web) | Interface web, un seul fichier Python |
| [`arm/`](arm) | Paquet ROS 2 qui parle à l'Arduino |
| [`config/`](config) | Réglages Nav2 et SLAM, carte, stations, cibles |
| [`docs/`](docs) | Notes techniques et images |

## Résultats et limites

| Point | Mesuré ou observé |
|---|---|
| Position latérale à une station | Environ ±1 cm |
| Odométrie des roues | Juste à 2 % environ |
| Fermeture de boucle de la carte | 3 cm et 4° |
| Mission complète avec le bras | Faite sur le vrai robot |

Limites connues :

- **La sécurité face aux obstacles n'est pas terminée.** Les vitesses arrivent à la base avant le Collision Monitor de Nav2, et le test de collision du suivi de chemin est coupé quand le bras porte un plateau. Quelqu'un doit surveiller le robot, avec l'arrêt physique à portée de main.
- **La charge** marche mieux quand le robot arrive au centre ou légèrement d'un côté. Le point d'approche est décalé pour cette raison, et un contact peut encore être raté.
- **La dépose** dépend de la position à ±1 cm. Un siège en entonnoir dans chaque bac donnerait plus de marge.
- Un trajet simple entre deux stations au choix n'existe pas encore.

## Licence et crédits

Code sous [licence MIT](LICENSE). `kobuki_dock.py` est adapté de [kobuki_core](https://github.com/kobuki-base/kobuki_core) de Yujin Robot, sous licence BSD : voir les [mentions des logiciels tiers](THIRD_PARTY_NOTICES.md).

Réalisé avec ROS 2, Nav2, SLAM Toolbox et OpenCV.
