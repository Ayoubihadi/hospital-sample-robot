#!/usr/bin/env bash
# Lanceur UNIQUE du TurtleBot2 : tout est lance dans UN SEUL ecran tmux, chaque composant dans sa case.
# Les commandes, les environnements ROS et l'ordre sont EXACTEMENT ceux de ta liste (1 Kobuki ... 9 pose initiale + bras + camera).
#
#   bash tb2_all.sh start        lance tout, dans l'ordre, avec verifications, puis affiche l'ecran
#   bash tb2_all.sh attach       reaffiche l'ecran (apres l'avoir quitte avec Ctrl+B puis d)
#   bash tb2_all.sh status       etat des cases
#   bash tb2_all.sh stop         arrete tout proprement
# Options de start :  --no-arm (sans le noeud du bras)   --no-camera (sans la camera)
#
# Dans tmux : la souris marche (clic = changer de case, molette = remonter le texte).
#   Ctrl+B puis z = agrandir / reduire la case ; Ctrl+B puis d = quitter l'ecran SANS arreter ; fleches = changer de case.
# Ensuite, dans la case COMMANDE : cd ~/turtlebot2_config && python3 nav_cycle.py --go --aruco --curve --arm --charge --wait 0
set -o pipefail

SESSION="tb2"
CONFIG="$HOME/turtlebot2_config"
SELF="$(readlink -f "${BASH_SOURCE[0]}")"
PANES_FILE="/tmp/tb2_panes.env"
MAP_YAML="$CONFIG/hadi_map.yaml"
ARM_PORT="/dev/ttyACM0"
NAV2_LOG="$HOME/nav2_run.log"
NAMES=(COMMANDE kobuki lidar tf_laser tf_base camera map_server amcl nav2 bridge bras)

fail() { printf 'ERREUR: %s\n' "$*" >&2; exit 1; }
info() { printf '\n[%s] %s\n' "$(date +%T)" "$*"; }

# environnement ROS identique a tes terminaux
# (comme dans ta liste : Kobuki -> kobuki_ws ; camera -> turtlebot2_ws ; bras -> ros2_ws ; le reste : ROS seul)
ENV_SRC='source /opt/ros/jazzy/setup.bash;'
env_of() {
  case "$1" in
    kobuki) echo 'source /opt/ros/jazzy/setup.bash; source ~/kobuki_ws/install/setup.bash;' ;;
    camera) echo 'source /opt/ros/jazzy/setup.bash; source ~/turtlebot2_ws/install/setup.bash;' ;;
    bras)   echo 'source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash;' ;;
    *)      echo 'source /opt/ros/jazzy/setup.bash;' ;;
  esac
}

# ---------------------------------------------------------------------------------------------
cmd_of() {
  case "$1" in
    lidar)      echo "ros2 launch $CONFIG/rplidar.launch.py" ;;
    kobuki)     echo "ros2 run kobuki_node kobuki_ros_node --ros-args -p device_port:=/dev/kobuki -p use_imu_heading:=true" ;;
    tf_laser)   echo "ros2 run tf2_ros static_transform_publisher --x -0.01615 --y 0.0 --z 0.4313 --roll 0.0 --pitch 0.0 --yaw 0.0 --frame-id base --child-frame-id laser" ;;
    tf_base)    echo "ros2 run tf2_ros static_transform_publisher --x 0.0 --y 0.0 --z 0.0 --roll 0.0 --pitch 0.0 --yaw 3.141592653589793 --frame-id base --child-frame-id base_link" ;;
    camera)     echo "ros2 launch realsense2_camera rs_launch.py enable_color:=true rgb_camera.color_profile:=640x480x30 enable_depth:=false enable_infra:=false enable_infra1:=false enable_infra2:=false pointcloud.enable:=false align_depth.enable:=false enable_sync:=false" ;;
    map_server) echo "ros2 run nav2_map_server map_server --ros-args -p use_sim_time:=false -p yaml_filename:=$MAP_YAML" ;;
    amcl)       echo "/opt/ros/jazzy/lib/nav2_amcl/amcl --ros-args -p use_sim_time:=false -p base_frame_id:=base_link -p odom_frame_id:=odom -p global_frame_id:=map -p scan_topic:=scan" ;;
    nav2)       echo "ros2 launch nav2_bringup navigation_launch.py params_file:=$CONFIG/nav2_rpp_OK.yaml use_sim_time:=false autostart:=true use_composition:=False 2>&1 | tee $NAV2_LOG" ;;
    bridge)     echo "cd $CONFIG && python3 -u nav2_kobuki_bridge.py" ;;
    bras)       echo "ros2 run arm_serial_bridge arm_node --ros-args -p port:=$ARM_PORT" ;;
  esac
}

declare -A PANE
load_panes() {
  [[ -f "$PANES_FILE" ]] || fail "Pas de session (lance : bash $SELF start)."
  local n id
  while IFS== read -r n id; do PANE[$n]="$id"; done < "$PANES_FILE"
}

send() {   # send <case> <commande>
  tmux send-keys -t "${PANE[$1]}" "$(env_of "$1") $2" Enter
}

# ---------------------------------------------------------------------------------------------
start() {
  command -v tmux >/dev/null || fail "tmux manque : sudo apt install tmux"
  tmux has-session -t "$SESSION" 2>/dev/null && fail "Deja lance. Pour voir : bash $SELF attach   Pour arreter : bash $SELF stop"
  local f
  for f in "$MAP_YAML" "$CONFIG/nav2_rpp_OK.yaml" "$CONFIG/nav2_kobuki_bridge.py" "$CONFIG/rplidar.launch.py"; do
    [[ -f "$f" ]] || fail "Fichier manquant : $f"
  done
  [[ -e /dev/kobuki && -e /dev/rplidar ]] || fail "Port Kobuki ou LiDAR absent (/dev/kobuki, /dev/rplidar)."

  : > "$PANES_FILE"
  local name id first=1
  for name in "${NAMES[@]}"; do
    if [[ $first == 1 ]]; then
      id="$(tmux new-session -d -s "$SESSION" -n tout -x 240 -y 70 -c "$CONFIG" -P -F '#{pane_id}')"
      first=0
    else
      id="$(tmux split-window -t "$SESSION:tout" -c "$CONFIG" -P -F '#{pane_id}')"
    fi
    tmux select-layout -t "$SESSION:tout" tiled >/dev/null
    tmux select-pane -t "$id" -T "$name"
    echo "$name=$id" >> "$PANES_FILE"
  done
  tmux set-option -t "$SESSION" mouse on
  tmux set-option -t "$SESSION" history-limit 50000
  tmux set-option -t "$SESSION" pane-border-status top
  tmux set-option -t "$SESSION" pane-border-format ' #{pane_title} '
  tmux set-option -t "$SESSION" remain-on-exit on

  load_panes
  tmux select-pane -t "${PANE[COMMANDE]}"
  tmux send-keys -t "${PANE[COMMANDE]}" "bash '$SELF' _sequence $*" Enter
  [[ -n "${TB2_NO_ATTACH:-}" ]] && return 0
  if [[ -n "${TMUX:-}" ]]; then tmux switch-client -t "$SESSION"; else exec tmux attach -t "$SESSION"; fi
}

# ---------------------------------------------------------------------------------------------
# Tout ce qui suit s'execute DANS la case COMMANDE (tu y vois la progression).
lc_active() {   # lc_active <noeud> : configure puis active un noeud lifecycle (verifie toutes les secondes, max ~50 s)
  local node="$1" i st
  for i in $(seq 1 50); do
    st="$(timeout 10s ros2 lifecycle get "/$node" 2>/dev/null || true)"
    case "$st" in
      active*)       return 0 ;;
      inactive*)     timeout 20s ros2 lifecycle set "/$node" activate >/dev/null 2>&1 ;;
      unconfigured*) timeout 20s ros2 lifecycle set "/$node" configure >/dev/null 2>&1 ;;
      *)             sleep 1 ;;
    esac
  done
  return 1
}

wait_topic() {  # wait_topic <topic> <secondes> [options echo...] : reessaie chaque seconde (ros2 topic echo abandonne
                # tout de suite si le topic n'est pas encore publie) et rend la main des qu'un message arrive
  local end=$((SECONDS + $2))
  until timeout 10s ros2 topic echo "$1" --once "${@:3}" >/dev/null 2>/tmp/tb2_check.log; do
    (( SECONDS >= end )) && { echo "   derniere reponse de ros2 : $(tail -n 2 /tmp/tb2_check.log | tr '\n' ' ' | cut -c1-200)"; return 1; }
    sleep 1
  done
  return 0
}

sequence() {
  eval "$ENV_SRC"
  load_panes
  local USE_ARM=1 USE_CAM=1 a T0=$SECONDS
  for a in "$@"; do
    case "$a" in --no-arm) USE_ARM=0 ;; --no-camera) USE_CAM=0 ;; esac
  done
  cd "$CONFIG" || exit 1
  echo "tb2_all.sh VERSION 10 (ordre et commandes de ta liste ; aucune verification n arrete le lancement)"

  # anciens lancements encore presents ? (verification instantanee)
  local old
  old="$(pgrep -af 'kobuki_ros_node|rplidar|nav2_amcl|nav2_map_server|navigation_launch|realsense2_camera|nav2_kobuki_bridge|arm_node|controller_server|bt_navigator' | grep -v -e tb2_all -e pgrep || true)"
  if [[ -n "$old" ]]; then
    echo "$old" | cut -c1-150 | head -10
    fail "Des composants tournent deja (lancements manuels ?). Arrete-les, puis : bash $SELF stop ; bash $SELF start"
  fi

  info "1-5 : Kobuki, LiDAR, reperes, pont Nav2->Kobuki (+ camera et bras en parallele)"
  send kobuki "$(cmd_of kobuki)"
  send lidar "$(cmd_of lidar)"
  send tf_laser "$(cmd_of tf_laser)"
  send tf_base "$(cmd_of tf_base)"
  send bridge "$(cmd_of bridge)"
  [[ $USE_CAM == 1 ]] && send camera "$(cmd_of camera)"
  [[ $USE_ARM == 1 ]] && send bras "$(cmd_of bras)"

  ros2 daemon start >/dev/null 2>&1          # un seul demarrage du daemon ROS, avant les verifications
  info "Attente de 10 s (le LiDAR met du temps a donner ses premieres donnees)"
  sleep 10
  if wait_topic /scan 45; then info "/scan : OK"; else echo "   ATTENTION : pas de donnees /scan (LiDAR) - on continue quand meme, regarde la case lidar."; fi

  info "6 : serveur de carte"
  send map_server "$(cmd_of map_server)"
  if lc_active map_server; then info "Carte : OK"; else echo "   ATTENTION : map_server non actif - on continue quand meme."; fi

  info "7 : AMCL (reglages d'origine)"
  send amcl "$(cmd_of amcl)"
  lc_active amcl || echo "   ATTENTION : AMCL non actif - on continue quand meme, regarde la case amcl."

  info "8 : Nav2"
  send nav2 "$(cmd_of nav2)"

  info "9 : pose initiale (robot sur le chargeur) : Nav2 attend cette pose pour s'activer, on la donne tout de suite"
  sleep 3
  timeout 20s ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: -0.1065, y: -0.000307, z: 0.0}, orientation: {z: 0.99996, w: 0.00912}}}}" >/dev/null 2>&1 \
    || echo "   (attention : la pose initiale n'a pas pu etre envoyee ; donne-la dans RViz : 2D Pose Estimate)"
  info "Attente de 20 s (Nav2 s'active)"
  sleep 20
  local n
  for n in controller_server planner_server bt_navigator; do
    lc_active "$n" || echo "   ATTENTION : Nav2 ($n) non actif - on continue quand meme, regarde la case nav2."
  done
  wait_topic /amcl_pose 20 --qos-reliability reliable --qos-durability transient_local || echo "   (attention : pas de pose AMCL ; verifie la localisation dans RViz)"
  [[ $USE_CAM == 1 ]] && { wait_topic /camera/camera/color/image_raw 15 || echo "   (attention : pas d'image camera, regarde la case camera)"; }

  info "TOUT EST LANCE en $((SECONDS - T0)) s."
  echo "  Verifie dans RViz que le robot est bien localise, bras rentre, arret physique a portee."
  echo "  Puis lance ICI :"
  echo "     cd ~/turtlebot2_config && python3 nav_cycle.py --go --aruco --curve --arm --charge --wait 0"
  echo "  Voir le debit camera :  ros2 topic hz /camera/camera/color/image_raw"
  exec bash
}

status() {
  tmux has-session -t "$SESSION" 2>/dev/null || { echo "Aucun ecran '$SESSION' (lance : bash $SELF start)"; return; }
  tmux list-panes -t "$SESSION:tout" -F '#{pane_title}: #{?pane_dead,ARRETE,EN COURS}'
}

stop() {
  tmux has-session -t "$SESSION" 2>/dev/null || { echo "Rien a arreter."; return; }
  load_panes 2>/dev/null
  info "Arret (Ctrl+C dans chaque case, dans l'ordre inverse)"
  local n
  for n in bras bridge nav2 amcl map_server camera tf_base tf_laser lidar kobuki COMMANDE; do
    [[ -n "${PANE[$n]:-}" ]] && tmux send-keys -t "${PANE[$n]}" C-c 2>/dev/null
    sleep 1
  done
  sleep 3
  tmux kill-session -t "$SESSION" 2>/dev/null
  rm -f "$PANES_FILE"
  info "Arrete. Si un noeud reste : ros2 node list"
}

case "${1:-}" in
  start)     shift; start "$@" ;;
  _sequence) shift; sequence "$@" ;;
  attach)    if [[ -n "${TMUX:-}" ]]; then tmux switch-client -t "$SESSION"; else exec tmux attach -t "$SESSION"; fi ;;
  status)    status ;;
  stop)      stop ;;
  *) sed -n 2,14p "$SELF" ;;
esac
