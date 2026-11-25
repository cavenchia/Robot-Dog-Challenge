#!/usr/bin/env bash
# deploy.sh: copy this workspace to the group computer on the robot's NUC, build it, and
# (optionally) launch it detached (tmux if the robot has it, else setsid + log file) so it survives Wi-Fi drops.
#
# Run from WSL (or any Linux shell) anywhere inside the workspace:
#
#   tools/deploy.sh                       # copy + build (no launch)
#   tools/deploy.sh --check               # copy + build + preflight (robot_check.py)
#   tools/deploy.sh --launch dry          # copy + build + launch detector/crossing with dry_run:=true
#   tools/deploy.sh --launch live         # same, gait switches enabled (no mission: send goals yourself)
#   tools/deploy.sh --launch mission:src/lite3_obstacle_crossing/config/mission_example.yaml   # copy that mission and run it
#   tools/deploy.sh --launch nav          # robot.launch.py: lab base layer without its SLAM/Nav2 + our SLAM/Nav2
#   tools/deploy.sh --robot --launch dry  # the same plus detector/crossing (dry/live/mission all take --robot)
#   tools/deploy.sh --launch nav --launch-args "cmd_vel_out:=/nav_vel lab_drop:=my_slam"   # extra launch args
#   tools/deploy.sh --lab-report          # what robot.launch.py would keep/drop from the lab launch (starts nothing)
#   tools/deploy.sh --fetch-lab           # copy the lab's lite3_launcher (launch + config, no maps) to notes/lab_launcher/
#   tools/deploy.sh --attach              # watch the running launch (Ctrl-b d to detach)
#   tools/deploy.sh --stop                # stop the launch (Ctrl-C in tmux, then kill)
#
# Without --robot/nav, dry/live/mission start only obstacle_crossing.launch.py and expect the lab
# launch (or robot.launch.py) to be running already.
#   tools/deploy.sh --hotspot ...         # robot's own Wi-Fi: 192.168.1.84 instead of 192.168.10.84
#
# Settings (flags win over environment variables):
#   LITE3_HOST    ssh target                 default: lite3 if ~/.ssh/config has it, else user@192.168.10.84
#   LITE3_WS      workspace on the robot      default: ~/ros2_ws
#   LITE3_DOMAIN  ROS_DOMAIN_ID               default: 14
#
# What gets copied: src/lite3_obstacle_msgs, src/lite3_obstacle_crossing, src/lite3_navigation (and with --sim,
# src/lite3_crossing_sim), plus tools/. Never test_support/nav2_msgs (cloud-only stand-in).
# The previous copy of each package is kept in <ws>/.deploy_backup/<time>/ (last 5 kept), so a
# bad deploy can be rolled back with --rollback.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_LOCAL="$(cd "$HERE/.." && pwd)"

GROUP_IP_RI=192.168.10.84
GROUP_IP_HOTSPOT=192.168.1.84
SSH_USER=user
if [[ -n "${LITE3_HOST:-}" ]]; then HOST="$LITE3_HOST"
elif grep -qsE '^\s*Host\s+(.*\s)?lite3(\s|$)' "$HOME/.ssh/config"; then HOST=lite3
else HOST="$SSH_USER@$GROUP_IP_RI"; fi
REMOTE_WS="${LITE3_WS:-~/ros2_ws}"
DOMAIN="${LITE3_DOMAIN:-14}"
SESSION=lite3x

PKGS=(lite3_obstacle_msgs lite3_obstacle_crossing lite3_navigation)
WITH_SIM=0
WITH_TI=0
DO_COPY=1
DO_BUILD=1
DO_CHECK=0
LAUNCH=none
ACTION=deploy
DRY=0
CLEAN=0
ROBOT=0
LAUNCH_ARGS=""

usage() { sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit "${1:-0}"; }
die() { echo "deploy: $*" >&2; exit 1; }
say() { printf '\033[1;36m==>\033[0m %s\n' "$*"; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    -H|--host) HOST="$2"; shift 2 ;;
    --hotspot) if grep -qsE '^\s*Host\s+(.*\s)?lite3-hotspot(\s|$)' "$HOME/.ssh/config"; then HOST=lite3-hotspot
               else HOST="$SSH_USER@$GROUP_IP_HOTSPOT"; fi; shift ;;
    -w|--remote-ws) REMOTE_WS="$2"; shift 2 ;;
    --domain) DOMAIN="$2"; shift 2 ;;
    --sim) WITH_SIM=1; shift ;;
    --transfer-interfaces) WITH_TI=1; shift ;;
    --no-copy) DO_COPY=0; shift ;;
    --no-build) DO_BUILD=0; shift ;;
    --clean) CLEAN=1; shift ;;
    --check) DO_CHECK=1; shift ;;
    --launch) LAUNCH="$2"; shift 2 ;;
    --launch-args) LAUNCH_ARGS="$2"; shift 2 ;;
    --robot) ROBOT=1; shift ;;
    --lab-report) ACTION=labreport; shift ;;
    --fetch-lab) ACTION=fetchlab; shift ;;
    --attach) ACTION=attach; shift ;;
    --stop) ACTION=stop; shift ;;
    --status) ACTION=status; shift ;;
    --logs) ACTION=logs; shift ;;
    --rollback) ACTION=rollback; shift ;;
    --shell) ACTION=shell; shift ;;
    -n|--dry-run) DRY=1; shift ;;
    -h|--help) usage 0 ;;
    *) echo "unknown option: $1" >&2; usage 1 ;;
  esac
done
[[ $WITH_SIM == 1 ]] && PKGS+=(lite3_crossing_sim)

case "$LAUNCH" in
  none|dry|live) MISSION_LOCAL="" ;;
  nav) MISSION_LOCAL=""; ROBOT=1 ;;
  mission:*) MISSION_LOCAL="${LAUNCH#mission:}"
    [[ -f "$MISSION_LOCAL" ]] || MISSION_LOCAL="$WS_LOCAL/$MISSION_LOCAL"
    [[ -f "$MISSION_LOCAL" ]] || die "mission file not found: ${LAUNCH#mission:}" ;;
  *) die "--launch must be none, nav, dry, live or mission:FILE" ;;
esac

# One ssh connection reused for every step: one password prompt at most, and fast.
CTL="${XDG_RUNTIME_DIR:-/tmp}/lite3-deploy-$$"
SSH=(ssh -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=3
     -o ControlMaster=auto -o "ControlPath=$CTL" -o ControlPersist=120)
cleanup() { ssh -o "ControlPath=$CTL" -O exit "$HOST" >/dev/null 2>&1 || true; }
trap cleanup EXIT
run() { if [[ $DRY == 1 ]]; then echo "[dry-run] $*"; else "$@"; fi; }

# The remote side runs bash with the environment the group computer's ~/.bashrc sets up
# (ROS distro, domain, lab workspace), without needing an interactive shell.
REMOTE_PRELUDE=$(cat <<EOF
set -eo pipefail
WS=$REMOTE_WS; WS=\${WS/#\~/\$HOME}
DOMAIN=$DOMAIN
SESSION=$SESSION
src_bashrc() {
  # Ubuntu's .bashrc returns early when not interactive; replay just its source/export lines.
  [[ -f ~/.bashrc ]] || return 0
  while IFS= read -r line; do eval "\$line" >/dev/null 2>&1 || true
  done < <(grep -E '^[[:space:]]*(export[[:space:]]+[A-Za-z_]+=|source[[:space:]]|\.[[:space:]])' ~/.bashrc)
}
set +u; src_bashrc
if [[ -z "\${ROS_DISTRO:-}" ]]; then
  for d in humble jazzy iron rolling; do [[ -f /opt/ros/\$d/setup.bash ]] && { source /opt/ros/\$d/setup.bash; break; }; done
fi
[[ -n "\${ROS_DISTRO:-}" ]] || { echo "no ROS found under /opt/ros on \$(hostname)"; exit 1; }
if [[ "\${ROS_DOMAIN_ID:-}" != "\$DOMAIN" ]]; then
  echo "note: ~/.bashrc on \$(hostname) has ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-unset}; using \$DOMAIN"
  export ROS_DOMAIN_ID=\$DOMAIN
fi
orphans() {
  # pids matching \$1 whose parent is gone (re-parented to init or a systemd --user subreaper).
  # Everyone logs into the group computer as the same user, so only ORPHANS are ours to clear:
  # a launch someone started by hand still has its shell as parent and is left alone.
  local p pp pc
  for p in \$(pgrep -u "\$USER" -f "\$1"); do
    pp=\$(ps -o ppid= -p \$p 2>/dev/null | tr -d ' ') || continue
    pc=\$(ps -o comm= -p "\$pp" 2>/dev/null)
    if [[ "\$pp" == 1 || "\$pc" == systemd ]]; then echo \$p; fi
  done
}
kill_leftovers() {
  # ROS nodes a stopped launch left running (Nav2 respawn, orphans of a killed tmux session):
  # this user's processes from our workspace, Nav2, SLAM and FAST-LIO. A new launch's lifecycle
  # manager would otherwise talk to the old, already configured Nav2 servers (22 Nov).
  local pat="\$WS/install/|/opt/ros/\$ROS_DISTRO/lib/(nav2_|slam_toolbox|twist_mux)|fastlio_mapping|lite3_launcher/lib/"
  # the launches themselves first: a launch that survived its tmux session keeps respawning
  # its Nav2 nodes (five robot.launch.py were running at once on 22 Nov)
  local lpat="ros2 launch (lite3_navigation|lite3_obstacle_crossing|lite3_launcher) "
  local L N
  L=\$(orphans "\$lpat")
  if [[ -n "\$L" ]]; then
    kill -INT \$L 2>/dev/null || true; sleep 5
    kill -KILL \$L 2>/dev/null || true
    echo "    stopped leftover launches (\$(echo \$L | wc -w))"
  fi
  N=\$(orphans "\$pat")
  if [[ -n "\$N" ]]; then
    kill -INT \$N 2>/dev/null || true; sleep 3
    kill -KILL \$N 2>/dev/null || true
    echo "    cleared leftover nodes of the previous launch (\$(echo \$N | wc -w))"
  fi
  local others
  others=\$(pgrep -u "\$USER" -fc "\$lpat" || true)
  if [[ "\${others:-0}" != 0 ]]; then
    echo "    note: \$others other launch(es) still running from someone's terminal (not touched):"
    pgrep -u "\$USER" -af "\$lpat" | cut -c1-120 | sed 's/^/      /'
  fi
}
EOF
)

remote() {  # remote "script"  (runs with the prelude)
  if [[ $DRY == 1 ]]; then echo "[dry-run] on $HOST:"; echo "$1" | sed 's/^/    /'; return 0; fi
  "${SSH[@]}" "$HOST" "bash -s" <<<"$REMOTE_PRELUDE
$1"
}

connect() {
  [[ $DRY == 1 ]] && return 0
  say "connecting to $HOST"
  if ! "${SSH[@]}" -o BatchMode=yes "$HOST" true 2>/dev/null; then
    # no key yet (or wrong host): try once with a password prompt
    "${SSH[@]}" "$HOST" true || die "cannot ssh to $HOST.
  - On RI_network? Laptop must be on the same Wi-Fi as the robot. Try: ping ${HOST#*@}
  - On the robot's hotspot? Use --hotspot.
  - 'Host key verification failed'? The group computer was rebuilt: ssh-keygen -R ${HOST#*@}
  - Tip: run tools/laptop/setup_wsl_humble.sh --copy-key once so you never type the password."
  fi
}

case "$ACTION" in
  attach) connect; exec "${SSH[@]}" -t "$HOST" "if command -v tmux >/dev/null; then tmux attach -t $SESSION || echo 'nothing running (tmux session $SESSION not found)';
    else f=\$(ls -t $REMOTE_WS/lite3_logs/launch_*.log 2>/dev/null | head -1); [[ -n \"\$f\" ]] && { echo \"== \$f (Ctrl-C stops watching, not the launch)\"; tail -n 40 -f \"\$f\"; } || echo 'no launch log yet'; fi" ;;
  shell) connect; exec "${SSH[@]}" -t "$HOST" "cd $REMOTE_WS 2>/dev/null; exec bash -l" ;;
  stop) connect; remote '
    PIDF="$WS/lite3_logs/launch.pid"
    if command -v tmux >/dev/null && tmux has-session -t $SESSION 2>/dev/null; then
      tmux send-keys -t $SESSION C-c
      for i in $(seq 15); do pgrep -u "$USER" -f "ros2 launch" >/dev/null || break; sleep 1; done
      tmux kill-session -t $SESSION 2>/dev/null || true
      kill_leftovers
      echo "stopped $SESSION"
    elif [[ -f "$PIDF" ]] && kill -0 "$(cat "$PIDF")" 2>/dev/null; then
      # no tmux: the launch runs in its own process group (setsid), Ctrl-C it as a whole
      kill -INT -- "-$(cat "$PIDF")" 2>/dev/null; sleep 5
      kill -TERM -- "-$(cat "$PIDF")" 2>/dev/null || true
      kill_leftovers
      rm -f "$PIDF"; echo "stopped the launch"
    else echo "nothing running"; fi'
    exit 0 ;;
  status) connect; remote '
    echo "host: $(hostname)  ROS_DISTRO=$ROS_DISTRO  ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
    cat "$WS/.lite3_deploy_info" 2>/dev/null || echo "no deploy info in $WS"
    if command -v tmux >/dev/null && tmux has-session -t $SESSION 2>/dev/null; then echo "launch: running (tmux $SESSION)"
    elif [[ -f "$WS/lite3_logs/launch.pid" ]] && kill -0 "$(cat "$WS/lite3_logs/launch.pid")" 2>/dev/null; then echo "launch: running (pid $(cat "$WS/lite3_logs/launch.pid"))"
    else echo "launch: not running"; fi
    echo "load: $(cut -d" " -f1-3 /proc/loadavg)   free: $(free -m | awk "/Mem/{print \$7}") MB"'
    exit 0 ;;
  logs) connect; remote 'f=$(ls -t "$WS"/lite3_logs/*.log 2>/dev/null | head -1); [[ -n "$f" ]] && { echo "== $f"; tail -n 80 "$f"; } || echo "no logs yet"'
    exit 0 ;;
  labreport) connect
    # same --launch-args as for the launch: lab_args/lab_drop/lab_keep are what the report needs
    OPTS=""
    for a in $LAUNCH_ARGS; do case "$a" in
      lab_args:=*) OPTS+=" --args '${a#lab_args:=}'" ;;
      lab_drop:=*) OPTS+=" --drop '${a#lab_drop:=}'" ;;
      lab_keep:=*) OPTS+=" --keep '${a#lab_keep:=}'" ;;
      lab_launch:=*) OPTS+=" --launch '${a#lab_launch:=}'" ;;
    esac; done
    remote "
    source \"\$WS/install/setup.bash\"
    ros2 run lite3_navigation lab_launch_report $OPTS || true"
    exit 0 ;;
  fetchlab) connect
    DEST="$WS_LOCAL/notes/lab_launcher"
    say "copying lite3_launcher (launch, config, params; no maps or builds) to $DEST"
    mkdir -p "$DEST"
    run "${SSH[@]}" "$HOST" 'set -e; WS='"$REMOTE_WS"'; WS=${WS/#\~/$HOME}
      d=$(ls -d "$WS"/src/lite3_launcher "$WS"/src/*/lite3_launcher 2>/dev/null | head -1)
      [ -n "$d" ] || { echo "lite3_launcher not found under $WS/src" >&2; exit 1; }
      cd "$d" && tar -czf - --exclude=maps --exclude="*.pgm" --exclude="*.png" --exclude="*.db" \
        --exclude="*.stl" --exclude="*.dae" --exclude=__pycache__ .' | tar -xzf - -C "$DEST"
    find "$DEST" -type f | sed "s|$WS_LOCAL/||" | head -50
    echo "    commit what is useful: git add notes/lab_launcher"
    exit 0 ;;
  rollback) connect; remote '
    b=$(ls -1d "$WS"/.deploy_backup/*/ 2>/dev/null | tail -1); [[ -n "$b" ]] || { echo "no backup to roll back to"; exit 1; }
    echo "restoring $b"
    for p in "$b"*/; do n=$(basename "$p"); rm -rf "$WS/src/$n"; mv "$p" "$WS/src/$n"; done
    rmdir "$b"
    cd "$WS" && colcon build --symlink-install --packages-select lite3_obstacle_msgs lite3_obstacle_crossing 2>&1 | tail -5'
    exit 0 ;;
esac

# ---------------------------------------------------------------------- local checks
say "workspace: $WS_LOCAL"
for p in "${PKGS[@]}"; do [[ -d "$WS_LOCAL/src/$p" ]] || die "missing src/$p"; done
if command -v python3 >/dev/null; then
  python3 - "$WS_LOCAL" <<'PY' || die "fix the errors above before deploying"
import pathlib, sys
ws = pathlib.Path(sys.argv[1]); bad = 0
for f in list((ws / 'src').rglob('*.py')) + list((ws / 'tools').glob('*.py')):
    try: compile(f.read_text(), str(f), 'exec')
    except SyntaxError as e: print(f'{f}:{e.lineno}: {e.msg}'); bad += 1
try:
    import yaml
    for f in (ws / 'src').rglob('*.yaml'):
        try: yaml.safe_load(f.read_text())
        except yaml.YAMLError as e: print(f'{f}: {e}'); bad += 1
except ImportError: pass
sys.exit(1 if bad else 0)
PY
  echo "    python and yaml files parse"
fi

connect

# ---------------------------------------------------------------------- copy
STAMP=$(date +%Y%m%d-%H%M%S)
if [[ $DO_COPY == 1 ]]; then
  COPY=("${PKGS[@]/#/src/}" tools)
  [[ $WITH_TI == 1 ]] && COPY+=(test_support/transfer_interfaces)
  say "copying ${COPY[*]}"
  TARBALL=$(mktemp --suffix=.tgz)
  tar -C "$WS_LOCAL" --exclude=__pycache__ --exclude=.pytest_cache --exclude='*.pyc' \
      -czf "$TARBALL" "${COPY[@]}"
  SUM=$(sha1sum "$TARBALL" | cut -c1-10)
  echo "    $(du -h "$TARBALL" | cut -f1) archive, sha1 $SUM"
  run "${SSH[@]}" "$HOST" "mkdir -p /tmp/lite3_stage_$STAMP && tar -xzf - -C /tmp/lite3_stage_$STAMP" <"$TARBALL"
  if [[ -n "$MISSION_LOCAL" ]]; then
    run "${SSH[@]}" "$HOST" "mkdir -p $REMOTE_WS/missions && cat > $REMOTE_WS/missions/$(basename "$MISSION_LOCAL")" <"$MISSION_LOCAL"
  fi
  rm -f "$TARBALL"
  remote "
    STAGE=/tmp/lite3_stage_$STAMP
    mkdir -p \"\$WS/src\" \"\$WS/.deploy_backup/$STAMP\"
    for p in \$(ls \"\$STAGE/src\") \$( [[ -d \$STAGE/test_support ]] && ls \"\$STAGE/test_support\"); do
      from=\"\$STAGE/src/\$p\"; [[ -d \$from ]] || from=\"\$STAGE/test_support/\$p\"
      [[ -d \"\$WS/src/\$p\" ]] && mv \"\$WS/src/\$p\" \"\$WS/.deploy_backup/$STAMP/\"
      mv \"\$from\" \"\$WS/src/\$p\"
    done
    rm -rf \"\$WS/lite3_tools\"; mv \"\$STAGE/tools\" \"\$WS/lite3_tools\"; chmod +x \"\$WS\"/lite3_tools/*.sh \"\$WS\"/lite3_tools/*.py
    rm -rf \"\$STAGE\"
    rmdir \"\$WS/.deploy_backup/$STAMP\" 2>/dev/null || true
    ls -1d \"\$WS\"/.deploy_backup/*/ 2>/dev/null | head -n -5 | xargs -r rm -rf || true
    printf 'deployed %s from %s (sha1 %s)\n' \"$STAMP\" \"$(hostname)\" \"$SUM\" > \"\$WS/.lite3_deploy_info\"
    echo \"    copied to \$WS/src on \$(hostname)\""
fi

# ---------------------------------------------------------------------- build
if [[ $DO_BUILD == 1 ]]; then
  say "building on the robot"
  BUILD_PKGS="${PKGS[*]}"
  [[ $WITH_TI == 1 ]] && BUILD_PKGS="transfer_interfaces $BUILD_PKGS"
  remote "
    cd \"\$WS\"
    [[ -f install/setup.bash ]] && source install/setup.bash
    missing=0
    if ! python3 -c 'import transfer_interfaces.msg' 2>/dev/null && [[ ! -d src/transfer_interfaces ]]; then
      echo 'transfer_interfaces not found: rerun with --transfer-interfaces (copies DEEP'\''s package from test_support)'; missing=1
    fi
    if ! python3 -c 'import nav2_msgs.action' 2>/dev/null; then
      echo 'nav2_msgs not found: Nav2 is not installed/sourced here (never copy the test_support stand-in)'; missing=1
    fi
    [[ \$missing == 0 ]] || exit 1
    if [[ $CLEAN == 1 ]]; then rm -rf build/{${BUILD_PKGS// /,}} install/{${BUILD_PKGS// /,}}; fi
    t0=\$(date +%s)
    colcon build --symlink-install --packages-select $BUILD_PKGS --event-handlers console_cohesion- 2>&1 | tail -n 12
    echo \"    built in \$(( \$(date +%s) - t0 )) s with ROS \$ROS_DISTRO\"
    grep -qs 'ros2_ws/install/setup.bash' ~/.bashrc || echo 'tip: add \"source \$WS/install/setup.bash\" to ~/.bashrc on the robot'
  "
fi

# ---------------------------------------------------------------------- preflight
if [[ $DO_CHECK == 1 ]]; then
  say "preflight check (listens only, sends nothing)"
  remote "
    source \"\$WS/install/setup.bash\"
    mkdir -p \"\$WS/lite3_logs\"
    python3 \"\$WS/lite3_tools/robot_check.py\" --save \"\$WS/lite3_logs/check_$STAMP.md\"
  " || echo "preflight reported failures (see above). Fix them before launching."
fi

# ---------------------------------------------------------------------- launch
if [[ "$LAUNCH" != none ]]; then
  case "$LAUNCH" in
    nav) ARGS="" ;;
    dry) ARGS="dry_run:=true" ;;
    live) ARGS="dry_run:=false" ;;
    mission:*) ARGS="dry_run:=false mission:=\$WS/missions/$(basename "$MISSION_LOCAL")" ;;
  esac
  if [[ $ROBOT == 1 ]]; then
    PKGFILE="lite3_navigation robot.launch.py"
    [[ $LAUNCH != nav ]] && ARGS="crossing:=true $ARGS"
  else
    PKGFILE="lite3_obstacle_crossing obstacle_crossing.launch.py"
  fi
  ARGS="$ARGS $LAUNCH_ARGS"
  # Code switches read from the environment (LITE3_HSTEP_FRONT=0.05, LITE3_GAP_WALK_ON=false, ...):
  # any LITE3_* set on the laptop is exported on the VC for this launch, except deploy's own.
  ENVS=""
  while IFS='=' read -r k v; do
    # laptop-side settings (deploy's own, and LITE3_WS_LOCAL / LITE3_SKIP_APT from
    # tools/laptop/setup_wsl_humble.sh's ~/.bashrc block) are not code switches
    case "$k" in LITE3_HOST|LITE3_WS|LITE3_DOMAIN|LITE3_WS_LOCAL|LITE3_SKIP_APT) continue ;; esac
    if [[ ! "$v" =~ ^[A-Za-z0-9._,:+/=-]*$ ]]; then
      echo "    not passing $k to the VC (characters a shell would read): $v"; continue
    fi
    ENVS="${ENVS}export $k=$v; "
  done < <(env | grep -E '^LITE3_[A-Z0-9_]+=' | sort)
  say "launching ${PKGFILE#* } $ARGS"
  [[ -n "$ENVS" ]] && echo "    with ${ENVS//export /}"
  [[ $ROBOT == 1 ]] && echo "    this starts the lab base layer itself: stop any lite3_launcher lite3.launch.py first"
  remote "
    mkdir -p \"\$WS/lite3_logs\"
    LOG=\"\$WS/lite3_logs/launch_$STAMP.log\"
    PIDF=\"\$WS/lite3_logs/launch.pid\"
    CMD=\"export ROS_DOMAIN_ID=\$DOMAIN; ${ENVS}source \$WS/install/setup.bash; ros2 launch $PKGFILE $ARGS\"
    if command -v tmux >/dev/null; then
      if tmux has-session -t \$SESSION 2>/dev/null; then
        # Ctrl-C first and wait for ros2 launch to end: killing the tmux session straight away
        # left the old Nav2 nodes running (22 Nov), and the new lifecycle manager then
        # configured those instead ('Failed to change state for node: controller_server')
        tmux send-keys -t \$SESSION C-c
        for i in \$(seq 15); do pgrep -u \"\$USER\" -f 'ros2 launch' >/dev/null || break; sleep 1; done
        tmux kill-session -t \$SESSION 2>/dev/null || true
        echo '    stopped the previous launch'
      fi
      kill_leftovers
      tmux new-session -d -s \$SESSION -x 200 -y 50
      tmux send-keys -t \$SESSION \"\$CMD 2>&1 | tee \$LOG\" C-m
      sleep 4
      OUT=\$(tmux capture-pane -p -t \$SESSION)
    else
      # no tmux on the group computer (unit 07, 2026-11-13): run it detached in its own process
      # group, logging to the file; --attach tails the log and --stop Ctrl-Cs the group
      if [[ -f \"\$PIDF\" ]] && kill -0 \"\$(cat \"\$PIDF\")\" 2>/dev/null; then
        kill -INT -- \"-\$(cat \"\$PIDF\")\" 2>/dev/null; sleep 5; echo '    stopped the previous launch'
      fi
      kill_leftovers
      setsid nohup bash -c \"\$CMD\" >\"\$LOG\" 2>&1 < /dev/null &
      echo \$! >\"\$PIDF\"
      sleep 4
      OUT=\$(tail -n 40 \"\$LOG\")
    fi
    if echo \"\$OUT\" | grep -qiE 'error|exception|traceback'; then
      echo \"\$OUT\" | tail -n 20; echo 'launch shows errors (above)'; exit 1
    fi
    echo \"    running. log: \$LOG\"
  "
  echo "    watch:  tools/deploy.sh --attach   (tmux: detach with Ctrl-b then d; no tmux: Ctrl-C stops watching only)"
  echo "    stop:   tools/deploy.sh --stop      (or the remote: switch to manual mode)"
fi
say "done"
