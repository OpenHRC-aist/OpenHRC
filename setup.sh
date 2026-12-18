#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_SRC="$(dirname "${SCRIPT_DIR}")"
# REPOS_FILE (ohrc_repos.<distro>.repos) and the apt package names depend on the ROS distro,
# so they are set by resolve_ros_distro below.

# Robot -> repositories (keys in ohrc_repos.<distro>.repos) required for that robot.
ROBOTS=(franka xarm crane_x7 mycobot gen3_lite)
# Additional optional software (not robots), shown in a separate menu.
OPTIONALS=(mujoco)
declare -A ROBOT_REPOS=(
    [franka]="franka_ros2 franka_description"
    [xarm]="xarm_ros2"
    [crane_x7]="crane_x7_ros crane_x7_description"
    [mycobot]="mycobot_ros2 warehouse_ros_mongo"
    [gen3_lite]=""  # From apt binaries if released for the distro, else ros2_kortex from source (resolve_ros_distro).
    [mujoco]=""     # MuJoCo simulator support (not a robot): see ohrc_hw_config/sim.md.
)
MENAGERIE_URL="https://github.com/google-deepmind/mujoco_menagerie.git"
# Only these MuJoCo Menagerie models are checked out (sparse clone).
MENAGERIE_MODELS=(franka_emika_panda franka_fr3)

usage() {
    cat <<EOF
Usage: $(basename "$0") [robot|software ...]

Imports the repositories and dependencies for the selected robots and
additional optional software. Without arguments, interactive menus are shown.
"all" as an argument selects every robot and all optional software.

Robots (pass the name as an argument, or the number in the menu):
  0) all
  1) franka
  2) xarm
  ...

Additional Optional Software (pass the name as an argument, or the letter in the menu):
  a) all
  b) mujoco

"mujoco" installs mujoco_ros2_control and the MuJoCo Menagerie models
used by the Panda and FR3 simulations (see ohrc_hw_config/sim.md).

The ROS distro is taken from \$ROS_DISTRO (source your ROS 2 setup first),
and the repositories from ohrc_repos.<distro>.repos.

Example: $(basename "$0") franka xarm
EOF
}

select_robots() {
    echo "Select the robots to install (space-separated numbers):" >&2
    echo "  0) all [CAUTION: It may take a while to install all robots at once]" >&2
    local i
    for i in "${!ROBOTS[@]}"; do
        printf "  %d) %s\n" "$((i + 1))" "${ROBOTS[$i]}" >&2
    done
    local reply
    read -rp "> " reply
    [[ -z "${reply// /}" || "$reply" =~ ^[[:space:]]*0[[:space:]]*$ ]] && { printf '%s\n' "${ROBOTS[@]}"; return; }
    local picks=()
    for i in $reply; do
        if [[ "$i" =~ ^[0-9]+$ ]] && (( i >= 1 && i <= ${#ROBOTS[@]} )); then
            picks+=("${ROBOTS[$((i - 1))]}")
        else
            echo "Invalid selection: $i" >&2
            return 1
        fi
    done
    printf '%s\n' "${picks[@]}"
}

select_optionals() {
    echo "Select the Additional Optional Software to install (space-separated letters, empty for none):" >&2
    echo "  a) all" >&2
    local i letters=(b c d e f g h i j k l m n o p q r s t u v w x y z)
    for i in "${!OPTIONALS[@]}"; do
        printf "  %s) %s\n" "${letters[$i]}" "${OPTIONALS[$i]}" >&2
    done
    local reply
    read -rp "> " reply
    [[ -z "${reply// /}" ]] && return
    [[ "$reply" =~ ^[[:space:]]*[aA][[:space:]]*$ ]] && { printf '%s\n' "${OPTIONALS[@]}"; return; }
    local picks=() c j found
    for c in $reply; do
        found=
        for j in "${!OPTIONALS[@]}"; do
            [[ "${c,,}" == "${letters[$j]}" ]] && { picks+=("${OPTIONALS[$j]}"); found=1; break; }
        done
        if [[ -z "$found" ]]; then
            echo "Invalid selection: $c" >&2
            return 1
        fi
    done
    [[ ${#picks[@]} -gt 0 ]] && printf '%s\n' "${picks[@]}"
}

select_interactive() {
    local robots optionals
    robots="$(select_robots)" || return 1
    optionals="$(select_optionals)" || return 1
    printf '%s\n' $robots $optionals
}

# Sets ROS_DISTRO (from the environment, or the only distro in /opt/ros), REPOS_FILE and the apt package names.
resolve_ros_distro() {
    if [[ -z "${ROS_DISTRO:-}" ]]; then
        local distros=()
        [[ -d /opt/ros ]] && mapfile -t distros < <(ls /opt/ros)
        if [[ ${#distros[@]} -eq 1 ]]; then
            ROS_DISTRO="${distros[0]}"
        else
            echo "ROS_DISTRO is not set. Source your ROS 2 setup first, e.g.: source /opt/ros/jazzy/setup.bash" >&2
            exit 1
        fi
    fi
    REPOS_FILE="${SCRIPT_DIR}/ohrc_repos.${ROS_DISTRO}.repos"
    if [[ ! -f "${REPOS_FILE}" ]]; then
        echo "ROS distro '${ROS_DISTRO}' is not supported: ${REPOS_FILE} not found." >&2
        exit 1
    fi
    GEN3_LITE_PKG="ros-${ROS_DISTRO}-kortex-bringup"
    MUJOCO_PKG="ros-${ROS_DISTRO}-mujoco-ros2-control"
    # kortex_bringup is not released as a binary for every distro (e.g. Jazzy): build ros2_kortex from source then.
    GEN3_LITE_FROM_APT=true
    if ! apt-cache show "${GEN3_LITE_PKG}" &>/dev/null; then
        GEN3_LITE_FROM_APT=false
        ROBOT_REPOS[gen3_lite]="ros2_kortex"
    fi
}

case "${1:-}" in
    -h|--help) usage; exit 0 ;;
esac
resolve_ros_distro
echo "ROS distro: ${ROS_DISTRO} (repositories from $(basename "${REPOS_FILE}"))"

if [[ $# -eq 0 ]]; then
    if [[ -t 0 ]]; then
        mapfile -t SELECTED < <(select_interactive)
        [[ ${#SELECTED[@]} -gt 0 ]] || exit 1
    else
        SELECTED=(all)
    fi
else
    case "$1" in
        -h|--help) usage; exit 0 ;;
    esac
    SELECTED=("$@")
fi

if [[ " ${SELECTED[*]} " == *" all "* ]]; then
    SELECTED=("${ROBOTS[@]}" "${OPTIONALS[@]}")
fi

for robot in "${SELECTED[@]}"; do
    if [[ -z "${ROBOT_REPOS[$robot]+x}" ]]; then
        echo "Unknown robot or software: '$robot'" >&2
        usage >&2
        exit 1
    fi
done

# De-duplicate while keeping order.
mapfile -t SELECTED < <(printf '%s\n' "${SELECTED[@]}" | awk '!seen[$0]++')

has_robot() { [[ " ${SELECTED[*]} " == *" $1 "* ]]; }

REPOS=()
for robot in "${SELECTED[@]}"; do
    read -ra r <<< "${ROBOT_REPOS[$robot]}"
    REPOS+=("${r[@]}")
done

TOTAL=0
[[ ${#REPOS[@]} -gt 0 ]] && TOTAL=$((TOTAL + 1))
has_robot franka && TOTAL=$((TOTAL + 1))
has_robot xarm && TOTAL=$((TOTAL + 2))
has_robot mycobot && TOTAL=$((TOTAL + 3))
has_robot gen3_lite && TOTAL=$((TOTAL + 1))
has_robot mujoco && TOTAL=$((TOTAL + 2))
STEP=0

progress() {
    STEP=$((STEP + 1))
    local width=30
    local filled=$((STEP * width / TOTAL))
    local empty=$((width - filled))
    printf "\n[%s%s] %d/%d  %s\n" \
        "$(printf '#%.0s' $(seq 1 $filled))" \
        "$(printf -- '-%.0s' $(seq 1 $empty) 2>/dev/null)" \
        "$STEP" "$TOTAL" "$1"
}

echo "Starting setup for: ${SELECTED[*]}"
cd "${WS_SRC}"

if [[ ${#REPOS[@]} -gt 0 ]]; then
# vcs import has no name filter, so feed it a filtered copy of the .repos file.
python3 - "${REPOS_FILE}" "${REPOS[@]}" <<'PY' | vcs import .
import sys
import yaml

path, wanted = sys.argv[1], sys.argv[2:]
with open(path) as f:
    repos = yaml.safe_load(f)["repositories"]
missing = [name for name in wanted if name not in repos]
if missing:
    sys.exit(f"Not found in {path}: {', '.join(missing)}")
yaml.safe_dump({"repositories": {name: repos[name] for name in wanted}},
               sys.stdout, sort_keys=False)
PY
progress "Imported repos: ${REPOS[*]}"
fi

if has_robot franka; then
    touch franka_ros2/franka_mobile_sensors/COLCON_IGNORE
    progress "Created COLCON_IGNORE"
fi

if has_robot xarm; then
    (
        cd xarm_ros2
        git submodule update --init --recursive --progress
    )
    progress "Initialized xarm_ros2 submodules"

    (
        cd xarm_ros2
        git pull --recurse-submodules --progress
    )
    progress "Pulled xarm_ros2 updates"
fi

if has_robot mycobot; then
    if pip3 show pymycobot &>/dev/null; then
        progress "pymycobot already installed"
    else
        pip3 install --user pymycobot
        progress "Installed pymycobot"
    fi

    MYCOBOT_REQS="${WS_SRC}/mycobot_ros2/requirements.txt"
    if [[ ! -f "${MYCOBOT_REQS}" ]]; then
        echo "Not found: ${MYCOBOT_REQS}" >&2
        exit 1
    fi
    pip3 install --user -r "${MYCOBOT_REQS}"
    progress "Installed mycobot_ros2 Python requirements"

    # warehouse_ros_mongo needs the MongoDB C++ driver to build.
    if dpkg -s libmongoclient-dev &>/dev/null; then
        progress "libmongoclient-dev already installed"
    else
        sudo apt-get install -y libmongoclient-dev
        progress "Installed libmongoclient-dev"
    fi
fi

if has_robot gen3_lite; then
    if [[ "${GEN3_LITE_FROM_APT}" == true ]]; then
        if dpkg -s "${GEN3_LITE_PKG}" &>/dev/null; then
            progress "${GEN3_LITE_PKG} already installed"
        else
            sudo apt-get install -y "${GEN3_LITE_PKG}"
            progress "Installed ${GEN3_LITE_PKG}"
        fi
    else
        # ros2_kortex was imported from source; its MoveIt config is not used by OpenHRC.
        touch ros2_kortex/kortex_moveit_config/COLCON_IGNORE
        progress "Created COLCON_IGNORE for kortex_moveit_config (${GEN3_LITE_PKG} is not released, ros2_kortex is built from source)"
    fi
fi

if has_robot mujoco; then
    if dpkg -s "${MUJOCO_PKG}" &>/dev/null; then
        progress "${MUJOCO_PKG} already installed"
    else
        sudo apt-get install -y "${MUJOCO_PKG}"
        progress "Installed ${MUJOCO_PKG}"
    fi

    if [[ ! -d mujoco_menagerie/.git ]]; then
        git clone --filter=blob:none --sparse --depth 1 "${MENAGERIE_URL}" mujoco_menagerie
    fi
    git -C mujoco_menagerie sparse-checkout set "${MENAGERIE_MODELS[@]}"
    # Menagerie has a pyproject.toml; keep colcon from treating it as a package.
    touch mujoco_menagerie/COLCON_IGNORE
    progress "Cloned MuJoCo Menagerie models: ${MENAGERIE_MODELS[*]}"
fi

echo "Done."
