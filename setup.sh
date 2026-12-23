#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_SRC="$(dirname "${SCRIPT_DIR}")"
# This branch supports ROS 2 Jazzy only.
ROS_DISTRO_REQUIRED=jazzy
REPOS_FILE="${SCRIPT_DIR}/ohrc_repos.${ROS_DISTRO_REQUIRED}.repos"
MUJOCO_PKG="ros-${ROS_DISTRO_REQUIRED}-mujoco-ros2-control"

# Robot -> repositories (keys in ohrc_repos.jazzy.repos) required for that robot.
ROBOTS=(franka xarm crane_x7 gen3_lite)
# Additional optional software (not robots), shown in a separate menu.
OPTIONALS=(mujoco libgmock-dev)
# Short notes shown next to an optional software in the menu.
declare -A OPTIONAL_NOTES=(
    [libgmock-dev]="(necessary to build franka-specific packages)"
)
declare -A ROBOT_REPOS=(
    [franka]="franka_ros2 franka_description libfranka"
    [xarm]="xarm_ros2"
    [crane_x7]="crane_x7_ros crane_x7_description"
    [gen3_lite]="ros2_kortex"  # Built from source (no kortex_bringup binary for Jazzy).
    [mujoco]=""     # MuJoCo simulator support (not a robot): see ohrc_hw_config/sim.md.
    [libgmock-dev]=""  # GoogleMock, needed by libfranka's unit tests (built unless -DBUILD_TESTS=OFF).
)
# Robot -> rosdep keys to skip: dependencies that are not available from apt or rosdep and whose
# packages are COLCON_IGNOREd below. All of them are always passed (not only the selected robots'),
# because rosdep scans the whole workspace, which may hold robots imported by an earlier run;
# skipping a key that no package uses has no effect.
declare -A ROBOT_SKIP_KEYS=(
    # Test/run-time dependencies of franka_bringup and franka_gazebo_bringup on the ignored packages.
    [franka]="franka_mobile_sensors franka_vision_and_manipulation_kit"
)
MENAGERIE_URL="https://github.com/google-deepmind/mujoco_menagerie.git"
# Only these MuJoCo Menagerie models are checked out (sparse clone).
MENAGERIE_MODELS=(franka_emika_panda franka_fr3)

usage() {
    cat <<EOF
Usage: $(basename "$0") [robot|software ...]

Imports the repositories for the selected robots and additional optional
software, then installs the dependencies of every package in the workspace
with rosdep. Without arguments, interactive menus are shown.
"all" as an argument selects every robot and all optional software.

Robots (pass the name as an argument, or the number in the menu; empty for none):
  0) all
  1) franka
  2) xarm
  ...

Additional Optional Software (pass the name as an argument, or the letter in the menu):
  a) all
  b) mujoco
  c) libgmock-dev (necessary to build franka specific packages)

"mujoco" installs mujoco_ros2_control and the MuJoCo Menagerie models
used by the Panda and FR3 simulations (see ohrc_hw_config/sim.md).

"libgmock-dev" installs GoogleMock, which libfranka needs to build its unit
tests. Without it, build with: colcon build ... --cmake-args -DBUILD_TESTS=OFF

Only ROS 2 Jazzy is supported (source /opt/ros/jazzy/setup.bash first).
The repositories are taken from ohrc_repos.jazzy.repos.

Example: $(basename "$0") franka xarm
EOF
}

select_robots() {
    echo "Select the robots to install (space-separated numbers, empty for none):" >&2
    echo "  0) all [CAUTION: It may take a while to install all packages at once]" >&2
    local i
    for i in "${!ROBOTS[@]}"; do
        printf "  %d) %s\n" "$((i + 1))" "${ROBOTS[$i]}" >&2
    done
    local reply
    read -rp "> " reply
    [[ -z "${reply// /}" ]] && return
    [[ "$reply" =~ ^[[:space:]]*0[[:space:]]*$ ]] && { printf '%s\n' "${ROBOTS[@]}"; return; }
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
        local note="${OPTIONAL_NOTES[${OPTIONALS[$i]}]:-}"
        printf "  %s) %s%s\n" "${letters[$i]}" "${OPTIONALS[$i]}" "${note:+ $note}" >&2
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
    local all=($robots $optionals)
    [[ ${#all[@]} -gt 0 ]] && printf '%s\n' "${all[@]}"
    return 0
}

# Checks that ROS_DISTRO (from the environment, or /opt/ros when unset) is Jazzy.
check_ros_distro() {
    if [[ -z "${ROS_DISTRO:-}" && -d "/opt/ros/${ROS_DISTRO_REQUIRED}" ]]; then
        ROS_DISTRO="${ROS_DISTRO_REQUIRED}"
    fi
    if [[ "${ROS_DISTRO:-}" != "${ROS_DISTRO_REQUIRED}" ]]; then
        echo "This setup supports ROS 2 ${ROS_DISTRO_REQUIRED} only (ROS_DISTRO='${ROS_DISTRO:-}')." >&2
        echo "Source it first: source /opt/ros/${ROS_DISTRO_REQUIRED}/setup.bash" >&2
        exit 1
    fi
    if [[ ! -f "${REPOS_FILE}" ]]; then
        echo "Not found: ${REPOS_FILE}" >&2
        exit 1
    fi
}

case "${1:-}" in
    -h|--help) usage; exit 0 ;;
esac
check_ros_distro

if [[ $# -eq 0 ]]; then
    if [[ -t 0 ]]; then
        mapfile -t SELECTED < <(select_interactive)
        if [[ ${#SELECTED[@]} -eq 0 ]]; then
            echo "Nothing selected; nothing to install."
            exit 0
        fi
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
has_robot gen3_lite && TOTAL=$((TOTAL + 1))
has_robot mujoco && TOTAL=$((TOTAL + 2))
has_robot libgmock-dev && TOTAL=$((TOTAL + 1))
TOTAL=$((TOTAL + 2))  # rosdep update + rosdep install
STEP=0

SKIP_KEY_ARGS=()
for robot in "${!ROBOT_SKIP_KEYS[@]}"; do
    for key in ${ROBOT_SKIP_KEYS[$robot]}; do
        SKIP_KEY_ARGS+=("--skip-keys=${key}")
    done
done

# Prints character $1 repeated $2 times.
repeat() { local n; for ((n = 0; n < $2; n++)); do printf '%s' "$1"; done; }

progress() {
    STEP=$((STEP + 1))
    local width=30
    local filled=$((STEP * width / TOTAL))
    printf "\n[%s%s] %d/%d  %s\n" \
        "$(repeat '#' "$filled")" "$(repeat '-' "$((width - filled))")" \
        "$STEP" "$TOTAL" "$1"
}

echo "Starting setup for: ${SELECTED[*]}"
cd "${WS_SRC}"

if [[ ${#REPOS[@]} -gt 0 ]]; then
# vcs import has no name filter, so feed it a filtered copy of the .repos file.
# --recursive: libfranka (and xarm_ros2) use git submodules.
python3 - "${REPOS_FILE}" "${REPOS[@]}" <<'PY' | vcs import --recursive .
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
    # Only needed for Franka mobile robots / the Vision and Manipulation Kit (not used by OpenHRC);
    # their dependencies (olv_module_descriptions, zed_wrapper) are not available from apt.
    touch franka_ros2/franka_description_extensions/franka_mobile_sensors/COLCON_IGNORE
    touch franka_ros2/franka_description_extensions/franka_vision_and_manipulation_kit/COLCON_IGNORE
    progress "Created COLCON_IGNORE for franka_mobile_sensors and franka_vision_and_manipulation_kit"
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

if has_robot gen3_lite; then
    # ros2_kortex was imported from source; its MoveIt config is not used by OpenHRC.
    touch ros2_kortex/kortex_moveit_config/COLCON_IGNORE
    progress "Created COLCON_IGNORE for kortex_moveit_config"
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

if has_robot libgmock-dev; then
    if dpkg -s libgmock-dev &>/dev/null; then
        progress "libgmock-dev already installed"
    else
        sudo apt-get install -y libgmock-dev
        progress "Installed libgmock-dev"
    fi
fi

# Dependencies of every package in the workspace (OpenHRC and all imported repos).
if [[ ! -d /etc/ros/rosdep/sources.list.d ]]; then
    sudo rosdep init
fi
rosdep update --rosdistro "${ROS_DISTRO}"
progress "Updated rosdep database"

rosdep install -i -y --from-paths . --ignore-src --rosdistro "${ROS_DISTRO}" "${SKIP_KEY_ARGS[@]}"
progress "Installed dependencies with rosdep"

echo "Done."
