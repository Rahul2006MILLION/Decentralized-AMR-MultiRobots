#!/usr/bin/env bash
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "======================================"
echo "   WAREHOUSE MULTI-ROBOT SIMULATOR"
echo "======================================"

source /opt/ros/jazzy/setup.bash
source "$PROJECT_DIR/turtlebot3_ws/install/setup.bash"

export TURTLEBOT3_MODEL=waffle

export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/models:${GZ_SIM_RESOURCE_PATH:-}"

WORLD="$PROJECT_DIR/Downloads/warehouse_world.sdf"
MODEL_DIR="$PROJECT_DIR/warehouse_robot_models"
DEFAULT_MODEL="$PROJECT_DIR/turtlebot3_ws/install/turtlebot3_gazebo/share/turtlebot3_gazebo/models/turtlebot3_waffle/model.sdf"
LOG="$PROJECT_DIR/warehouse_sim.log"

if [[ ! -f "$WORLD" ]]; then
    echo "ERROR: Warehouse world not found."
    exit 1
fi

# Start server only when the warehouse world is absent.
if ! gz service -l 2>/dev/null | grep -q "/world/lightweight_warehouse/create"; then
    echo "[1/5] Starting warehouse simulation server..."
    gz sim -s -v 3 "$WORLD" --render-engine ogre > "$LOG" 2>&1 &
    SERVER_PID=$!
    echo "$SERVER_PID" > "$PROJECT_DIR/warehouse_sim.pid"
else
    echo "[1/5] Warehouse server already running."
fi

echo "[2/5] Waiting for warehouse server..."

READY=0
for i in $(seq 1 60); do
    if gz service -l 2>/dev/null | grep -q "/world/lightweight_warehouse/create"; then
        READY=1
        break
    fi
    sleep 1
done

if [[ "$READY" -ne 1 ]]; then
    echo "ERROR: Warehouse server failed to start."
    echo "See $LOG"
    exit 1
fi

# Resume physics through Gazebo WorldControl.
unpause_world() {
    echo "Ensuring warehouse physics is running..."

    for i in $(seq 1 10); do
        if gz service \
            -s /world/lightweight_warehouse/control \
            --reqtype gz.msgs.WorldControl \
            --reptype gz.msgs.Boolean \
            --timeout 3000 \
            --req 'pause: false' 2>/dev/null | grep -q 'data: true'; then
            echo "Warehouse physics is RUNNING."
            return 0
        fi

        sleep 1
    done

    echo "ERROR: Could not unpause warehouse physics."
    echo "Check the Gazebo server and $LOG"
    return 1
}

echo "[3/5] Checking robot configurations..."

for i in $(seq 1 8); do
    NAME="waffle_$i"

    if gz model --list 2>/dev/null | grep -q "$NAME"; then
        echo "$NAME already exists."
        continue
    fi

    MODEL="$MODEL_DIR/$NAME.sdf"
    [[ -f "$MODEL" ]] || MODEL="$DEFAULT_MODEL"

    case "$i" in
        1) X=2;  Y=-6 ;;
        2) X=-9; Y=-6 ;;
        3) X=-5; Y=-6 ;;
        4) X=7;  Y=-6 ;;
        5) X=-9; Y=6 ;;
        6) X=-3; Y=6 ;;
        7) X=3;  Y=6 ;;
        8) X=9;  Y=6 ;;
    esac

    echo "Spawning $NAME..."

    ros2 run ros_gz_sim create \
        -world lightweight_warehouse \
        -file "$MODEL" \
        -name "$NAME" \
        -x "$X" -y "$Y" -z 0.05

    sleep 1
done

echo "[4/5] Opening Gazebo graphical interface..."

gz sim -g --render-engine ogre &

echo "[5/5] Resuming warehouse physics..."

# Allow the GUI to connect, then ensure physics is unpaused.
sleep 3
unpause_world

echo "[6/6] Resetting all robot positions..."

reset_robot() {
    local NAME="$1"
    local X="$2"
    local Y="$3"
    local TOPIC="/model/${NAME}/cmd_vel"

    echo "Resetting ${NAME} to (${X}, ${Y})..."

    # Stop any residual wheel velocity.
    gz topic -t "$TOPIC" -m gz.msgs.Twist \
        -p 'linear: {x: 0.0}, angular: {z: 0.0}' || {
        echo "ERROR: Could not send stop command to ${NAME}."
        return 1
    }

    # Restore the robot's original warehouse position.
    local RESPONSE
    RESPONSE=$(gz service \
        -s /world/lightweight_warehouse/set_pose \
        --reqtype gz.msgs.Pose \
        --reptype gz.msgs.Boolean \
        --timeout 3000 \
        --req "name: \"${NAME}\", position: {x: ${X}, y: ${Y}, z: 0.05}, orientation: {w: 1.0}" 2>&1) || {
        echo "ERROR: Pose reset request failed for ${NAME}: ${RESPONSE}"
        return 1
    }

    if ! grep -q 'data: true' <<< "$RESPONSE"; then
        echo "ERROR: Gazebo did not confirm the reset for ${NAME}: ${RESPONSE}"
        return 1
    fi

    echo "${NAME}: position reset confirmed."
}

reset_robot waffle_1  2  -6
reset_robot waffle_2 -9  -6
reset_robot waffle_3 -5  -6
reset_robot waffle_4  7  -6
reset_robot waffle_5 -9   6
reset_robot waffle_6 -3   6
reset_robot waffle_7  3   6
reset_robot waffle_8  9   6

echo "All eight robot positions have been reset."

echo
echo "======================================"
echo "WAREHOUSE STARTUP FINISHED"
echo "Eight robot configurations checked."
echo "Physics: RUNNING"
echo "======================================"
