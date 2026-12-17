#!/usr/bin/env bash
# Runs the ChoiRbot paper examples headless, one after the other, and prints
# "[demo] RESULT: PASS|FAIL" (exit code 0|1).
#   containment      : 6 single-integrator robots, time-varying graph, 3 static leaders;
#                      PASS if every follower ends inside the leaders' convex hull.
#   mpc              : 4 single integrators, distributed MPC (disropt), coupling |xi-xj| <= 2;
#                      PASS if max |x| halves and the coupling bound holds.
#   formationcontrol : 6 TurtleBot3 robots in gzserver, hexagon with side L=3;
#                      PASS if every inter-robot distance error is < 0.1 L.
#   taskassignment   : 4 TurtleBot3 robots in gzserver, task table generating tasks, distributed
#                      simplex assignment; PASS if at least DEMO_MIN_TASKS tasks are completed
#                      (default 4 = as many as robots). The upstream table generates at most 11
#                      tasks, but it can send an agent an empty task list, which kills that agent's
#                      optimization thread (ValueError: Invalid dimensions (0,)) and stalls the
#                      distributed simplex; this is reported as a WARNING line. In our runs, some
#                      re-optimizations triggered while the previous one was still running never
#                      ended either, leaving robots idle. A clean run completes all 11 tasks in ~140 s.
# Environment: DEMO_SCENARIOS (space separated list), DEMO_DURATION_<SCENARIO> (seconds),
#              DEMO_MIN_TASKS [4], DEMO_OUT_DIR (logs / CSV, default: a fresh temp dir).
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash
# shellcheck disable=SC1091
source "${HOME}/ws/install/setup.bash"
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${DEMO_OUT_DIR:-$(mktemp -d -t choirbot_demo.XXXXXX)}"
export DEMO_OUT_DIR="${OUT_DIR}"
mkdir -p "${OUT_DIR}"
SCENARIOS="${DEMO_SCENARIOS:-containment mpc formationcontrol taskassignment}"
echo "[demo] ROS_DISTRO=${ROS_DISTRO} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} scenarios: ${SCENARIOS} out: ${OUT_DIR}"

declare -A DURATION=([containment]=60 [mpc]=90 [formationcontrol]=120 [taskassignment]=240)

run_scenario() {
    local name="$1"
    local var="DEMO_DURATION_${name^^}"
    local duration="${!var:-${DURATION[$name]}}"
    local log="${OUT_DIR}/${name}.log"
    echo "[demo] ===== ${name} (${duration}s) ====="
    # the monitor node ends after ${duration}s; the launch is stopped with SIGINT shortly after
    timeout -s INT -k 20 "$((duration + 40))" \
        ros2 launch "${SCRIPT_DIR}/headless.launch.py" "scenario:=${name}" "duration:=${duration}" \
        > "${log}" 2>&1 &
    local pid=$!
    if [[ "${name}" == "taskassignment" ]]; then
        sleep "$((duration + 10))"
        kill -INT "${pid}" 2>/dev/null
    else
        # wait until the monitor prints its verdict, then stop the launch
        while ! grep -q "\[demo\] ${name} RESULT" "${log}" && kill -0 "${pid}" 2>/dev/null; do
            sleep 2
        done
        kill -INT "${pid}" 2>/dev/null
    fi
    wait "${pid}" 2>/dev/null
    pkill -INT -u "$(id -u)" -x gzserver 2>/dev/null
    sleep 2
    grep -E "\[demo\]|\[t=" "${log}" | sed -E 's/^\[python3-[0-9]+\] //' | sed -E 's/^(\[[^]]*\] )?\[[A-Z]+\] \[[0-9.]+\] \[[^]]*\]: //'
    if [[ "${name}" == "taskassignment" ]]; then
        local done_tasks assigned
        done_tasks=$(grep -c "has completed task" "${log}")
        assigned=$(grep -c "Assigned tasks" "${log}")
        grep -E "Assigned tasks|has completed task" "${log}" | sed -E 's/^\[[^]]*\] \[[A-Z]+\] \[[0-9.]+\] //'
        echo "[demo] taskassignment: ${assigned} assignments computed, ${done_tasks} of 11 tasks completed (the table generates N + 7 = 11 tasks for N=4)"
        if grep -q "Invalid dimensions (0,)" "${log}"; then
            echo "[demo] WARNING: an agent received an empty task list and its optimization thread died; the distributed simplex stalled after that"
        fi
        if (( done_tasks < 11 )); then
            echo "[demo] WARNING: not all tasks were completed in ${duration}s (task assignment is nondeterministic; see docker/REPLICATION_LOG.md)"
        fi
        if (( done_tasks >= ${DEMO_MIN_TASKS:-4} )); then
            echo "[demo] taskassignment RESULT: PASS"
            return 0
        fi
        echo "[demo] taskassignment RESULT: FAIL"
        return 1
    fi
    grep -q "\[demo\] ${name} RESULT: PASS" "${log}"
}

FAILED=0
for s in ${SCENARIOS}; do
    run_scenario "${s}" || FAILED=$((FAILED + 1))
done
echo "[demo] logs in ${OUT_DIR}"
if (( FAILED == 0 )); then
    echo "[demo] RESULT: PASS"
    exit 0
fi
echo "[demo] RESULT: FAIL (${FAILED} scenario(s) failed)"
exit 1
