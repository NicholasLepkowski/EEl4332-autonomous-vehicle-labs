#!/bin/bash
# Terminal 4 for the campus video: readiness, forbidden-goal checks, then A -> B -> Home.
source /home/claude/run/env.sh
filt(){ grep --line-buffered -vE "WARN|localhost|LOCALHOST"; }
echo "== Terminal 2 readiness =="; cat /tmp/campus_term.txt; echo
echo "== Forbidden goal check 1: grass beside the walkway (Home + 8 m west) =="
python3 -u /home/claude/run/nav_goals.py "grass:-146.27,157.53,0.0" 2>&1 | filt
echo "== Forbidden goal check 2: asphalt motor lane, away from crossings =="
python3 -u /home/claude/run/nav_goals.py "asphalt_lane:-266.9,147.9,1.04" 2>&1 | filt
echo; echo "== README Terminal 4: A, then B, then Home =="
echo '$ python3 .../gps_goal.py --waypoint A && ... --waypoint B && ... --home'
python3 -u final_project_simulation/goosebot/gps_goal.py --waypoint A 2>&1 | filt && \
python3 -u final_project_simulation/goosebot/gps_goal.py --waypoint B 2>&1 | filt && \
python3 -u final_project_simulation/goosebot/gps_goal.py --home 2>&1 | filt
echo "== done =="
sleep 100000
