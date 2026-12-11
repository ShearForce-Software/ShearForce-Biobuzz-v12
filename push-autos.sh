#!/usr/bin/env bash
cd "$(dirname "$0")"
echo "========================================"
echo "Pushing PathPlanner autos to the robot..."
echo "========================================"
./gradlew :TeamCode:pushAutos
echo ""
echo "Done!"
