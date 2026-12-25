#pragma once
#include "path.h"
#include "motor-control.h"

// Settings (defaults in path-following.cpp, override in custom/src/robot-config.cpp)
extern double drive_kS, drive_kV, drive_kA, drive_motor_rpm, drive_velocity_kP;
extern double profile_max_speed, profile_max_accel, profile_turn_speed, profile_turn_accel;
extern double path_lookahead, path_max_lateral_accel;

void driveWheelSpeeds(double left_speed, double right_speed, double left_accel, double right_accel);
void driveProfiled(double distance_in, double time_limit_msec, bool exit = true, double max_speed = 0);
void turnProfiled(double angle_deg, double time_limit_msec, bool exit = true, double max_speed = 0);
void turnProfiled(double angle_deg, TurnDirection direction, double time_limit_msec, bool exit = true, double max_speed = 0);


/**
 * followPath
 * @brief Follows a path with pure pursuit: the robot chases a point path_lookahead inches ahead on the
 * path, slowing down for curves and at the end. Odometry must use the same coordinates as the path.
 * @param path: From pathFromPoints() or pathFromJerryIO().
 * @param time_limit_msec: Maximum time allowed (in milliseconds).
 * @param reverse: If true, drives the path backward (back of the robot first).
 * @param exit: If true, stops at the end; if false, ends still moving to chain into the next motion.
 * @param max_speed: Top speed (in/s, 0 = profile_max_speed).
 * @param lookahead: Lookahead distance (inches, 0 = path_lookahead).
 */
void followPath(const Path& path, double time_limit_msec, bool reverse = false, bool exit = true, double max_speed = 0, double lookahead = 0);


/**
 * followPathRamsete
 * @brief Follows a path on a timetable with Ramsete: plans when to be where (slowing for curves),
 * then steers and adjusts speed to stay on schedule. Very repeatable timing.
 * Odometry must use the same coordinates as the path.
 * @param path: From pathFromPoints() or pathFromJerryIO().
 * @param time_limit_msec: Maximum time allowed (in milliseconds).
 * @param reverse: If true, drives the path backward (back of the robot first).
 * @param exit: If true, stops at the end; if false, ends still moving to chain into the next motion.
 * @param max_speed: Top speed (in/s, 0 = profile_max_speed).
 */
void followPathRamsete(const Path& path, double time_limit_msec, bool reverse = false, bool exit = true, double max_speed = 0);
void measureDriveFeedforward();
