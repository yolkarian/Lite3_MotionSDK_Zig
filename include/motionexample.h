#ifndef MOTIONEXAMPLE_H_
#define MOTIONEXAMPLE_H_

#include "robot_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Vendor compat: the vendor demo's truncated pi.
static const double kDegree2Radian = 3.1415926 / 180;


/// @brief Spend 1 s putting the robot's legs away and preparing to stand
/// @param cmd Issue control command
/// @param time Current timestamp
/// @param data_state Real-time status data of robot
void preStandUp(RobotCmd *cmd, double time,const RobotData *data_state);

/// @brief Spend 1.5s standing
/// @param cmd Issue control command
/// @param time Current timestamp
/// @param data_state Real-time status data of robot
void standUp(RobotCmd *cmd, double time,const RobotData *data_state);

// / @brief Specifically achieve swinging one leg of the robot to a specified position within a specified time
// / @param initial_angle 
// / @param final_angle
// / @param total_time
// / @param run_time
// / @param cycle_time Control cycle, default is 1ms
// / @param side Control which leg, FL is the left front leg, FR is the right front leg, HL is the left and right leg, and HR is the right rear leg
// / @param cmd Issue control command
// / @param data Real-time status data of robot
/// @brief Swing one leg to a target angle.
/// @param initial_angle Initial joint angles (3 doubles)
/// @param final_angle Target joint angles (3 doubles)
/// @param total_time Duration of the movement in seconds
/// @param run_time Elapsed time in seconds
/// @param cycle_time Control cycle in seconds, normally 0.001
/// @param leg 0 = FL, 1 = FR, 2 = HL, 3 = HR
void swingToAngle(const double initial_angle[3], const double final_angle[3],
                  double total_time, double run_time, double cycle_time,
                  int leg, RobotCmd *cmd, const RobotData *data_state);

// /// @brief Interpolation to find the path point, i.e. the target angle for each control cycle
// /// @param init_position 
// /// @param init_velocity 
// /// @param goal_position 
// /// @param goal_velocity 
// /// @param run_time 
// /// @param cycle_time 
// /// @param total_time 
// /// @param sub_goal_position Target angle for the control cycle
// /// @param sub_goal_position_next Target angle for the next control cycle
// /// @param sub_goal_position_next2 Target angle for the next and next control cycle
void cubicSpline(double init_position, double init_velocity, double goal_position, double goal_velocity, double run_time, double cycle_time, double total_time, double * const sub_goal_position,  double *const sub_goal_position_next, double * const sub_goal_position_next2);

/// @brief Only the current moment and angle are recorded
/// @param data Current joint data
/// @param time Current timestamp
void getInitData(LegData data, double time);


#ifdef __cplusplus
}
#endif

#endif // MOTIONEXAMPLE_H_