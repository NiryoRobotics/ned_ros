#pragma once

#include <ros/duration.h>
#include <ros/time.h>

#include <algorithm>

namespace common
{
/**
 * @brief Time to give to the ros_control controllers for one cycle
 */
struct ControllerTime
{
  ros::Time time;
  // how far the system clock moved since the previous cycle, beyond the time really elapsed (s)
  double clock_jump{ 0.0 };
  // true when the system clock is behind the controller time, which then advances on its own
  bool held{ false };
};

/**
 * @brief Computes the controller time of a cycle from the system clock
 *
 * The controller time stamps joint_states and converts the header stamp of the trajectory
 * goals, so it must follow the system clock, including when NTP re-syncs it long after boot.
 * It must also never go backward: joint_state_controller stops publishing until its time
 * exceeds its last publication. When the system clock is behind, the controller time
 * therefore keeps advancing with the steady clock until the system clock passes it.
 *
 * @param previous controller time of the previous cycle
 * @param wall_now system clock (ros::Time::now())
 * @param steady_elapsed time really elapsed since the previous cycle, from the steady clock (s)
 */
inline ControllerTime nextControllerTime(const ros::Time &previous, const ros::Time &wall_now, double steady_elapsed)
{
  ControllerTime next;
  next.clock_jump = (wall_now - previous).toSec() - steady_elapsed;
  next.held = wall_now < previous;
  next.time = next.held ? previous + ros::Duration(std::max(0.0, steady_elapsed)) : wall_now;
  return next;
}

}  // namespace common
