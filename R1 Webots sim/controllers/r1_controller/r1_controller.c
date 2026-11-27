#include <webots/robot.h>
#include <webots/motor.h>
#include <stdio.h>

int main()
{
  wb_robot_init();
  int timestep = wb_robot_get_basic_time_step();

  printf("Controller started\n");

  WbDeviceTag rail = wb_robot_get_device("rail_motor");

  if (rail == 0)
    printf("Motor not found\n");

  wb_motor_set_velocity(rail, 0.5);
  wb_motor_set_position(rail, 0.5);

  while (wb_robot_step(timestep) != -1)
  {
  }

  wb_robot_cleanup();
  return 0;
}