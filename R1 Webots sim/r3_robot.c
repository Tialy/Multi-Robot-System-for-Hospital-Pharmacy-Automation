#include <webots/robot.h>
#include <webots/motor.h>
#include <stdio.h>
#include <math.h>

/* ======= Tunable Parameters ======= */
#define TIME_STEP 32
#define WHEEL_RADIUS 0.05      // meters
#define MAX_LINEAR_SPEED 1.0   // m/s
#define SAFETY_FACTOR 3.0

int main() {
  wb_robot_init();

  /* Motors */
  WbDeviceTag left_motor  = wb_robot_get_device("left_motor");
  WbDeviceTag right_motor = wb_robot_get_device("right_motor");

  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);

  wb_motor_enable_torque_feedback(left_motor, TIME_STEP);
  wb_motor_enable_torque_feedback(right_motor, TIME_STEP);

  double target_velocity = MAX_LINEAR_SPEED / WHEEL_RADIUS;

  wb_motor_set_velocity(left_motor, target_velocity);
  wb_motor_set_velocity(right_motor, target_velocity);

  printf("R3 Torque Monitoring Started\n");
  printf("---------------------------------\n");

  while (wb_robot_step(TIME_STEP) != -1) {

    double left_torque  = wb_motor_get_torque_feedback(left_motor);
    double right_torque = wb_motor_get_torque_feedback(right_motor);

    double max_torque = fmax(fabs(left_torque), fabs(right_torque));
    double recommended_motor_torque = max_torque * SAFETY_FACTOR;

    printf("Left Torque  : %.4f Nm | Right Torque : %.4f Nm\n",
           left_torque, right_torque);

    printf("Recommended Motor Torque (with safety): %.4f Nm\n\n",
           recommended_motor_torque);
  }

  wb_robot_cleanup();
  return 0;
}