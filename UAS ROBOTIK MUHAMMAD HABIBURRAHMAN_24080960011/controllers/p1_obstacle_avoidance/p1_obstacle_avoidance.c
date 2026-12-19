#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <webots/gps.h>

#define TIME_STEP    16
#define MAX_SPEED    6.28
#define BASE_SPEED   4.20
#define SLOW_SPEED   2.00
#define TURN_SPEED   2.80
#define BACK_SPEED  -2.60

#define TH_WARN      280.0
#define TH_DANGER    620.0
#define TH_SIDE      360.0

#define GOAL_X       0.58
#define GOAL_Y       0.58
#define GOAL_RADIUS  0.12

#define STATE_CRUISE       0
#define STATE_SLOW         1
#define STATE_PAUSE_STOP   2
#define STATE_TURN         3
#define STATE_ESCAPE_BACK  4
#define STATE_ESCAPE_TURN  5
#define STATE_GOAL_REACHED 6

static double clamp_speed(double v) {
  /* Kelompok statemen pembatasan kecepatan motor agar tidak melebihi batas maksimum */
  if (v > MAX_SPEED) return MAX_SPEED;
  if (v < -MAX_SPEED) return -MAX_SPEED;
  return v;
}

static double sanitize_sensor(double raw, bool *valid) {
  /* Kelompok statemen validasi nilai pembacaan sensor jarak */
  if (isnan(raw) || isinf(raw) || raw < 0.0 || raw > 1500.0) {
    *valid = false;
    return 0.0;
  }
  *valid = true;
  return raw;
}

int main(int argc, char **argv) {
  /* Kelompok statemen inisialisasi sistem robot dan buffer output */
  setvbuf(stdout, NULL, _IONBF, 0);
  wb_robot_init();

  /* Kelompok statemen inisialisasi motor roda kiri dan kanan */
  WbDeviceTag left_motor  = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  /* Kelompok statemen aktivasi 3 sensor jarak (depan, kiri, kanan) dan sensor GPS */
  WbDeviceTag ds_front = wb_robot_get_device("ds_front");
  WbDeviceTag ds_left  = wb_robot_get_device("ds_left");
  WbDeviceTag ds_right = wb_robot_get_device("ds_right");
  wb_distance_sensor_enable(ds_front, TIME_STEP);
  wb_distance_sensor_enable(ds_left, TIME_STEP);
  wb_distance_sensor_enable(ds_right, TIME_STEP);

  WbDeviceTag gps = wb_robot_get_device("gps");
  wb_gps_enable(gps, TIME_STEP);

  /* Kelompok statemen pencetakan informasi awal ke konsol */
  printf("=== PROJECT 1: OBSTACLE AVOIDANCE (E-PUCK) ===\n");
  printf("Mahasiswa : MUHAMMAD HABIBURRAHMAN (24080960011)\n");
  printf("Kalibrasi : nilai besar = dekat | TH_WARN=%.0f TH_DANGER=%.0f\n\n",
         TH_WARN, TH_DANGER);

  int state = STATE_CRUISE;
  int state_timer = 0;
  int turn_dir = 1;
  int consecutive_avoid = 0;
  int step_count = 0;

  double prev_x = 0.0, prev_y = 0.0;
  double heading = 0.7854;
  bool has_prev_gps = false;

  /* Kelompok statemen loop utama simulasi setiap 16 ms */
  while (wb_robot_step(TIME_STEP) != -1) {
    /* Kelompok statemen pembacaan dan sanitasi data 3 sensor jarak */
    bool v_f = true, v_l = true, v_r = true;
    double front = sanitize_sensor(wb_distance_sensor_get_value(ds_front), &v_f);
    double left  = sanitize_sensor(wb_distance_sensor_get_value(ds_left),  &v_l);
    double right = sanitize_sensor(wb_distance_sensor_get_value(ds_right), &v_r);

    /* Kelompok statemen pembacaan koordinat GPS dan estimasi arah hadap (heading) */
    const double *pos = wb_gps_get_values(gps);
    double x = pos[0];
    double y = pos[1];

    if (has_prev_gps) {
      double dx_move = x - prev_x;
      double dy_move = y - prev_y;
      if (hypot(dx_move, dy_move) > 0.0005 &&
          state != STATE_ESCAPE_BACK && state != STATE_TURN && state != STATE_ESCAPE_TURN) {
        heading = atan2(dy_move, dx_move);
      }
    }
    prev_x = x;
    prev_y = y;
    has_prev_gps = true;

    /* Kelompok statemen pengecekan pencapaian Area Tujuan (Goal Zone) */
    double dist_goal = hypot(GOAL_X - x, GOAL_Y - y);
    if (dist_goal <= GOAL_RADIUS) {
      if (state != STATE_GOAL_REACHED) {
        printf("\n>>> AREA TUJUAN TERCAPAI! Posisi=(%.3f, %.3f) <<<\n", x, y);
        state = STATE_GOAL_REACHED;
      }
      wb_motor_set_velocity(left_motor, 0.0);
      wb_motor_set_velocity(right_motor, 0.0);
      continue;
    }

    /* Kelompok statemen pengamanan jika ada pembacaan sensor tidak valid */
    if (!v_f || !v_l || !v_r) {
      wb_motor_set_velocity(left_motor, 0.0);
      wb_motor_set_velocity(right_motor, 0.0);
      if (step_count % 20 == 0)
        printf("[WARN] Sensor tidak valid terdeteksi, robot berhenti aman.\n");
      step_count++;
      continue;
    }

    double left_vel = 0.0, right_vel = 0.0;

    /* Kelompok statemen mesin keadaan (state machine) penghindaran rintangan dan anti-deadlock */
    if (state == STATE_PAUSE_STOP) {
      left_vel = 0.0;
      right_vel = 0.0;
      state_timer--;
      if (state_timer <= 0) {
        if (left >= TH_SIDE && right >= TH_SIDE) {
          state = STATE_ESCAPE_BACK;
          state_timer = 18;
        } else {
          turn_dir = (left <= right) ? 1 : -1;
          state = STATE_TURN;
          state_timer = 16;
        }
      }
    } else if (state == STATE_ESCAPE_BACK) {
      left_vel = BACK_SPEED;
      right_vel = BACK_SPEED;
      state_timer--;
      if (state_timer <= 0) {
        turn_dir = (left <= right) ? 1 : -1;
        state = STATE_ESCAPE_TURN;
        state_timer = 32;
        consecutive_avoid = 0;
      }
    } else if (state == STATE_ESCAPE_TURN) {
      left_vel  = -turn_dir * TURN_SPEED;
      right_vel =  turn_dir * TURN_SPEED;
      state_timer--;
      if (state_timer <= 0) {
        state = STATE_CRUISE;
      }
    } else if (state == STATE_TURN) {
      left_vel  = -turn_dir * TURN_SPEED;
      right_vel =  turn_dir * TURN_SPEED;
      state_timer--;
      if (state_timer <= 0) {
        if (front < TH_WARN && left < TH_SIDE && right < TH_SIDE) {
          state = STATE_CRUISE;
        } else if (consecutive_avoid > 4) {
          state = STATE_ESCAPE_BACK;
          state_timer = 20;
        } else {
          consecutive_avoid++;
          turn_dir = (left <= right) ? 1 : -1;
          state_timer = 14;
        }
      }
    } else {
      /* Kelompok statemen navigasi normal: berhenti bahaya, perlambatan, atau maju menuju Goal */
      if (front >= TH_DANGER) {
        state = STATE_PAUSE_STOP;
        state_timer = 8;
        consecutive_avoid++;
        left_vel = 0.0;
        right_vel = 0.0;
      } else if (front >= TH_WARN || left >= TH_SIDE || right >= TH_SIDE) {
        state = STATE_SLOW;
        double steer = 0.0;
        if (left > right + 40.0) {
          steer = 1.3;
        } else if (right > left + 40.0) {
          steer = -1.3;
        } else {
          steer = (left <= right) ? -1.4 : 1.4;
        }
        left_vel  = SLOW_SPEED + steer;
        right_vel = SLOW_SPEED - steer;
      } else {
        state = STATE_CRUISE;
        consecutive_avoid = 0;
        double target_angle = atan2(GOAL_Y - y, GOAL_X - x);
        double angle_diff = atan2(sin(target_angle - heading), cos(target_angle - heading));
        double nav_steer = 1.4 * angle_diff;
        if (nav_steer > 1.2) nav_steer = 1.2;
        if (nav_steer < -1.2) nav_steer = -1.2;
        left_vel  = BASE_SPEED - nav_steer;
        right_vel = BASE_SPEED + nav_steer;
      }
    }

    /* Kelompok statemen pengaturan kecepatan akhir motor roda kiri dan kanan */
    wb_motor_set_velocity(left_motor, clamp_speed(left_vel));
    wb_motor_set_velocity(right_motor, clamp_speed(right_vel));

    /* Kelompok statemen pencetakan log pemantauan berkala setiap 25 step */
    if (step_count % 25 == 0) {
      const char *st_name = (state == STATE_CRUISE) ? "MAJU" :
                            (state == STATE_SLOW) ? "LAMBAT" :
                            (state == STATE_PAUSE_STOP) ? "STOP_SEMENTARA" :
                            (state == STATE_TURN) ? "BELOK_HINDAR" :
                            (state == STATE_ESCAPE_BACK) ? "MUNDUR_ESCAPE" :
                            (state == STATE_ESCAPE_TURN) ? "PUTAR_BALIK" : "GOAL";
      printf("[%4d] %-14s | F=%4.0f L=%4.0f R=%4.0f | pos=(%+.2f,%+.2f) dGoal=%.2f\n",
             step_count, st_name, front, left, right, x, y, dist_goal);
    }
    step_count++;
  }

  /* Kelompok statemen pembersihan sumber daya Webots sebelum keluar */
  wb_robot_cleanup();
  return 0;
}
