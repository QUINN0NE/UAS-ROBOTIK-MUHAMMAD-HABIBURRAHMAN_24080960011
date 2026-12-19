#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <webots/gps.h>

#define PID_CONFIG_MODE   3

#define TIME_STEP         16
#define NB_GS             15
#define MAX_SPEED         20.90
#define BASE_SPEED        20.90
#define BACK_SPEED       -2.20
#define SEARCH_SPEED      2.40
#define THRESHOLD         550.0

#define VAL_KP            1.30
#define VAL_KI            0.00
#define VAL_KD            0.00
#define ALPHA_D           0.35
#define INTEGRAL_MAX      20.0

#define META_X            1.02
#define META_Y           -0.322
#define META_RADIUS       0.065

#define ST_PID_FOLLOW     0
#define ST_CROSS_JUNC     1
#define ST_REC_PAUSE      2
#define ST_REC_BACK       3
#define ST_REC_SEARCH     4
#define ST_FINISH         5

static double clamp_speed(double v) {
  /* Kelompok statemen pembatasan kecepatan motor agar tetap aman */
  if (v > MAX_SPEED) return MAX_SPEED;
  if (v < -MAX_SPEED) return -MAX_SPEED;
  return v;
}

int main(int argc, char **argv) {
  /* Kelompok statemen inisialisasi sistem robot dan pemilihan parameter mode PID */
  setvbuf(stdout, NULL, _IONBF, 0);
  wb_robot_init();

  double kp = VAL_KP;
  double ki = (PID_CONFIG_MODE == 3) ? VAL_KI : 0.0;
  double kd = (PID_CONFIG_MODE >= 2) ? VAL_KD : 0.0;

  /* Kelompok statemen inisialisasi motor roda kiri dan kanan */
  WbDeviceTag left_motor  = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  /* Kelompok statemen aktivasi array sensor garis dan sensor GPS */
  WbDeviceTag gs[NB_GS];
  char gs_name[8];
  int i;
  for (i = 0; i < NB_GS; i++) {
    sprintf(gs_name, "gs%d", i);
    gs[i] = wb_robot_get_device(gs_name);
    if (gs[i] == 0) {
      printf("[ERROR] Sensor %s tidak ditemukan!\n", gs_name);
      wb_robot_cleanup();
      return 1;
    }
    wb_distance_sensor_enable(gs[i], TIME_STEP);
  }

  WbDeviceTag gps = wb_robot_get_device("gps");
  wb_gps_enable(gps, TIME_STEP);

  const double weight[NB_GS] = {-3.2, -2.1, -1.0, -0.35, 0.35, 1.0, 2.1, 3.2};
  const double Ts = TIME_STEP / 1000.0;

  /* Kelompok statemen pencetakan informasi mode PID ke konsol */
  printf("=== PROJECT 3: LINE FOLLOWER PID (8 SENSOR + GPS - TRACK UAS) ===\n");
  printf("Mahasiswa : MUHAMMAD HABIBURRAHMAN (24080960011)\n");
  printf("PID Mode  : %d | Kp=%.2f Ki=%.3f Kd=%.3f (Ts=%.3fs)\n\n",
         PID_CONFIG_MODE, kp, ki, kd, Ts);

  double error = 0.0, last_error = 0.0, integral = 0.0, filtered_d = 0.0;
  int state = ST_PID_FOLLOW;
  int timer = 0;
  int cross_count = 0;
  int cross_debounce = 0;
  int lost_steps = 0;
  int step_count = 0;

  /* Kelompok statemen loop utama kendali PID, persimpangan, dan recovery */
  while (wb_robot_step(TIME_STEP) != -1) {
    double val[NB_GS];
    int on[NB_GS];
    int hit_count = 0;
    double sum_w = 0.0;

    /* Kelompok statemen pembacaan, binerisasi, dan pembobotan posisi sensor garis */
    for (i = 0; i < NB_GS; i++) {
      val[i] = wb_distance_sensor_get_value(gs[i]);
      on[i] = (val[i] < THRESHOLD) ? 1 : 0;
      if (on[i]) {
        sum_w += weight[i];
        hit_count++;
      }
    }

    /* Kelompok statemen pembacaan posisi GPS dan pengecekan area Finish (Meta) */
    const double *pos = wb_gps_get_values(gps);
    double gx = pos[0], gy = pos[1];
    double dist_meta = hypot(gx - META_X, gy - META_Y);

    if (state != ST_FINISH && step_count > 500 && dist_meta <= META_RADIUS) {
      state = ST_FINISH;
      printf("\n>>> FINISH / META TERCAPAI VIA GPS! pos=(%.3f, %.3f) step=%d <<<\n",
             gx, gy, step_count);
    }

    /* Kelompok statemen penghentian motor permanen setelah mencapai Finish */
    if (state == ST_FINISH) {
      wb_motor_set_velocity(left_motor, 0.0);
      wb_motor_set_velocity(right_motor, 0.0);
      continue;
    }

    if (cross_debounce > 0) cross_debounce--;

    double left_vel = 0.0, right_vel = 0.0;
    double pid = 0.0;
    const char *st_label = "PID_FOLLOW";

    /* Kelompok statemen navigasi persimpangan silang (+) secara lurus terkendali */
    if (state == ST_CROSS_JUNC) {
      st_label = "NAV_LURUS_CROSS";
      left_vel = BASE_SPEED;
      right_vel = BASE_SPEED;
      timer--;
      if (timer <= 0) {
        state = ST_PID_FOLLOW;
        cross_debounce = 25;
      }
    }
    /* Kelompok statemen mode recovery bertahap (berhenti, mundur, putar cari garis) */
    else if (state == ST_REC_PAUSE) {
      st_label = "REC_STOP";
      left_vel = 0.0; right_vel = 0.0;
      timer--;
      if (timer <= 0) { state = ST_REC_BACK; timer = 0; }
    } else if (state == ST_REC_BACK) {
      st_label = "REC_MUNDUR_AMAN";
      left_vel = BACK_SPEED;
      right_vel = BACK_SPEED;
      timer++;
      if (hit_count > 0 || timer > 35) {
        state = ST_REC_SEARCH;
        timer = 0;
      }
    } else if (state == ST_REC_SEARCH) {
      st_label = "REC_PUTAR_CARI";
      double dir = (last_error >= 0.0) ? 1.0 : -1.0;
      left_vel  = dir * SEARCH_SPEED;
      right_vel = -dir * SEARCH_SPEED;
      timer++;
      if ((on[3] || on[4]) || timer > 70) {
        state = ST_PID_FOLLOW;
        error = 0.0; last_error = 0.0; filtered_d = 0.0;
      }
    }
    /* Kelompok statemen kendali PID utama, deteksi simpang, dan penanganan garis hilang */
    else {
      bool is_crossing = (cross_debounce == 0) && (hit_count >= 5) &&
                         (on[0] || on[1]) && (on[6] || on[7]) && (on[3] || on[4]);
      if (is_crossing) {
        cross_count++;
        printf("\n>>> PERSIMPANGAN #%d TERDETEKSI: LURUS MELINTASI SIMPANG (pos=%.2f, %.2f) <<<\n",
               cross_count, gx, gy);
        state = ST_CROSS_JUNC;
        timer = 14;
        left_vel = BASE_SPEED;
        right_vel = BASE_SPEED;
      } else if (hit_count == 0) {
        lost_steps++;
        if (dist_meta < 0.16 && step_count > 500 && lost_steps >= 10) {
          state = ST_FINISH;
          printf("\n>>> META TERCAPAI (UJUNG GARIS): BERHENTI AMAN! pos=(%.3f, %.3f) step=%d <<<\n",
                 gx, gy, step_count);
          left_vel = 0.0; right_vel = 0.0;
        } else if (lost_steps >= 28) {
          printf("\n>>> RECOVERY: GARIS HILANG -> MUNDUR KE POSISI AMAN (pos=%.2f, %.2f) <<<\n",
                 gx, gy);
          state = ST_REC_PAUSE;
          timer = 6;
          lost_steps = 0;
          left_vel = 0.0; right_vel = 0.0;
        } else {
          double dir = (last_error >= 0.0) ? 1.0 : -1.0;
          left_vel  = dir * SEARCH_SPEED;
          right_vel = -dir * SEARCH_SPEED;
          st_label = "PID_CARI_SUDUT";
        }
      } else {
        /* Kelompok statemen perhitungan nilai P, I (anti-windup), D (LPF), dan kecepatan dinamis */
        lost_steps = 0;
        double pv = sum_w / (double)hit_count;
        error = pv;

        double P = kp * error;
        integral += error * Ts;
        if (integral >  INTEGRAL_MAX) integral =  INTEGRAL_MAX;
        if (integral < -INTEGRAL_MAX) integral = -INTEGRAL_MAX;
        double I = ki * integral;

        double deriv_raw = (error - last_error) / Ts;
        filtered_d = ALPHA_D * filtered_d + (1.0 - ALPHA_D) * deriv_raw;
        double D = kd * filtered_d;

        pid = P + I + D;
        last_error = error;

        double dyn_speed = BASE_SPEED - 0.25 * fabs(error);
        if (dyn_speed < 1.80) dyn_speed = 1.80;

        left_vel  = dyn_speed + pid;
        right_vel = dyn_speed - pid;
      }
    }

    /* Kelompok statemen aktuasi kecepatan akhir motor roda kiri dan kanan */
    left_vel  = clamp_speed(left_vel);
    right_vel = clamp_speed(right_vel);
    wb_motor_set_velocity(left_motor, left_vel);
    wb_motor_set_velocity(right_motor, right_vel);

    /* Kelompok statemen pencetakan log PID, sensor, dan GPS setiap 50 step */
    if (step_count % 50 == 0) {
      printf("[%5d] %-16s | S:[%d%d%d%d%d%d%d%d] err=%+5.2f PID=%+5.2f | L=%+5.2f R=%+5.2f | GPS(%+.2f,%+.2f)\n",
             step_count, st_label,
             on[0], on[1], on[2], on[3], on[4], on[5], on[6], on[7],
             error, pid, left_vel, right_vel, gx, gy);
    }
    step_count++;
  }

  /* Kelompok statemen pembersihan sumber daya Webots sebelum keluar */
  wb_robot_cleanup();
  return 0;
}
