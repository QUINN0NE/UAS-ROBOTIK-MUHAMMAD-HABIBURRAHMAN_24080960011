#include <stdio.h>
#include <stdbool.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>

#define TIME_STEP         16
#define NB_GS             8
#define MAX_SPEED         6.28

#define BASE_SPEED        3.00
#define CORR_FAST         3.30
#define CORR_SLOW         1.90
#define TURN_OUTER        3.50
#define TURN_INNER        0.30
#define SHARP_OUTER       3.70
#define SHARP_INNER      -2.30
#define SEARCH_SPEED      2.50
#define MAX_LOST_TURN     95
#define MAX_LOST_META     20

#define THRESHOLD         550.0

static double clamp_speed(double v) {
  /* Kelompok statemen pembatasan kecepatan motor dalam rentang aman */
  if (v > MAX_SPEED) return MAX_SPEED;
  if (v < -MAX_SPEED) return -MAX_SPEED;
  return v;
}

int main(int argc, char **argv) {
  /* Kelompok statemen inisialisasi sistem robot dan motor roda */
  setvbuf(stdout, NULL, _IONBF, 0);
  wb_robot_init();

  WbDeviceTag left_motor  = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  /* Kelompok statemen aktivasi 8 sensor garis inframerah (gs0 sampai gs7) */
  WbDeviceTag gs[NB_GS];
  char name[8];
  int i;
  for (i = 0; i < NB_GS; i++) {
    sprintf(name, "gs%d", i);
    gs[i] = wb_robot_get_device(name);
    if (gs[i] == 0) {
      printf("[ERROR] Sensor %s tidak ditemukan!\n", name);
      wb_robot_cleanup();
      return 1;
    }
    wb_distance_sensor_enable(gs[i], TIME_STEP);
  }

  /* Kelompok statemen pencetakan informasi awal ke konsol */
  printf("=== PROJECT 2: LINE FOLLOWER NON-PID (8 SENSOR - TRACK UAS) ===\n");
  printf("Mahasiswa : MUHAMMAD HABIBURRAHMAN (24080960011)\n");
  printf("BASE_SPEED=%.2f | THRESHOLD=%.0f\n\n", BASE_SPEED, THRESHOLD);

  int last_dir = 0;
  int lost_steps = 0;
  int step_count = 0;
  int straight_steps = 0;
  bool finished = false;

  /* Kelompok statemen loop utama pembacaan sensor dan navigasi non-PID */
  while (wb_robot_step(TIME_STEP) != -1) {
    double val[NB_GS];
    int on[NB_GS];
    int hit_count = 0;

    /* Kelompok statemen pembacaan dan binerisasi 8 sensor ground */
    for (i = 0; i < NB_GS; i++) {
      val[i] = wb_distance_sensor_get_value(gs[i]);
      on[i] = (val[i] < THRESHOLD) ? 1 : 0;
      hit_count += on[i];
    }

    /* Kelompok statemen penghentian permanen setelah mencapai garis Meta */
    if (finished) {
      wb_motor_set_velocity(left_motor, 0.0);
      wb_motor_set_velocity(right_motor, 0.0);
      continue;
    }

    double left_vel = 0.0;
    double right_vel = 0.0;
    const char *aksi = "STOP_AMAN";

    /* Kelompok statemen penanganan kehilangan garis (pencarian sudut atau berhenti di Meta) */
    if (hit_count == 0) {
      lost_steps++;
      int max_search = (last_dir == 0 || straight_steps > 25) ? MAX_LOST_META : MAX_LOST_TURN;
      if (lost_steps <= max_search && last_dir != 0) {
        if (last_dir < 0) {
          left_vel  = -SEARCH_SPEED;
          right_vel =  SEARCH_SPEED;
          aksi = "CARI_KIRI";
        } else {
          left_vel  =  SEARCH_SPEED;
          right_vel = -SEARCH_SPEED;
          aksi = "CARI_KANAN";
        }
      } else if (lost_steps <= MAX_LOST_META) {
        left_vel  = BASE_SPEED * 0.55;
        right_vel = BASE_SPEED * 0.55;
        aksi = "CEK_META_FINISH";
      } else {
        left_vel = 0.0;
        right_vel = 0.0;
        aksi = "BERHENTI_META";
        finished = true;
        printf("\n>>> META / FINISH TERCAPAI: ROBOT BERHENTI AMAN (step=%d) <<<\n", step_count);
      }
    } else {
      /* Kelompok statemen pengelompokan status sensor kiri, tengah, dan kanan */
      lost_steps = 0;

      bool left_sharp  = on[0];
      bool left_med    = on[1];
      bool left_soft   = on[2];
      bool center      = on[3] || on[4];
      bool right_soft  = on[5];
      bool right_med   = on[6];
      bool right_sharp = on[7];

      /* Kelompok statemen penyeberangan persimpangan silang (+) atau penentuan arah belok non-PID */
      if (hit_count >= 5 && (on[0] || on[1]) && (on[6] || on[7]) && center) {
        left_vel  = BASE_SPEED;
        right_vel = BASE_SPEED;
        aksi = "LURUS_PERSIMPANGAN";
        last_dir = 0;
        straight_steps++;
      } else {
        /* Kelompok statemen pembaruan memori arah terakhir */
        if (left_sharp || left_med) { last_dir = -1; straight_steps = 0; }
        else if (right_sharp || right_med) { last_dir = 1; straight_steps = 0; }
        else if (center && !left_soft && !right_soft) { last_dir = 0; straight_steps++; }
        else { straight_steps = 0; }

        /* Kelompok statemen percabangan kecepatan untuk tikungan tajam, belok sedang, koreksi, dan lurus */
        if (left_sharp && !right_sharp) {
          left_vel  = SHARP_INNER;
          right_vel = SHARP_OUTER;
          aksi = "BELOK_KIRI_TAJAM";
        } else if (right_sharp && !left_sharp) {
          left_vel  = SHARP_OUTER;
          right_vel = SHARP_INNER;
          aksi = "BELOK_KANAN_TAJAM";
        } else if (left_med && center) {
          left_vel  = TURN_INNER;
          right_vel = TURN_OUTER;
          aksi = "BELOK_KIRI_TERKENDALI";
        } else if (right_med && center) {
          left_vel  = TURN_OUTER;
          right_vel = TURN_INNER;
          aksi = "BELOK_KANAN_TERKENDALI";
        } else if (left_med) {
          left_vel  = SHARP_INNER * 0.5;
          right_vel = SHARP_OUTER;
          aksi = "KOREKSI_KIRI_SEDANG";
        } else if (right_med) {
          left_vel  = SHARP_OUTER;
          right_vel = SHARP_INNER * 0.5;
          aksi = "KOREKSI_KANAN_SEDANG";
        } else if (left_soft && !right_soft) {
          left_vel  = CORR_SLOW;
          right_vel = CORR_FAST;
          aksi = "KOREKSI_KIRI";
        } else if (right_soft && !left_soft) {
          left_vel  = CORR_FAST;
          right_vel = CORR_SLOW;
          aksi = "KOREKSI_KANAN";
        } else {
          left_vel  = BASE_SPEED;
          right_vel = BASE_SPEED;
          aksi = "LURUS";
        }
      }
    }

    /* Kelompok statemen aktuasi kecepatan motor roda kiri dan kanan */
    left_vel  = clamp_speed(left_vel);
    right_vel = clamp_speed(right_vel);
    wb_motor_set_velocity(left_motor, left_vel);
    wb_motor_set_velocity(right_motor, right_vel);

    /* Kelompok statemen pencetakan log pembacaan 8 sensor dan kecepatan motor tiap 40 step */
    if (step_count % 40 == 0) {
      printf("[%5d] S:[%d%d%d%d%d%d%d%d] | %-22s | L=%+5.2f R=%+5.2f\n",
             step_count,
             on[0], on[1], on[2], on[3], on[4], on[5], on[6], on[7],
             aksi, left_vel, right_vel);
    }
    step_count++;
  }

  /* Kelompok statemen pembersihan sumber daya Webots sebelum keluar */
  wb_robot_cleanup();
  return 0;
}
