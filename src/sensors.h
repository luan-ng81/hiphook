#ifndef SENSORS_H_
#define SENSORS_H_

#include <stdint.h>

typedef struct {
	float battery;
	float weight;
	float accel_mag;
} sensors_t;

int initialize_sensors();
sensors_t *get_sensors_ptr(void);
void sensors_read_load_cell(void);
void sensors_read_motion(void);
void sensors_run_vibration(void);
void sensors_stop_vibration(void);
float sensors_read_battery(void);
void sensors_thread(void *p1, void *p2, void *p3);

#endif // SENSORS_H_
