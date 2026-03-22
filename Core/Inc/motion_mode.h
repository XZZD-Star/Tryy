#ifndef MOTION_MODE_H
#define MOTION_MODE_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  MOTION_RUN_MODE_CAPTURE = 0,
  MOTION_RUN_MODE_RECOGNITION = 1
} motion_run_mode_t;

/* Change this macro to switch Task1 behavior. */
//#define MOTION_RUN_MODE_SELECT MOTION_RUN_MODE_CAPTURE
#define MOTION_RUN_MODE_SELECT MOTION_RUN_MODE_RECOGNITION

#ifdef __cplusplus
}
#endif

#endif /* MOTION_MODE_H */
