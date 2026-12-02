#ifndef TRACK_H
#define TRACK_H

/* Follows hand position packets from the camera board (XBee) with the arm. */
void track_run(void);

/* Test without cameras or XBee: moves the arm to home, then along a smooth
   path with the same short steps as track_run(), and stops at home. */
void track_sweep_run(void);

#endif
