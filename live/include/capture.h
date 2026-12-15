#ifndef CAPTURE_H
#define CAPTURE_H
#include <stdint.h>

#define CROP 128   // output crop is CROP x CROP x 3 (RGB), matches ai85cdnet

void crop_prepare(void);                                   // square the current box[]
void crop_row(const uint8_t *raw, int i, uint8_t *rgb);   // fill one output row (CROP*3 bytes)
int  save_crop(const char *path);                          // write the full crop to SD, 0 = OK
int  next_session(void);                                   // first unused session number in /doze
#endif