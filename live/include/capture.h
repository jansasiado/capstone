#ifndef CAPTURE_H
#define CAPTURE_H

#include <stdint.h>

#define CROP 128   // output crop is CROP x CROP x 3 (RGB), matches ai85cdnet

typedef struct {
    int bx;
    int by;
    int bw;
    int bh;
} crop_rect_t;

void crop_prepare_rect(const uint8_t box[4], crop_rect_t *rect);
void crop_row_rect(const uint8_t *raw, const crop_rect_t *rect, int i, uint8_t *rgb);

#if defined(LIB_SDHC) && (LIB_SDHC == 1)
int save_crop(const char *path);
int next_session(void);
#endif

#endif
