#include <math.h>
#include <string.h>
#include "camera.h"
#include "MAXCAM_Debug.h"
#include "ff.h"
#include "facedetection.h"   // IMAGE_W, WIDTH_DET (168), HEIGHT_DET (224), BYTE_PER_PIXEL
#include "capture.h"

#define S_MODULE_NAME "capture"

extern uint8_t box[4];       // x1, y1, x2, y2 from post_process.c

static int bx, by, bw, bh;   // squared box: left, top, width, height

void crop_prepare(void)
{
    int x1 = box[0], y1 = box[1], x2 = box[2], y2 = box[3];
    int w = x2 - x1, h = y2 - y1;
    if (w > h) { int d = w - h; y1 -= d / 2; y2 += d - d / 2; }  // too wide: grow vertically
    else       { int d = h - w; x1 -= d / 2; x2 += d - d / 2; }  // too tall: grow sideways
    bx = x1; by = y1; bw = x2 - x1; bh = y2 - y1;
}

void crop_row(const uint8_t *raw, int i, uint8_t *rgb)
{
    int yl = (int)round((float)i / CROP * bh);                 // which source row in the box
    if (yl > bh - 1) yl = bh - 1;
    for (int j = 0; j < CROP; j++) {
        int xl = (int)round((float)j / CROP * bw);             // which source column in the box
        if (xl > bw - 1) xl = bw - 1;
        int x = bx + xl, y = by + yl;                          // pixel in the 168x224 frame
        uint8_t r = 0, g = 0, b = 0;                           // outside the frame -> black
        if (x >= 0 && x < WIDTH_DET && y >= 0 && y < HEIGHT_DET) {
            const uint8_t *p = raw + (x * IMAGE_W + y) * BYTE_PER_PIXEL;  // stored rotated
            r = p[0] & 0xF8;                                   // RGB565: RRRRRGGG GGGBBBBB
            g = (uint8_t)((p[0] << 5) | ((p[1] & 0xE0) >> 3));
            b = (uint8_t)(p[1] << 3);
        }
        rgb[3 * j] = r; rgb[3 * j + 1] = g; rgb[3 * j + 2] = b;
    }
}

int save_crop(const char *path)
{
    static FIL f;                    // static: FIL holds a 512-byte buffer, keep it off the stack
    static uint8_t row[CROP * 3];    // one row at a time: 384 B instead of a 48 KB image buffer
    uint8_t *raw; uint32_t len, w, h; UINT n; FRESULT r;

    crop_prepare();
    camera_get_image(&raw, &len, &w, &h);   // the frame face_detection() just used
    if ((r = f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE)) != FR_OK) return r;
    for (int i = 0; i < CROP; i++) {
        crop_row(raw, i, row);
        r = f_write(&f, row, sizeof(row), &n);
        if (r != FR_OK || n != sizeof(row)) { f_close(&f); return r ? r : -1; }
    }
    return f_close(&f);
}

// Count session folders already in /doze (s00_awake, s01_dozing, ...),
// so the next session gets a fresh number and never overwrites old data.
int next_session(void)
{
    static DIR d;
    static FILINFO fi;
    int n = 0;
    if (f_opendir(&d, "/doze") == FR_OK) {
        while (f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {      // empty name = end of folder
            if ((fi.fattrib & AM_DIR) && fi.fname[0] == 's') n++; // only count session folders
        }
        f_closedir(&d);
    }
    return n;
}