#include <math.h>
#include <string.h>
#include "camera.h"
#include "MAXCAM_Debug.h"
#include "facedetection.h"   // IMAGE_W, WIDTH_DET (168), HEIGHT_DET (224), BYTE_PER_PIXEL
#include "capture.h"

#if defined(LIB_SDHC) && (LIB_SDHC == 1)
#include "ff.h"
#endif

#define S_MODULE_NAME "capture"

void crop_prepare_rect(const uint8_t box[4], crop_rect_t *rect)
{
    int x1 = box[0], y1 = box[1], x2 = box[2], y2 = box[3];
    int w = x2 - x1;
    int h = y2 - y1;
    if (w > h) {
        int d = w - h;
        y1 -= d / 2;
        y2 += d - d / 2;
    } else {
        int d = h - w;
        x1 -= d / 2;
        x2 += d - d / 2;
    }
    rect->bx = x1;
    rect->by = y1;
    rect->bw = (x2 - x1) > 0 ? (x2 - x1) : 1;
    rect->bh = (y2 - y1) > 0 ? (y2 - y1) : 1;
}

void crop_row_rect(const uint8_t *raw, const crop_rect_t *rect, int i, uint8_t *rgb)
{
    int yl = (int)round((float)i / CROP * rect->bh);
    if (yl > rect->bh - 1) {
        yl = rect->bh - 1;
    }
    for (int j = 0; j < CROP; j++) {
        int xl = (int)round((float)j / CROP * rect->bw);
        if (xl > rect->bw - 1) {
            xl = rect->bw - 1;
        }
        int x = rect->bx + xl;
        int y = rect->by + yl;
        uint8_t r = 0, g = 0, b = 0;
        if (x >= 0 && x < WIDTH_DET && y >= 0 && y < HEIGHT_DET) {
            const uint8_t *p = raw + (x * IMAGE_W + y) * BYTE_PER_PIXEL; // stored rotated
            r = p[0] & 0xF8;                                            // RGB565: RRRRRGGG GGGBBBBB
            g = (uint8_t)((p[0] << 5) | ((p[1] & 0xE0) >> 3));
            b = (uint8_t)(p[1] << 3);
        }
        rgb[3 * j] = r;
        rgb[3 * j + 1] = g;
        rgb[3 * j + 2] = b;
    }
}

#if defined(LIB_SDHC) && (LIB_SDHC == 1)
int save_crop(const char *path, const uint8_t box[4])
{
    static FIL f;                    // static: FIL holds a 512-byte buffer, keep it off the stack
    static uint8_t row[CROP * 3];    // one row at a time: 384 B instead of a 48 KB image buffer
    crop_rect_t rect;
    uint8_t *raw;
    uint32_t len, w, h;
    UINT n;
    FRESULT r;

    crop_prepare_rect(box, &rect);
    camera_get_image(&raw, &len, &w, &h);
    if ((r = f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE)) != FR_OK) {
        return r;
    }
    for (int i = 0; i < CROP; i++) {
        crop_row_rect(raw, &rect, i, row);
        r = f_write(&f, row, sizeof(row), &n);
        if (r != FR_OK || n != sizeof(row)) {
            f_close(&f);
            return r ? r : -1;
        }
    }
    return f_close(&f);
}

int next_session(void)
{
    static DIR d;
    static FILINFO fi;
    int n = 0;
    if (f_opendir(&d, "/doze") == FR_OK) {
        while (f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
            if ((fi.fattrib & AM_DIR) && fi.fname[0] == 's') {
                n++;
            }
        }
        f_closedir(&d);
    }
    return n;
}
#endif
