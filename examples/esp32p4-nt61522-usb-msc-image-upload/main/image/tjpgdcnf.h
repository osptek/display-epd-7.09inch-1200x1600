/* TJpgDec configuration for the EPD image pipeline (standalone, no LVGL). */
#pragma once

#define JD_SZBUF        4096   /* Stream input buffer size (bytes) */
#define JD_FORMAT       0      /* 0=RGB888 (BGR in buffer), 1=RGB565, 2=grayscale */
#define JD_USE_SCALE    0      /* Disable 1/2..1/8 downscale */
#define JD_TBLCLIP      1      /* Clip table values for accuracy */
#define JD_FASTDECODE   1      /* 0=compact, 1/2=faster (more RAM) */
