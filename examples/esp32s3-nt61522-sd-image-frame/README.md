# ESP32-S3 SD 卡图片相框 / SD Image Frame

7.09″ 1200×1600 六色 EPD（NT61522 ×2）+ ESP32-S3。图片存放在 **SD 卡**根目录，
**长按 EC11 旋钮按键（GPIO45）≥ 1.5 秒**，固件挂载 SD 卡、取“下一张”图片，
解码（方向归一 + 居中裁剪到 1200×1600 + 六色抖动）并刷新到墨水屏。

## 使用

1. 用读卡器把 `.jpg` / `.jpeg` / `.png` 拷到 FAT/FAT32 SD 卡**根目录**。
2. 把卡插入板子（带电插拔时刷新期间请勿拔卡）。
3. 长按 EC11 按键 ≥ 1.5 秒 → 显示下一张。图片按文件名（不区分大小写）排序，
   上次显示的文件名保存在 NVS，显示到最后一张后回到第一张。
4. 长按 BOOT（GPIO0）≥ 3 秒 → 全屏刷白。

每次只在需要时挂载 SD 卡，处理完立即卸载。某张图解码失败时会跳过，再按一次显示下一张。
刷新需要数十秒。

| ![img1](images/img1.JPG) | ![img2](images/img2.JPG) |
| ------------------------ | ------------------------ |
| 实物接线与显示效果 / wiring and displayed image | 全屏刷白后的状态 / after the full-white refresh |

## 图片建议

- 推荐 1200×1600（3:4）baseline JPEG 或 PNG，约 2 MP 以内。
- PNG 以整幅 RGB（宽×高×3 字节）解码，8 MB PSRAM 下约上限 2 MP（如 1200×1600）；更大的请先缩小。
- **渐进式（progressive）JPEG 需要整幅系数缓冲，8 MB PSRAM 下超过约 2.5 MP 会内存不足**，
  请缩小或另存为 baseline。
- S3 无硬件 JPEG，使用软件解码（esp_new_jpeg / TJpgDec / stb_image / libjpeg-turbo）。
- 未做色彩校准，六色墨水屏色域有限且受温度影响。

## 硬件与引脚（见 `main/bsp/board_pins.h`）

| 功能 | GPIO | 备注 |
| --- | --- | --- |
| EPD RST_N | 47 | J2-2 |
| EPD BUSY_N | 38 | J2-3 |
| EPD DC_X | 39 | J2-4 |
| EPD CSB_M | 40 | J2-5 |
| EPD CSB_S | 41 | J2-6 |
| EPD SCL | 42 | J2-7 |
| EPD SI0 | 16 | J2-8 |
| EPD SI1 | 15 | J2-9 |
| EPD SI2 | 14 | J2-10 |
| EPD SI3 | 13 | J2-11 |
| SD CLK | 6 | SDMMC2_CK |
| SD CMD | 4 | SDMMC2_CMD |
| SD D0 | 7 | SDMMC2_D0 |
| SD D1 | 8 | SDMMC2_D1 |
| SD D2 | 1 | SDMMC2_D2 |
| SD D3 | 2 | SDMMC2_D3 |
| EC11 PUSH | 45 | 低电平有效，长按切图 |
| BOOT | 0 | 低电平有效，长按刷白 |

需要 8 MB 八线 PSRAM、16 MB flash（见 `sdkconfig.defaults`）。

## 构建

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```

需要 ESP-IDF v6.1+，组件由 `main/idf_component.yml` 自动拉取。

---

## English summary

- Copy `.jpg` / `.jpeg` / `.png` files to the **root** of a FAT/FAT32 SD card with a card reader and insert it.
- **Hold EC11 push (GPIO45) ≥ 1.5 s** → mount the card, show the next image (sorted by file name, wraps around; the last shown name is kept in NVS), unmount. A file that fails to decode is skipped on the next press.
- **Hold BOOT (GPIO0) ≥ 3 s** → full-white refresh.
- Each press triggers once; keep holding until the panel starts changing, then release.
- Recommended: baseline JPEG or PNG around 1200×1600 (≤ ~2 MP). Progressive JPEG needs a full-image coefficient buffer and may run out of the 8 MB PSRAM.
- Power: the EPD refresh draws a large current spike; a weak USB source can trigger the brown-out detector (chip resets right at "EPD refresh start"). Use a good cable/port or add a bulk capacitor on the EPD 3V3 rail.
- Pin mapping: see `main/bsp/board_pins.h`. Build: `idf.py set-target esp32s3 && idf.py build` (ESP-IDF v6.1+).
- No color calibration is applied; the six-color gamut is limited and temperature dependent.
