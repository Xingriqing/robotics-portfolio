import sensor, image, time

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)  # 320x240
sensor.set_windowing((10, 120, 300, 120))  # 裁剪下半部分 (y=120~240)
sensor.skip_frames(200)

clock = time.clock()
thresholds = [(0, 100, 19, 78, 0, 46)]  # 红色阈值

while True:
    clock.tick()
    img = sensor.snapshot()

    # 检测色块（仅在下半部分）
    for blob in img.find_blobs(thresholds, pixels_threshold=100, area_threshold=2000, merge=True):
        img.draw_rectangle(blob.rect())

    print(clock.fps())
