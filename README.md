# Traffic Sign Detection – senseBox Eye

An IoT proof-of-concept for real-time traffic sign detection on a bicycle-mounted **senseBox Eye** (ESP32-S3). The system recognises three sign classes relevant for e-bike assistance and displays them on an attached RGB LED matrix.

# Dataset
The data is accessible under https://uni-muenster.sciebo.de/f/4133545293

# Library
The model library can be found in the zip file `ei-riss-arduino-1.0.5.zip`.

## Detected Classes

| Class | Sign | Label |
|---|---|---|
| Give way / Yield | Inverted triangle, red border, white background | `give_way` |
| Stop | Octagonal, red with white text | `stop` |
| Pedestrian crossing | Blue square with white pedestrian symbol | `pedestrian_crossing` |

## Repository Structure

```
.
├── BelgiumTSD/              # Belgian Traffic Sign Detection Benchmark data
├── GermanTSD/               # German Traffic Sign Detection Benchmark (GTSDB) data
├── senseBoxEyeData/         # Self-collected images from the senseBox Eye camera
│   ├── batch1/, batch2/     #   Organised in incremental batches
│   └── merged/              #   All batches combined (images + NDJSON annotations)
├── FinalData/               # Ready-to-upload dataset for Edge Impulse (generated)
│   ├── training/            #   80 % split – images + label files
│   └── testing/             #   20 % split – images + label files
├── src/
│   ├── prepare_final_data.py          # Dataset preparation script
│   ├── final_script.ino               # Main firmware (inference + display)
│   └── rgb_matrix_sign_circulation.ino # LED matrix display logic (standalone)
└── README.md
```

## Scripts

### `src/prepare_final_data.py`

Merges all three data sources, filters for the three target classes, converts images to JPG, and applies smart cropping so that small signs remain detectable after Edge Impulse's 96×96 resize. Outputs the `FinalData/` folder with an 80/20 train/test split in Edge Impulse's expected format (`info.labels` + `bounding_boxes.labels`).

```bash
python src/prepare_final_data.py
```

### `src/final_script.ino`

Main firmware for the senseBox Eye. Captures a 96×96 camera frame each loop iteration, runs the Edge Impulse object detection model, and:

- Shows a live camera preview with bounding boxes on the **OLED display**
- Lists detected classes with confidence bars on the OLED sidebar
- Drives the **12×8 RGB LED matrix**: detected signs are displayed as bitmap icons with a 3 s hold timer; multiple active signs rotate every 1.2 s
- Attention: Did not work during tests due to connection problems to sensebox eye.

### `src/rgb_matrix_sign_circulation.ino`

Standalone LED matrix display logic extracted from the main firmware. Manages hold timers and rotation for the three sign bitmaps