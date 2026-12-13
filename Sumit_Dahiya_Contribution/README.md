# The Avengers - Thermal Search and Rescue Drone

## Project Overview

This project was developed for the Fall 2026 Introduction
to Robotics course at Georgia State University.

The system uses thermal image processing to identify
potential human heat signatures for search and rescue
applications. It detects candidate regions, generates
bounding boxes, and evaluates detection performance
against ground-truth pedestrian annotations.

## Software Requirements

- Python 3
- OpenCV
- NumPy

Additional environment dependencies are listed in
requirements.txt.

## Installation and Setup

Create a Python virtual environment:

```bash
python3 -m venv .venv
```

Activate the virtual environment:

```bash
source .venv/bin/activate
```

Install the dependencies:

```bash
python -m pip install -r requirements.txt
```

Run all commands from the repository root directory.

## Running the Project

### 1. Single Image Detection

```bash
python detect_warm_regions.py
```

Processes a thermal image and compares detected regions
against ground-truth pedestrian annotations.

Output:
- evaluation_result.png
- evaluation_report.csv

### 2. Batch Evaluation

```bash
python batch_evaluation.py
```

Evaluates the baseline detection algorithm across the
31 thermal images.

Output:
- batch_report.csv
- batch_results/

### 3. Improved Detection

```bash
python improve_detection.py
```

Tests eight detection configurations using the first
15 images for development and the remaining 16 images
for held-out evaluation.

The configuration with the highest development F1 score
is selected for held-out testing.

Output:
- experiment_results.csv
- Held-out performance metrics in the terminal

### 4. Generate Sample Thermal Image

```bash
python generate_sample.py
```

Generates a simulated thermal-style image containing
a warm human-shaped object and cooler background objects.

Output:
- real_thermal.png

### 5. Search and Rescue Demonstration

Run the live preview:

```bash
python rescue_demo.py --mode live
```

Generate a demonstration video:

```bash
python rescue_demo.py --mode video
```

Run both live preview and video recording:

```bash
python rescue_demo.py --mode both
```

Customize the playback speed:

```bash
python rescue_demo.py --mode video --fps 5
```

Press Q to stop the live preview.

Output:
- rescue_demo_output/thermal_rescue_demo.mp4
  (or AVI, depending on codec availability)
- rescue_demo_output/detection_log.csv

## Detection Methodology

1. Convert thermal images to grayscale.
2. Enhance contrast using histogram equalization.
3. Apply Gaussian blurring to reduce noise.
4. Apply binary intensity thresholding.
5. Extract contours from the binary mask.
6. Filter regions using area and aspect ratio.
7. Generate bounding boxes around candidate regions.
8. Evaluate predictions using Intersection over Union.

## Detection Parameters

| Parameter | Baseline | Rescue Demo |
|---|---:|---:|
| Intensity Threshold | 180 | 200 |
| Minimum Contour Area | 20 | 30 |
| Maximum Contour Area | Not applied | 1000 |
| Minimum Height-to-Width Ratio | Not applied | 1.2 |

The evaluation scripts use an IoU threshold of 0.3.

## Repository Structure

| File | Description |
|---|---|
| detect_warm_regions.py | Single-image detection and evaluation |
| batch_evaluation.py | Batch detection and evaluation |
| improve_detection.py | Parameter optimization and held-out testing |
| generate_sample.py | Synthetic thermal image generation |
| rescue_demo.py | Live preview and video export |
| groundTruth.txt | Ground-truth pedestrian annotations |
| conditions.txt | Dataset conditions |
| img_*.bmp | Thermal image dataset |
| requirements.txt | Python dependencies |
| README.md | Project documentation |

## Performance Evaluation

The evaluation scripts use the following metrics:

- True Positives (TP)
- False Positives (FP)
- False Negatives (FN)
- Precision
- Recall
- F1 Score (parameter experiments)

Precision = TP / (TP + FP)

Recall = TP / (TP + FN)

F1 Score = 2 * Precision * Recall / (Precision + Recall)

Predictions are matched to ground-truth annotations
using Intersection over Union (IoU).

Blue bounding boxes represent ground-truth pedestrians.
Green bounding boxes represent predicted regions.

## Limitations

- Warm regions do not always represent humans.
- Environmental heat sources may cause false positives.
- Detection performance depends on image quality.
- The demonstration processes prerecorded thermal images.
- Candidate detections require operator verification.
- GPS tracking and real rescue alerts are not implemented
  in the demonstration script.

## Troubleshooting

If a live preview window cannot be opened, use:

```bash
python rescue_demo.py --mode video
```

If video encoding fails, use live mode or check
the available video codecs.

Ensure that the thermal images and groundTruth.txt
are available in the repository root.

## Course Information

- University: Georgia State University
- Course: Introduction to Robotics
- Semester: Fall 2026
- Team: The Avengers