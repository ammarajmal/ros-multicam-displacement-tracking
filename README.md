# Multi-Camera Fiducial Tracking for Real-Time 3-D Displacement Measurement (ROS)

ROS Noetic workspace for a **software-synchronised, multi-camera vision system** that tracks AprilTag fiducial markers and reports 3-D displacement in real time. It is the implementation behind:

> A. Ajmal, T. Mehmood, J. Won, C. Shim, "A ROS-Based Multi-Camera Framework for Real-Time 3-D Structural Displacement Tracking," *IEEE Access*, vol. 14, pp. 72136–72150, 2026. [doi:10.1109/ACCESS.2026.3692387](https://doi.org/10.1109/ACCESS.2026.3692387)

<p align="center"><img src="docs/figures/architecture_dissertation_v4.png" width="540" alt="Architecture: camera nodes with Chrony clocks, ROS processing node (pose estimation, time synchronization, coordinate transform, displacement tracking), GUI, logging and digital twin"></p>
<p align="center"><sub>System architecture (from the PhD dissertation, Fig. 3.1).</sub></p>

## Results (laboratory validation against a laser displacement sensor)

| Metric | Result |
|---|---|
| In-plane displacement RMSE, 3 cameras × 3 specimens | **0.14–0.40 mm** (correlation 0.991–0.999) |
| Repeatability, 60 sinusoidal runs (1–11 Hz) | RMSE 0.181 ± 0.086 mm |
| Camera-to-laser timing lag | 0.8–2.5 ms |
| Inter-camera timing lag | ≤ 1.5 ms (software only, no hardware trigger) |
| Capture-to-displacement latency | < 100 ms |

Specimens: a cantilever, a box on a shaking table, and a five-storey shear-building model.

<table>
<tr>
<td width="50%"><img src="docs/figures/result_cantilever_free_vibration.png" alt="Cantilever free vibration: three cameras overlap the laser"></td>
<td width="50%"><img src="docs/figures/result_shear_building_sweep.png" alt="Shear building top floor, 0-30 Hz sine sweep: three cameras overlap the laser"></td>
</tr>
<tr>
<td align="center"><sub>Cantilever, free vibration: three cameras vs. laser (LDS)</sub></td>
<td align="center"><sub>Shear building, top floor, 0–30 Hz sine sweep</sub></td>
</tr>
<tr>
<td width="50%"><img src="docs/figures/result_fdd_spectrum.png" alt="Frequency domain decomposition singular-value spectrum with five identified modes"></td>
<td width="50%" align="center"><img src="docs/figures/setup_shear_building.jpg" width="230" alt="Three cameras tracking AprilTag markers on a five-storey shear-building model"></td>
</tr>
<tr>
<td align="center"><sub>Shear building: five modes identified from camera data (FDD), within 4 % of the updated model</sub></td>
<td align="center"><sub>Lab setup: three cameras, markers on floors 1, 3 and 5</sub></td>
</tr>
</table>

## System

```
 camera i ──► /sony_cam{i}/image_raw ──► AprilTag node ──► /sony_cam{i}/.../fiducial_transforms ─┐
 (1 NUC per camera, Chrony-disciplined clocks)   (pose, reference frame, outlier filter)          │
                                                                                                   ▼
                                         multi-camera sync logger (ApproximateTime, slop 10 ms) ──► CSV
```

- **Hardware:** 3 × Sony RX10 IV (nominal 60 fps, 1920 × 1080), 3 × Intel NUC 13 Pro, Ethernet.
- **Time synchronisation:** Chrony host-clock discipline, capture-time header stamps, and `message_filters` ApproximateTime tuple formation (queue 10, slop 10 ms).
- **Detection:** AprilTag `tag36h11` (20 mm by default) via `pupil_apriltags`. The reference pose is averaged over the first 20 frames, followed by outlier rejection and Savitzky–Golay smoothing.
<p align="center"><img src="docs/figures/sync_tuple_formation.png" width="520" alt="ApproximateTime tuple formation across three camera streams"><br><sub>Tuple formation across three camera streams (ROS ApproximateTime)</sub></p>

- **Operator GUI:** CustomTkinter app for launching cameras and detectors, recording, and live displacement/FFT plots.

## Packages

| Package | Purpose |
|---|---|
| `src/sony_cam` | Camera driver launch files, calibration, marker pixel-coverage tools |
| `src/tesol_detect` | AprilTag detection node (`april_marker.py`) and multi-camera time-sync logger (`time_sync_logger.py`) |
| `src/python_camera_driver` | Driver for GigE industrial cameras (MindVision SDK) used in earlier experiments |
| `src/offline_apriltag` | Offline AprilTag detection on recorded video |
| `src/gsim_urdf_pkg`, `src/my_gazebo_model` | Gazebo model of the shear-building specimen for testing the pipeline in simulation |
| `gui/gui1.py` | Acquisition and visualisation GUI |

## Quick start

```bash
# Ubuntu 20.04, ROS Noetic
git clone --recursive https://github.com/ammarajmal/ros-multicam-displacement-tracking.git
cd ros-multicam-displacement-tracking && rosdep install --from-paths src --ignore-src -y && catkin build
source devel/setup.bash

# on each camera computer (i = 1, 2, 3)
roslaunch sony_cam use_cam.launch launch_nuc:=sony_cam1
roslaunch tesol_detect use_tesol_april.launch launch_nuc:=sony_cam1 tag_size:=0.02

# on the logging computer
rosrun tesol_detect time_sync_logger.py _time_stop:=60
```

## Offline comparison with a laser reference

`analysis/compare_displacements.py` compares camera displacement CSVs with a laser displacement sensor (LDS) record: it resamples all signals to a common time base and reports MAE, RMSE, bias, correlation and the dominant-frequency difference (JSON, optional plots).

```bash
python3 analysis/compare_displacements.py --camera-files cam1.csv cam2.csv cam3.csv \
    --lds-file lds.csv --time-column stamp --value-column x \
    --lds-time-column stamp --lds-value-column displacement \
    --time-scale 1e-9 --lds-time-scale 1e-9 --output-dir results --plot
```

> Note: `max_abs_error` is sensitive to the first and last samples where records do not overlap; trim the records to the common window for a fair peak-error value.

## Author

**Ammar Ajmal**, PhD (Chung-Ang University, Seoul), Robotics Perception & Computer Vision Engineer
[LinkedIn](https://www.linkedin.com/in/ammarajmal) · [Google Scholar](https://scholar.google.com/citations?user=x70zFbcAAAAJ)

Figures: from the IEEE Access paper above and the author's PhD dissertation.

## License

GPL-3.0 (see `LICENSE`).
