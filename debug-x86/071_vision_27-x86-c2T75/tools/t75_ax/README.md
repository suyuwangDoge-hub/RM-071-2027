# T75 on AX650

The SSH project is /root/27/071_vision_27-x86-c2T75_latest_20261230.
The default t75_norec.sh uses configs/standard4_T75_ax.yaml and assets/t75_yolov5.axmodel.
T75_BACKEND=CPU ./t75_norec.sh uses the original configs/standard4_T75_norec.yaml.
The two YAML files are independent. Keep field edits in sync if both modes are used.
Live mode retains existing communication settings. To replay without communication, run

    ./t75_norec.sh --recognition-only --video=logs/runs/1798578820148_a91397cf/raw_0000.avi --frames=60 --record-mode=off

## Board build and tests

    cmake -S . -B build -DT75_AX_INCLUDE="$PWD/build/ax_include"
    cmake --build build -j2 --target mt_auto_aim_debug recognition_async_test t75_ax_probe t75_replay
    bash tools/t75_ax/test_ax.sh

Keep the AX650 SDK headers from build/ax_include when recreating build.
The local sdk.py obtains them from AXERA-TECH/ax650n_bsp_sdk.
Backup of edited files is under backups/before_ax_20261230_133246.
The original CPU-only launcher can be restored by copying t75_norec.sh from that backup.

## Model build

The Windows build directory is D:/AX650-Pulsar2/project.
The isolated VMware guest uses Ubuntu userspace on Alpine Linux with Pulsar2 8.0 e9a1aa15.
The local launcher pulsar2-local corrects a duplicated axnn path in the package.
The model was exported from assets/yolov5.xml and yolov5.bin with export_t75.py,
Python 3.10, numpy and onnx 1.17.0. The existing best2-sim.onnx is unrelated.
Run validate.py at board project root with OpenVINO Python available to regenerate
tools/t75_ax/calibration.tar from historical recordings. The local copy is cal2.tar.
To recompile from Windows run python rebuild.py in the project directory.
This boots the dedicated VM and updates the local output only. Revalidate before deployment.

Input is packed RGB U8 NHWC 1x640x640x3. The model applies division by 255.
Output is float32 1x25200x22. Keep U16 on the configured output layers.
SHA256 0ddff3b05e157ed0137147c28c5db6eb75ec6f8b62352b323d7f0a3ba800386b

## Offline comparison

30 frames per clip, one in-flight frame per replay, timing includes image copy,
resize, inference and postprocess, excludes video decode and first frame.
A match requires the same frame, class and color and center distance <= 10 px.

| Recording | CPU ms | NPU ms | CPU count | NPU count | Matches |
|---|---:|---:|---:|---:|---:|
|1798578820148_a91397cf|139.210|27.2245|32|31|30|
|1798587711687_05267215|138.385|25.3717|56|57|56|
|1798588148829_6ef29081|134.866|25.8688|31|33|31|
|1798586642314_2271fdee|135.464|27.4900|28|30|26|

The second clip was outside calibration. CPU results are a comparison baseline.
These counts do not measure ground-truth accuracy or live camera FPS.
Final recognition-only run 1798612615570_b0c47119 finished 60 frames with two requests.

