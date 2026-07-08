# MaixCamPro Workspace

This directory holds the MaixCamPro-side reference app, config, and protocol notes.

Recommended flow:

1. Start the RK bridge:
   ```bash
   cd /home/zonesion/Desktop/rt_robot_competition_2026
   ./scripts/start_maixcampro_bridge.sh
   ```
   Or start the full RK-side vision stack:
   ```bash
   ./scripts/start_vision_stack_config.sh start_bridge:=true start_target_selector:=true start_reaction:=true
   ```
2. For USB Type-C networking, copy this directory to the MaixCamPro as
   `/root/rt_robot_maixcampro`, then run the loop client on the MaixCamPro:
   ```bash
   cd /root/rt_robot_maixcampro
   ./scripts/start_usb_client.sh
   ```
   The USB default used by this project is:
   ```text
   RK3588 USB IP: 10.103.141.100
   MaixCamPro USB IP: 10.103.141.1
   TCP port: 9100
   ```
   The mock USB config is still useful for communication-only tests. For the
   real camera/inference path, first run:
   ```bash
   cd /root/rt_robot_maixcampro
   ./scripts/probe_camera.sh
   ./scripts/start_usb_real_client.sh
   ```
   The real USB config opens the Maix camera first, then lazy-loads the YOLO
   detector. This order avoids Maix multimedia initialization failures seen when
   the detector is loaded before the camera. The current verified model path is
   `/root/models/yolov5s.mud`.
   If SSH key login to the MaixCAM Pro is available from RK, use:
   ```bash
   cd /home/zonesion/Desktop/rt_robot_competition_2026
   ./scripts/deploy_maixcampro_client.sh
   ```
   If SSH login is not available, serve a tarball from RK over the USB network:
   ```bash
   cd /home/zonesion/Desktop/rt_robot_competition_2026
   ./scripts/serve_maixcampro_package.sh start
   ```
   Then run the printed install command on MaixCAM Pro. Current default:
   ```bash
   wget -O - http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh
   ```
3. For a one-shot local smoke test, run:
   ```bash
   cd /home/zonesion/Desktop/rt_robot_competition_2026/maixcampro/src
   python3 main.py --config ../configs/maixcampro_example.json
   ```
4. Verify on RK:
   ```bash
   rostopic echo -n 1 /vision/detections
   ./scripts/check_maixcampro_usb.sh
   ```

The reference app does three things in order:

- opens the camera
- prints the measured frame size and FPS
- sends JSON Lines detection messages to the RK bridge

Current real-hardware status:

- USB network to RK is live at `10.103.141.100` <-> `10.103.141.1`.
- RK bridge listens on TCP `9100`.
- `/vision/detections`, `/vision/target`, and `/vision/reaction_cmd_vel` are
  live on the RK ROS graph.
- The final competition target is not chosen yet. Use
  `../scripts/record_vision_detection_samples.sh` to test candidate objects
  against the current model before setting `target_labels`.
