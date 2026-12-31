# Wall-e
This project develops a robot head that can track the person's head when the person waves at the robot head.

## How does it work?
<img width="1000" alt="moretea_head2 drawio" src="https://github.com/user-attachments/assets/02b7ceed-20e5-4508-9a32-e088f1567f5d" />


## Setting Up the Robot
**Step 1:** Connect the ESP32 to WSL via USB

Refer to the Microsoft documentation for more details https://learn.microsoft.com/en-us/windows/wsl/connect-usb)
1.	Connect the ESP32 via USB cable to the PC or laptop.
2.	To get the list of USB serial devices, open PowerShell and run:
    ```
    usbipd list
    ```
    Identify the device and the corresponding BUSID.
2.	To bind the USB device, run the following command (note that administrator rights are needed):
    ```
    usbipd bind --busid <BUSID>
    ```
    Replace <BUSID> with the bus ID of the device.
3.	After binding, run:
    ```
    usbipd attach --wsl --busid <BUSID>
    ```
4.	To verify the connection on the WSL side, open the WSL terminal and run: 
    ```
    dmesg | tail
    ```
    For ESP32 connection, record down the device path “/dev/ttyUSB*” as it will be needed for running the micro-ROS agent.

**Step 2:** Upload the ESP32 firmware
1. Navigate to the neck_test4 folder:
    ```
    cd wall-e/neck_test4
    ```
2.	Compile and upload the firmware to the ESP32:
    ```
    pio run
    pio run -t upload
    ```

**Step 3:** Run the micro-ROS agent
1.	Open a new WSL terminal and navigate to the microros workspace directory:
    ```
    cd microros_ws
    ```
2.	Source the ROS 2 environment:
    ```
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    ```
3.	Skip this step if the microros agent has been created and built previously:
    ```
    ros2 run micro_ros_setup create_agent_ws.sh
    ros2 run micro_ros_setup build_agent.sh
    ```
4.	To start the micro-ROS agent, run the command below:
    ```
    ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB*
    ```
    Replace "/dev/ttyUSB*" with the actual serial device path obtained in Step 1. Then, press **EN button** of the ESP32 to establish a connection with the micro-ROS agent.

**Step 4:** Run the ROS 2 coordinator node
1.	Open a new WSL terminal and navigate to the coordinator’s ROS 2 workspace:
    ```
    cd wall-e/coordinator_ws
    ```
2.	Source the ROS 2 environment, source the workspace environment after building it, and run the coordinator node:
    ```
    source /opt/ros/humble/setup.bash

    rosdep install -i --from-path src --rosdistro humble -y
    colcon build --packages-select tutorial_interfaces cpp_pubsub
    
    . install/setup.bash
    ros2 run cpp_pubsub listener_cam_2
    ```

**Step 5:** Run the Vision Node
1.	Open a new WSL terminal and navigate to the vision’s ROS 2 workspace:
    ```
    cd wall-e/webcam-part
    ```
2.	Source the ROS 2 environment, activate the Python virtual environment, and source the ROS 2 workspace environment
    ```
    source /opt/ros/humble/setup.bash
    ```
3. (only for first-time setup) Create the virtual environment and add all the required libraries
   ```
   python3 -m venv .venv --system-site-packages
   touch .venv/COLCON_IGNORE
   source .venv/bin/activate
   pip install opencv-python
   pip install mediapipe
   pip install "numpy<2.0"
   ```
4. Build the package and source the workspace environment:
    ```
    rosdep install -i --from-path src --rosdistro humble -y
    colcon build --packages-select tutorial_interfaces py_pubsub
   
    source install/setup.bash
    ```
5. Navigate to the Python script directory and run the Python script:
    ```
    cd src/py_pubsub/face_hand_py
    python3 face_handwave_ros.py
    ```
