# mobile_robot
1. Install ROS2 Control
```bash 
sudo apt-get install ros-humble-ros2-control
```

2.  Install ROS2 controllers package
 ```bash
 sudo apt-get install ros-humble-ros2-controllers
 ```

3. Install Xacro Package

```bash
sudo apt-get install ros-humble-xacro
```
4. Install Gazebo

```bash
sudo apt-get install ros-humble-ros-gz*
```
5. Install Gazebo ROS2 control 

```bash
sudo apt-get install ros-humble-*-ros2-control
```
6. Install joint state publisher gui

```bash
sudo apt-get install ros-humble-joint-state-publisher-gui
```
7. Install Turtlesim node

```bash
sudo apt-get install ros-humble-turtlesim
```
8. Install Localization package

```bash
sudo apt-get install ros-humble-robot-localization
```
9. Install Joystick package

```bash
sudo apt-get install ros-humble-joy
```

10. Install Teleop package

```bash
sudo apt-get install ros-humble-joy
```
11.  Install TF Transformation 

```bash
sudo apt-get install ros-humble-tf-transformations

```

12. Install python package transform3d

```bash
pip install tranforms3d

```

# MAXON CAN COMMUNICATION 

## Hardware Setup

1. connect both EPOS controllers to each other using CAN to CAN connection cable and one of them to the kvaser 
2. Connect the CANH (While) of the EPOS4 to the CANH (pin 7) of kvaser and CANL(brown) to CANL (pin2) of kvaser, GND(green) to pin3 and shield to pin5 of kvaser connector
![Alt text](images/nodeid3.png)
![Alt text](images/nodeid4.png)
3. Slected the node ids by changing the dip switches in EPOS for controller (our case switch 1 for node id 1 and 2 for node id 2)

![Alt text](images/nodeid2.png)

4. Turn on the terminator resister for both controll using dip switch 7. 

![Alt text](images/nodeid.png)


## Software Setup


1. Download the kvaser sdk


[Click Here](https://kvaser.com/product/kvaser-usbcan-pro-2xhs-v2/)

2. Install the header files by issuing the command

```bash

sudo apt-get install build-essential 

sudo apt-get install linux-headers-`uname -r` 

sudo apt-get install pkg-config 

```
3. Extract the sdk and navigate to linuxcan

```bash 
cd linuxcan
```
4. Build the Drivers

```bash
make
```
5. Install the Drivers

```bash
sudo make install
```
6. Install and load the virtual and PCI drivers

```bash
sudo make load
```
7. Navigate to the linuxcan-5.50-source-only.dkms and the dkms_source_tree and install the drivers

```bash
sudo make
sudo make install
```

8. Download and Install Kvaser CANlib SDK 
```bash
wget --content-disposition "https://www.kvaser.com/downloads-kvaser/?utm_source=software&utm_ean=7330130981966&utm_status=latest"
tar xvzf kvlibsdk.tar.gz
cd kvlibsdk
sudo make
sudo make install
sudo mod_probe kvaser_usb

```
9. Its better to remove the virtualcan by 

```bash
sudo modprobe -r kvvirtualcan

```
10. Reboot the system and then check  if it shows can0 using the command
```bash
ip link show

```
if it does not show cano then follow these steps

1. Unload Linux CAN drivers

```bash
sudo modprobe -r kvvirtualcan
sudo modprobe -r leaf
sudo modprobe -r kvcommon
sudo modprobe -r kvaser_usb

```
If any fail due to “module in use”, unplug the Kvaser USB cable and try again.
2. Load SocketCAN base modules

```bash
sudo modprobe can
sudo modprobe can_raw
sudo modprobe can_dev

```
3. Load SocketCAN driver for Kvaser USB

```bash
sudo modprobe kvaser_usb
lsmod | grep kvaser
```

4. Replug the Kvaser USB device and check

```bash
ip link show
```
5. Bring CAN up

```bash
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000

```
check status

```bash
ip -details link show can0

```
## Manual Testing

1. Bring of can0

```bash
sudo ip link set can0 up type can bitrate 1000000
```
2. Verify

```bash
ip link show can0

```
3.  Open the terminal and type

```bash
candump can0
```
4.  Open another terminal and paste these commonds one bye one for 20000rpms for node 1

```bash
# Set mode to Profile Velocity
cansend can0 601#2F60600003000000
cansend can0 602#2F60600003000000

# Clear Faults
cansend can0 601#2F60600080000000
cansend can0 602#2F60600080000000

# Shutdown
cansend can0 601#2B40600006000000
cansend can0 602#2B40600006000000

# Switch On
cansend can0 601#2B4060000F000000
cansend can0 602#2B4060000F000000

# Enable Operation
cansend can0 601#2B4060001F000000
cansend can0 602#2B4060001F000000

# Set target velocity = 20,000 rpm
cansend can0 601#23FF6000204E0000
cansend can0 602#23FF6000204E0000

# Wait 2 seconds
sleep 2

# Stop motor
cansend can0 601#2B40600000000000
cansend can0 601#2B40600000000000
```
## Maxon Epos4 Linux Library Setup

1.  Navigate to /EPOS-Linux-Library-En/EPOS_Linux_Library and type the command
```bash
sudo bash ./install.sh
```
2. Then navigat to the examples and type

```bash
make
```
3. Your cpp file should match like this
```bash
void SetDefaultParameters()
{
	//USB
	g_usNodeId = 1;
	g_deviceName = "EPOS4"; 
	g_protocolStackName = "CANopen"; 
	g_interfaceName = "CAN_kvaser_usb 0"; 
	g_portName = "CAN0"; 
	g_baudrate = 1000000; 
}
```
4. If you dont know about the the interface name and port name and protocolstackname then type 
```bash
./HelloEposCmd -l
```

5. Execute the executable HelloEposCmd

```bash
./HelloEposCmd
```
## If the connection does not work then debug it by 
```bash
sudo modprobe -r kvaser_usb 
sudo modprobe kvaser_usb
sudo dmesg | grep -i kvaser
```

Step 1:- Find what is using kvcommon (and stop it)
```bash
lsmod | egrep -i 'leaf|kvcommon|kvaser_usb'
```
Step 2:- Now check if any userspace process has linuxcan device nodes open:
```bash
ls -l /dev/kv* /dev/kvaser* 2>/dev/null || true
sudo fuser -v /dev/kv* /dev/kvaser* 2>/dev/null || true

```
Step 3:- Also kill kvflash if it’s running:

```bash
sudo pkill -f kvflash || true
```
Step 4:- Unload linuxcan stack in the correct order
```bash
sudo modprobe -r leaf
sudo modprobe -r kvcommon
lsmod | egrep -i 'leaf|kvcommon' || echo "OK: linuxcan unloaded"
```
Step 5:- Rebind the USB device and load SocketCAN driver
```bash
lsusb | grep -i kvaser
DEV=3-5
echo $DEV | sudo tee /sys/bus/usb/drivers/usb/unbind
echo $DEV | sudo tee /sys/bus/usb/drivers/usb/bind

```
Step 6:- Reload SocketCAN Kvaser driver and check canX appears:
```bash
sudo modprobe -r kvaser_usb 2>/dev/null || true
sudo modprobe can can_raw can_dev
sudo modprobe kvaser_usb

dmesg -T | tail -200 | egrep -i 'kvaser|usbcan|can[0-9]'
ip -details link show type can
```
Step 7:-  Bring can0 up (1 Mbps)
```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
ip -details link show can0
```

Step 8:- Make it not break after reboot
```bash
echo -e "blacklist leaf\nblacklist kvcommon\n" | sudo tee /etc/modprobe.d/blacklist-kvaser-linuxcan.conf
sudo update-initramfs -u
```
# To permanently keep the CAN0 up do these tow steps only

```bash
sudo tee /etc/systemd/system/can0.service > /dev/null <<'EOF'
[Unit]
Description=Bring up SocketCAN can0 (1Mbps)
After=systemd-modules-load.service
Wants=systemd-modules-load.service

[Service]
Type=oneshot

# If linuxcan/CANlib modules are present, they can block SocketCAN netdev creation
ExecStartPre=/bin/sh -c '/sbin/modprobe -r kvvirtualcan leaf kvcommon 2>/dev/null || true'

# Ensure SocketCAN + Kvaser modules are loaded
ExecStartPre=/sbin/modprobe can
ExecStartPre=/sbin/modprobe can_raw
ExecStartPre=/sbin/modprobe can_dev
ExecStartPre=/sbin/modprobe kvaser_usb

# Wait up to 30s for USB enumeration to create can0
ExecStartPre=/bin/sh -c 'for i in $(seq 1 300); do [ -d /sys/class/net/can0 ] && exit 0; sleep 0.1; done; exit 1'

# Must be DOWN to change type/bitrate safely
ExecStart=/bin/sh -c '/sbin/ip link set can0 down 2>/dev/null || true'
ExecStart=/sbin/ip link set can0 type can bitrate 1000000 restart-ms 100
ExecStart=/sbin/ip link set can0 up

ExecStop=/sbin/ip link set can0 down
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF
```
Step 2:-
```bash
sudo systemctl daemon-reload
sudo systemctl restart can0.service
sudo systemctl status can0.service --no-pager
ip -details link show can0
```