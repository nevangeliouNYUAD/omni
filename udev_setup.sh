#!/bin/sh

# Ensure the script runs with sudo
if [ "$(id -u)" -ne 0 ]; then
    echo "This script must be run as root. Please use sudo."
    exit 1
fi

# Change to the desired directory
cd /etc/udev/rules.d || { echo "Failed to change directory"; exit 1; }

# Make the file for Dynamixel U2D2
if [ -f "99-dynamixel-workbench-cdc.rules" ] ; then
    rm "99-dynamixel-workbench-cdc.rules"
fi
echo "SUBSYSTEMS==\"usb\", ACTION==\"add\", ATTRS{idVendor}==\"0403\", ATTRS{idProduct}==\"6014\", ATTRS{serial}==\"FT9HD99P\", ENV{ID_MM_DEVICE_IGNORE}=\"1\", MODE=\"0666\", GROUP=\"dialout\", SYMLINK+=\"dynamixel\"
" > 99-dynamixel-workbench-cdc.rules

echo "KERNEL==\"ttyUSB*\", DRIVERS==\"ftdi_sio\", MODE=\"0666\", ATTR{device/latency_timer}=\"1\"" >> 99-dynamixel-workbench-cdc.rules

# Make the file for Flight Controller
if [ -f "98-fcu.rules" ] ; then
    rm "98-fcu.rules"
fi
echo "SUBSYSTEMS==\"usb\", ACTION==\"add\", ATTRS{idVendor}==\"0403\", ATTRS{idProduct}==\"6001\", ATTRS{serial}==\"AD0K7L9T\", ENV{ID_MM_DEVICE_IGNORE}=\"1\", MODE=\"0666\", GROUP=\"dialout\", SYMLINK+=\"fcu\"
" > 98-fcu.rules

#Restart udevadm daemon
udevadm control --reload-rules
udevadm trigger

echo "REBOOT YOUR COMPUTER FOR CHANGES TO TAKE EFFECT."
