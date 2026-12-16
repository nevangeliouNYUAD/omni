#!/bin/bash

# switch_wifi.sh
# Switch between Netplan WiFi configs

NETPLAN_DIR="/etc/netplan"

KINESIS_YAML="01-wifi_Kinesis.yaml"
KINESIS_BAK="01-wifi_Kinesis.bak"

HERMES_YAML="00-wifi_Hermes.yaml"
HERMES_BAK="00-wifi_Hermes.bak"

usage() {
    echo "Usage:"
    echo "  sudo ./switch_wifi.sh kinesis"
    echo "  sudo ./switch_wifi.sh hermes"
    exit 1
}

if [ "$EUID" -ne 0 ]; then
    echo "Please run as root:"
    echo "  sudo $0 [kinesis|hermes]"
    exit 1
fi

if [ $# -ne 1 ]; then
    usage
fi

choice=$(echo "$1" | tr '[:upper:]' '[:lower:]')

enable_kinesis() {
    echo "Switching to Kinesis..."

    # Enable Kinesis
    if [ -f "$NETPLAN_DIR/$KINESIS_BAK" ]; then
        mv "$NETPLAN_DIR/$KINESIS_BAK" \
           "$NETPLAN_DIR/$KINESIS_YAML"
    fi

    # Disable Hermes
    if [ -f "$NETPLAN_DIR/$HERMES_YAML" ]; then
        mv "$NETPLAN_DIR/$HERMES_YAML" \
           "$NETPLAN_DIR/$HERMES_BAK"
    fi
}

enable_hermes() {
    echo "Switching to Hermes..."

    # Enable Hermes
    if [ -f "$NETPLAN_DIR/$HERMES_BAK" ]; then
        mv "$NETPLAN_DIR/$HERMES_BAK" \
           "$NETPLAN_DIR/$HERMES_YAML"
    fi

    # Disable Kinesis
    if [ -f "$NETPLAN_DIR/$KINESIS_YAML" ]; then
        mv "$NETPLAN_DIR/$KINESIS_YAML" \
           "$NETPLAN_DIR/$KINESIS_BAK"
    fi
}

case "$choice" in
    kinesis)
        enable_kinesis
        ;;
    hermes)
        enable_hermes
        ;;
    *)
        usage
        ;;
esac

echo "Applying Netplan configuration..."

netplan generate
if [ $? -ne 0 ]; then
    echo "Netplan generation failed."
    exit 1
fi

netplan apply

echo "Done."