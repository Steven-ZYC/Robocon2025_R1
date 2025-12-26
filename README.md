# Robocon2025_R1

This repository contains the Robocon 2025 R1 robot software.

## Raspberry Pi (Ubuntu 24 + ROS 2 Jazzy) Docker Deployment (Supplement)

These steps supplement the existing documentation and describe how to build an
`aarch64` image on a PC and run it on Raspberry Pi.

### 1. Prepare the environment (Raspberry Pi)

```bash
sudo apt-get update
sudo apt-get install -y docker.io docker-compose-plugin
sudo usermod -aG docker $USER
newgrp docker
```

> If you need GPIO/serial access, ensure the hardware devices are connected
> (for example `/dev/ttyACM0`).

### 2. Build an aarch64 image on the PC

From the repo root on your PC:

```bash
docker buildx create --use

docker buildx build \
  --platform linux/arm64 \
  -t robocon2025:jazzy \
  --load .
```

> You can also push the image to a private registry and run `docker pull` on
> the Raspberry Pi.

### 3. Load the image on Raspberry Pi

If you are not using a registry, export the image:

```bash
docker save robocon2025:jazzy | gzip > robocon2025-jazzy.tar.gz
```

Copy the archive to the Raspberry Pi and load it:

```bash
gzip -dc robocon2025-jazzy.tar.gz | docker load
```

### 4. Run on Raspberry Pi

From the repo root:

```bash
docker compose up --build
```

To run a one-off container:

```bash
docker compose run --rm robocon
```

### 5. Launch entrypoint and common args

Default launch command:

```bash
ros2 launch navigation robocon_bringup.launch.py
```

To enable `rqt`:

```bash
ros2 launch navigation robocon_bringup.launch.py use_rqt:=true
```

## Backup Checklist (Required Before New Features)

- Back up the ROS 2 workspace from the `main` branch before starting any new
  feature work.
- Save all motor configuration files before proceeding with changes.

## Serial Port Permissions (Required)

To ensure general users can access serial port devices (such as
`/dev/ttyUSB0`, `/dev/ttyACM0`), permanently modify the udev permissions:

### 1. Create the Udev Rule File

```bash
sudo vim /etc/udev/rules.d/99-tty.rules
```

Add the following line:

```bash
SUBSYSTEM=="tty", GROUP="dialout", MODE="0666"
```

### 2. Reload Udev Rules

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 3. Reconnect the Device

Unplug and replug your serial device (e.g. USB-to-serial adapter), then verify
permissions:

```bash
ls -l /dev/ttyACM0  # or /dev/ttyUSB0
```

Expected output:

```
crw-rw-rw- 1 root dialout 166, 0 Jan 1 12:00 /dev/ttyACM0
```

> `rw-rw-rw-` means all users have read/write access.
