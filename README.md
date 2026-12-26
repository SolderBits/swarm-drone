# swarm-drone
A small swarm of cheap quadcopters that fly inside a motion-capture rig built from USB cameras. It's based on Joshua Bird's Low-Cost-Mocap, and I've changed a lot of it with max imagination esp-fly drone.

It all started when I watched a video on a drone light show. I was honestly amazed by how so many drones could fly together and make those cool patterns. I don't know much about drones at all, so naturally I researched a little. I started looking into how to make a few drones and make a lighting show like that, but found out it's not as simple as it looks and took up this challenge.

First I started with the normal generic drone people build in videos with generic motors, but after a quick BOM I found out it costs way too much. After some searching I found this ESP mini drone which I wanted to build, but I didn't know how to do the lighting show, so I went online looking for cheaper alternatives and found a cool repo by Joshua Bird (Low-Cost-Mocap) where he uses PS3 cameras to get the position of an ESP drone. That is cheap and could achieve my aim, so I started building this project.

## How it works

Two cameras watch three infrared LEDs on each drone. The Python backend in Mocap/computer_code/api/ finds the LED spots, works out where each drone is and which way it faces, and smooths the result with a Kalman filter. A ground ESP32 runs the position and velocity PIDs and sends stick commands to each drone over ESP-NOW. Each drone runs ESP-FC, so the flight controller handles the motors.

## 3D Model
![3D Model](Photos/3D_Model.png)


## Schematics
![Schematic](Photos/Schematics.png)

## PCB
![PCB](Photos/Front.png)
### Assembled
![Assembled](Photos/Back.png)
## BOM

| Item | Quantity | Price (INR) | Price (USD) | Link |
|---|---|---|---|---|
| Seeed XIAO ESP32-S3 (with antenna) | 2 | ₹1911.60 | $20.60 | [Link](https://evelta.com/xiao-esp32-s3-2-4ghz-wifi-ble-5-0-dev-board-8mb-psram-8mb-flash-dual-core/) |
| ESP32-C3 SuperMini | 1 | ₹248.00 | $2.67 | [Link](https://quartzcomponents.com/collections/esp-boards/products/esp32-c3-super-mini-development-board-with-soldered-headers-hw-466ab) |
| GY-521 MPU6050 IMU | 2 | ₹254.00 | $2.74 | [Link](https://quartzcomponents.com/products/mpu6050-gyroscope-accelerometer-sensor) |
| 720 Coreless Motors (with propellers) | 8 | ₹358.00 | $3.86 | [Link](https://makerbazar.in/products/magnetic-micro-coreless-motor-for-drones-quadcopters-rc-1) |
| 1S LiPo 400mAh 30C | 4 | ₹948.00 | $10.22 | [Link](https://quartzcomponents.com/products/3-7v-30c-400mah-lithium-polymer-lipo-battery-yy702030) |
| AO3400 MOSFET (SOT-23) | 10 | ₹60.00 | $0.65 | [Link](https://quartzcomponents.com/products/ao3400-mosfet-30v-5-8a-a09t-sot-23-c-n-channel-smd-package) |
| 1N5819 Schottky Diode | 10 | ₹30.00 | $0.32 | [Link](https://quartzcomponents.com/products/1n5819-shottky-barrier-diode) |
| 100Ω Resistor | 10 | ₹7.00 | $0.08 | [Link](https://quartzcomponents.com/products/100-ohm-1-4-watt-resistor) |
| 10kΩ Resistor | 10 | ₹7.00 | $0.08 | [Link](https://quartzcomponents.com/products/10k-ohm-1-4-watt-resistor) |
| 100kΩ Resistor | 10 | ₹6.00 | $0.06 | [Link](https://quartzcomponents.com/products/100k-ohm-1-4-watt-resistor) |
| 100nF Ceramic Capacitor | 25 | ₹50.00 | $0.54 | [Link](https://quartzcomponents.com/products/10000-pf-0-1uf-ceramic-capacitor) |
| 68Ω Resistor | 10 | ₹7.00 | $0.08 | [Link](https://quartzcomponents.com/products/68-ohm-1-4-watt-resistor-with-5-tolerance-pack-of-10) |
| 3.3kΩ Resistor | 10 | ₹7.00 | $0.08 | [Link](https://quartzcomponents.com/products/3-3k-ohm-1-4-watt-resistor) |
| 100µF Capacitor | 2 | ₹6.00 | $0.06 | [Link](https://quartzcomponents.com/products/100uf-25v-radial-electrolytic-capacitor) |
| MX2.0 Battery Connector Pair | 2 | ₹78.00 | $0.84 | [Link](https://makerbazar.in/products/mx-pair-connector-with-wire-2-0mm-battery-charging-cable) |
| 3mm 850nm IR LED | 10 | ₹36.00 | $0.39 | [Link](https://robomart.com/product/ir-led-black-3mm-dip-pack-of-5/) |
| 220Ω Resistor | 10 | ₹8.00 | $0.09 | [Link](https://quartzcomponents.com/collections/resistors/products/220-ohm-1-4-watt-resistor-with-1-tolerance-pack-of-10) |
| Male Header Pins (40-pin strip) | 2 | ₹14.00 | $0.15 | [Link](https://quartzcomponents.com/products/40-pin-break-away-headers-straight-male-headers) |
| TP4056 USB-C Charger Module | 1 | ₹15.00 | $0.16 | [Link](https://quartzcomponents.com/products/tp4056-battery-charging-protection-module-type-c) |
| M2 × 6mm Bolts and Nuts | 12 | ₹199.00 | $2.14 | [Link](https://robu.in/product/easymech-m2-x-6mm-socket-head-cap-allen-bolt-nut/) |
| Solder Wire (45g) | 1 | ₹139.00 | $1.50 | [Link](https://robocraze.com/products/solder-wire-45gm) |
| 30AWG Silicone Wire Red (1m) | 1 | ₹15.00 | $0.16 | [Link](https://quartzcomponents.com/products/30awg-silicone-wire-red-1-meter-high-quality-ultra-flexible-wires) |
| 30AWG Silicone Wire Black (1m) | 1 | ₹16.00 | $0.17 | [Link](https://quartzcomponents.com/products/30awg-silicone-wire-black-1-meter-high-quality-ultra-flexible-wires) |
| PCB Manufacturing | 5 | ₹900.00 | $9.70 | [Link](https://robu.in/product/online-pcb-manufacturing-service/) |
| Waveshare OV9281 Global Shutter USB Camera | 2 | ₹6498.00 | $70.03 | [Link](https://robu.in/product/waveshare-ov9281-1mp-mono-usb-camera-a-supports-120fps-high-frame-rate-recording/) |
| Floppy Disks (for experimental IR filters) | 10 | ₹1000.00 | $10.78 | [Link](https://www.olx.in/item/computer-accessories-c1515-floppy-disks-used-and-sealed-packets-in-nagampadam-kottayam-iid-1601810280) |
| Portronics MPort View Two USB-C Hub | 1 | ₹999.00 | $10.77 | [Link](https://www.amazon.in/dp/B0DTTDJPPL) |
| 3D-Printed Parts (both drones) | 1 | ₹300.00 | $3.23 | |
| Markup Fee | 1 | ₹278.37 | $3.00 | |
| **TOTAL** | | **₹14394.97** | **$155.13** | |
