# slamtec-lidar-rt-closest-point

Real-time closest point and average point detection for SLAMTEC LIDAR sensors.

## What it Does

- **Closest Point Detection** or **Weighted Average Calculation**: either gives back closest point or a weighted average of all points within range
- **Real-time OSC Output**: Sends data via OSC, e.g. for robotics or audio applications
- **Angle and Distance Range Filtering**
- **ASCII Visualization in the Terminal**

## Data Processing

1. Only processes measurements with **quality > 0**
2. Sums all valid points within **each degree** (e.g., 13.0°-13.99°) 
3. Maintains a **sliding window** of the last 4 measurements per angle
4. **For Closest Point**: Identifies minimum distance point within angle range
5. **For Weighted Average**: Calculates average position of all valid measurements
6. Provides both polar and Cartesian coordinates

## OSC Output

The application sends two OSC messages per scan cycle:

- **`/lidar/cl`**: Closest point data (angle, distance, x, y)
- **`/lidar/av`**: Average point data (angle, distance, x, y)

Default OSC settings: `127.0.0.1:7000` (localhost)

## Installation & Setup

1. **Download LIDAR SDK**: Go to https://github.com/Slamtec/rplidar_sdk
2. **Follow Quick Start**: Complete the setup steps until executables are built in `output/Darwin/Release`
3. **Test Original**: Run `ultra_simple` to verify everything works
4. **Replace main.cpp**: Copy this enhanced `main.cpp` to `app/ultra_simple/`. This is the easiest way of getting this compiled and run...
5. **Rebuild**: Run `make` again
6. **Run**: Execute the compiled `ultra_simple`

## Usage

### Basic Command Structure

```bash
./ultra_simple --channel --serial SERIALPORT BAUDRATE [OPTIONS]
```

### Required Arguments
- `SERIALPORT`: Device path (find all ports with `ls -la /dev/cu.* /dev/tty.*` on Mac.).
- `BAUDRATE`: Must be `256000` for most SLAMTEC LIDARs

So together for example: `/dev/tty.usbserial-0001 256000`

### Optional Arguments

- `-md VALUE`: Maximum distance in cm (default: unlimited)
- `-ip ADDRESS`: OSC target IP address (default: 127.0.0.1)
- `-ar START END`: Angle range in degrees (default: 0 360 for full circle)

### Example Commands

**Basic scanning with distance limit:**

```bash
./ultra_simple --channel --serial /dev/tty.usbserial-0001 256000 -md 330
```

**Sector scanning (190° to 350°) with custom OSC target:**

```bash
./ultra_simple --channel --serial /dev/tty.usbserial-0001 256000 -md 330 -ar 190 350 -ip 192.168.1.141
```

**Local testing (localhost OSC):**
```bash
./ultra_simple --channel --serial /dev/tty.usbserial-0001 256000 -md 330 -ar 190 350
```

Tip: Install [Protokol](https://hexler.net/protokol) to monitor OSC locally

## Output Format

The application provides clean, tabular output showing:
- **Device Information**: Serial number, firmware, hardware revision
- **Configuration**: Distance limits, angle ranges, OSC settings  
- **Real-time Data**: Side-by-side closest point and average point data
- **ASCII Visualization**: Circles showing both points, with dots (.) indicating excluded angles

## Technical Details

- **Scan Rate**: ~10Hz (LIDAR dependent)
- **Moving Average Window**: 4 measurements (~400ms)
- **OSC Protocol**: UDP messages on port 7000
- **Coordinate System**: LIDAR at origin (0,0), standard polar coordinates
- **Quality Threshold**: Only measurements with quality = 47 are processed