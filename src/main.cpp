// ORIGINATES from the SLAMTEC LIDAR SDK example "ultra_simple":
/*
 *  SLAMTEC LIDAR
 *  Ultra Simple Data Grabber Demo App
 *
 *  Copyright (c) 2009 - 2014 RoboPeak Team
 *  http://www.robopeak.com
 *  Copyright (c) 2014 - 2020 Shanghai Slamtec Co., Ltd.
 *  http://www.slamtec.com
 *
 */
/*
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */

/* MODIFIED by Jakob Kilian to add features (read README.md for details):
 * - Finds closest point to LIDAR sensor
 * - Calculates weighted average of all valid measurements
 * - Sends data via OSC in real time
 * - ASCII visualization with angle range filtering
 * - Configurable distance and angle filtering
*/

// circle drawing
#include <cmath>
#include <vector>
#include <string>
#include <numeric>
#include <deque>
#include <map>

const int windowSize = 4;
std::map<int, std::deque<float>> buffers;

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <signal.h>

// ... Ihre anderen Includes ...

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

// OSCPP Includes
#define OSC_BUFFER_SIZE 1024
#include <oscpp/client.hpp>
#include <iostream>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

#ifndef _countof
#define _countof(_Array) (int)(sizeof(_Array) / sizeof(_Array[0]))
#endif

#ifdef _WIN32
#include <Windows.h>
#define delay(x) ::Sleep(x)
#else
#include <unistd.h>

using namespace std;

void drawCircleWithPoint(int radius, int padding, int distance1, int angle1, int distance2, int angle2, bool useAngleRange = false, int angleRangeStart = 0, int angleRangeEnd = 360)
{
    double angle_rad1 = angle1 * M_PI / 180.0; // Convert angle to radians
    int x_temp1 = round(distance1 * cos(angle_rad1));
    int y_temp1 = round(distance1 * sin(angle_rad1) * 0.5); // Scale y-coordinates
    // Apply 360° rotation (back to original orientation): new_x = old_x, new_y = old_y
    int x_point1 = x_temp1;
    int y_point1 = y_temp1;

    double angle_rad2 = angle2 * M_PI / 180.0; // Convert angle to radians
    int x_temp2 = round(distance2 * cos(angle_rad2));
    int y_temp2 = round(distance2 * sin(angle_rad2) * 0.5); // Scale y-coordinates
    // Apply 360° rotation (back to original orientation): new_x = old_x, new_y = old_y
    int x_point2 = x_temp2;
    int y_point2 = y_temp2;

    // Helper function to check if angle is within the specified range
    auto isAngleInRange = [&](int angle) -> bool {
        if (!useAngleRange) {
            return true; // Use all angles if no range specified
        }
        
        // Handle wrap-around cases (e.g., 350-10 degrees)
        if (angleRangeStart <= angleRangeEnd) {
            return (angle >= angleRangeStart && angle <= angleRangeEnd);
        } else {
            return (angle >= angleRangeStart || angle <= angleRangeEnd);
        }
    };

    cout << "\n         CLOSEST POINT                      AVERAGE POINT\n";

    for (int y = -radius * 0.6; y <= radius * 0.6; y++)
    {
        for (int x = -radius; x <= radius + padding; x++)
        {
            int x2 = x - padding;
            double distanceFromCenter = sqrt(x * x + (y * y * 4));    // Adjust for aspect ratio
            double distanceFromCenter2 = sqrt(x2 * x2 + (y * y * 4)); // Adjust for aspect ratio

            // Calculate angle for this pixel position (for left circle)
            int pixelAngle = round(atan2(y, x) * 180.0 / M_PI);
            if (pixelAngle < 0) pixelAngle += 360; // Convert to 0-359 range
            
            // Calculate angle for this pixel position (for right circle)
            int pixelAngle2 = round(atan2(y, x2) * 180.0 / M_PI);
            if (pixelAngle2 < 0) pixelAngle2 += 360; // Convert to 0-359 range

            if (abs(distanceFromCenter - radius) < 0.3)
            {
                if (useAngleRange && !isAngleInRange(pixelAngle)) {
                    cout << '.'; // Excluded area on circle edge
                } else {
                    cout << '*'; // Edge of the circle
                }
            }
            else if (abs(distanceFromCenter2 - radius) < 0.3)
            {
                if (useAngleRange && !isAngleInRange(pixelAngle2)) {
                    cout << '.'; // Excluded area on circle edge
                } else {
                    cout << '*'; // Edge of the circle
                }
            }
            else if (x == x_point1 && y == y_point1)
            {
                cout << 'O'; // point 1
            }
            else if (x2 == x_point2 && y == y_point2)
            {
                cout << 'O'; // point 2
            }
            else
            {
                cout << ' '; // Inside or outside the circle
            }
        }
        cout << endl;
    }
}

static inline void delay(sl_word_size_t ms)
{
    while (ms >= 1000)
    {
        usleep(1000 * 1000);
        ms -= 1000;
    };
    if (ms != 0)
        usleep(ms * 1000);
}
#endif

using namespace sl;

void print_usage(int argc, const char *argv[])
{
    printf("Usage:\n"
           " For serial channel\n %s --channel --serial <com port> [baudrate] [--md/--maxdist <max distance>] [--ip/--ipaddr <ip address>] [--ar/--anglerange <start_angle> <end_angle>]\n"
           " The baudrate used by different models is as follows:\n"
           "  A1(115200),A2M7(256000),A2M8(115200),A2M12(256000),"
           "A3(256000),S1(256000),S2(1000000),S3(1000000)\n"
           " For udp channel\n %s --channel --udp <ipaddr> [port NO.]\n"
           " The T1 default ipaddr is 192.168.11.2,and the port NO.is 8089. Please refer to the datasheet for details.\n"
           " --ar/--anglerange: Specify angle range to scan (default: 0 360 for full circle)\n"
           "                   Example: --ar 190 350 for 190-350 degree range\n",
           argv[0], argv[0]);
}

bool checkSLAMTECLIDARHealth(ILidarDriver *drv)
{
    sl_result op_result;
    sl_lidar_response_device_health_t healthinfo;

    op_result = drv->getHealth(healthinfo);
    if (SL_IS_OK(op_result))
    { // the macro IS_OK is the preperred way to judge whether the operation is succeed.
        printf("SLAMTEC Lidar health status : %d\n", healthinfo.status);
        if (healthinfo.status == SL_LIDAR_STATUS_ERROR)
        {
            fprintf(stderr, "Error, slamtec lidar internal error detected. Please reboot the device to retry.\n");
            // enable the following code if you want slamtec lidar to be reboot by software
            // drv->reset();
            return false;
        }
        else
        {
            return true;
        }
    }
    else
    {
        fprintf(stderr, "Error, cannot retrieve the lidar health code: %x\n", op_result);
        return false;
    }
}

bool ctrl_c_pressed;
void ctrlc(int)
{
    ctrl_c_pressed = true;
}

int main(int argc, const char *argv[])
{
    const char *opt_is_channel = NULL;
    const char *opt_channel = NULL;
    const char *opt_channel_param_first = NULL;
    float maxDist = 100000; // default: no limit
    sl_u32 opt_channel_param_second = 0;
    sl_u32 baudrateArray[2] = {115200, 256000};
    sl_result op_result;
    int opt_channel_type = CHANNEL_TYPE_SERIALPORT;

    // Default: Use full 360-degree range (no angles ignored)
    int angleRangeStart = 0;
    int angleRangeEnd = 360;
    bool useAngleRange = false;

    // Declare variables to store the sum of x and y coordinates and the count of valid measurements
    float totalX = 0.0f, totalY = 0.0f;
    float validMeasurementsCount = 0;

    bool useArgcBaudrate = false;

    IChannel *_channel;

    // OSC Setup
    int osc_socket = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(7000);
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    // find min distance
    float minDistance = 0.0f;
    float minDistanceAngle = 0.0f;

    // Helper function to check if angle is within the specified range
    auto isAngleInRange = [&](int angle) -> bool {
        if (!useAngleRange) {
            return true; // Use all angles if no range specified
        }
        
        // Handle wrap-around cases (e.g., 350-10 degrees)
        if (angleRangeStart <= angleRangeEnd) {
            return (angle >= angleRangeStart && angle <= angleRangeEnd);
        } else {
            return (angle >= angleRangeStart || angle <= angleRangeEnd);
        }
    };

    printf("=====================================================================================================\n");
    printf("ENHANCED LIDAR DATA PROCESSOR - Real-time closest point and average point detection\n");
    printf("SDK Version: %s\n", SL_LIDAR_SDK_VERSION);
    printf("OSC Output: %s:%d\n", "127.0.0.1", 7000);
    printf("=====================================================================================================\n");

    if (argc > 1)
    {
        opt_is_channel = argv[1];
    }

    else
    {
        print_usage(argc, argv);
        return -1;
    }

    if (strcmp(opt_is_channel, "--channel") == 0)
    {
        opt_channel = argv[2];
        if (strcmp(opt_channel, "-s") == 0 || strcmp(opt_channel, "--serial") == 0)
        {
            // read serial port from the command line...
            opt_channel_param_first = argv[3]; // or set to a fixed value: e.g. "com3"
            // read baud rate from the command line if specified...
            if (argc > 4)
                opt_channel_param_second = strtoul(argv[4], NULL, 10);
            useArgcBaudrate = true;
        }
        else if (strcmp(opt_channel, "-u") == 0 || strcmp(opt_channel, "--udp") == 0)
        {
            // read ip addr from the command line...
            opt_channel_param_first = argv[3]; // or set to a fixed value: e.g. "192.168.11.2"
            if (argc > 4)
                opt_channel_param_second = strtoul(argv[4], NULL, 10); // e.g. "8089"
            opt_channel_type = CHANNEL_TYPE_UDP;
        }
        else
        {
            print_usage(argc, argv);
            return -1;
        }
    }
    // if there is a fifth argument, check if it is the max distance and save it to maxDist
    if (argc > 5)
    {

        if (strcmp(argv[5], "-md") == 0 || strcmp(argv[5], "--maxdist") == 0)
        {
            // read max distance from the command line...
            maxDist = strtoul(argv[6], NULL, 10);
        }
        else if (strcmp(argv[5], "-ar") == 0 || strcmp(argv[5], "--anglerange") == 0)
        {
            // read angle range from the command line...
            if (argc > 7) {
                angleRangeStart = strtoul(argv[6], NULL, 10);
                angleRangeEnd = strtoul(argv[7], NULL, 10);
                useAngleRange = true;
            }
        }
    }

    // if there is a seventh argument, check if it is ip address and save it to receiverIP
    if (argc > 7)
    {
        if (strcmp(argv[7], "-ip") == 0 || strcmp(argv[7], "--ipaddress") == 0)
        {
            // read ip address from the command line...
            addr.sin_addr.s_addr = inet_addr(argv[8]);
        }
        else if (strcmp(argv[7], "-md") == 0 || strcmp(argv[7], "--maxdist") == 0)
        {
            // read max distance from the command line...
            maxDist = strtoul(argv[8], NULL, 10);
        }
        else if (strcmp(argv[7], "-ar") == 0 || strcmp(argv[7], "--anglerange") == 0)
        {
            // read angle range from the command line...
            if (argc > 9) {
                angleRangeStart = strtoul(argv[8], NULL, 10);
                angleRangeEnd = strtoul(argv[9], NULL, 10);
                useAngleRange = true;
            }
        }
    }

    // if there is a ninth argument, check for additional parameters
    if (argc > 9)
    {
        if (strcmp(argv[9], "-ip") == 0 || strcmp(argv[9], "--ipaddress") == 0)
        {
            // read ip address from the command line...
            addr.sin_addr.s_addr = inet_addr(argv[10]);
        }
        else if (strcmp(argv[9], "-md") == 0 || strcmp(argv[9], "--maxdist") == 0)
        {
            // read max distance from the command line...
            maxDist = strtoul(argv[10], NULL, 10);
        }
    }

    // if there is an eleventh argument, check for IP address
    if (argc > 11)
    {
        if (strcmp(argv[11], "-ip") == 0 || strcmp(argv[11], "--ipaddress") == 0)
        {
            // read ip address from the command line...
            addr.sin_addr.s_addr = inet_addr(argv[12]);
        }
    }

    else
    {
        // Default 360-degree scanning - this is fine, no error needed
    }

    if (opt_channel_type == CHANNEL_TYPE_SERIALPORT)
    {
        if (!opt_channel_param_first)
        {
#ifdef _WIN32
            // use default com port
            opt_channel_param_first = "\\\\.\\com3";
#elif __APPLE__
            opt_channel_param_first = "/dev/tty.SLAB_USBtoUART";
#else
            opt_channel_param_first = "/dev/ttyUSB0";
#endif
        }
    }

    // create the driver instance
    ILidarDriver *drv = *createLidarDriver();

    if (!drv)
    {
        fprintf(stderr, "insufficent memory, exit\n");
        exit(-2);
    }

    sl_lidar_response_device_info_t devinfo;
    bool connectSuccess = false;

    if (opt_channel_type == CHANNEL_TYPE_SERIALPORT)
    {
        if (useArgcBaudrate)
        {
            _channel = (*createSerialPortChannel(opt_channel_param_first, opt_channel_param_second));
            if (SL_IS_OK((drv)->connect(_channel)))
            {
                op_result = drv->getDeviceInfo(devinfo);

                if (SL_IS_OK(op_result))
                {
                    connectSuccess = true;
                }
                else
                {
                    delete drv;
                    drv = NULL;
                }
            }
        }
        else
        {
            size_t baudRateArraySize = (sizeof(baudrateArray)) / (sizeof(baudrateArray[0]));
            for (size_t i = 0; i < baudRateArraySize; ++i)
            {
                _channel = (*createSerialPortChannel(opt_channel_param_first, baudrateArray[i]));
                if (SL_IS_OK((drv)->connect(_channel)))
                {
                    op_result = drv->getDeviceInfo(devinfo);

                    if (SL_IS_OK(op_result))
                    {
                        connectSuccess = true;
                        break;
                    }
                    else
                    {
                        delete drv;
                        drv = NULL;
                    }
                }
            }
        }
    }
    else if (opt_channel_type == CHANNEL_TYPE_UDP)
    {
        _channel = *createUdpChannel(opt_channel_param_first, opt_channel_param_second);
        if (SL_IS_OK((drv)->connect(_channel)))
        {
            op_result = drv->getDeviceInfo(devinfo);

            if (SL_IS_OK(op_result))
            {
                connectSuccess = true;
            }
            else
            {
                delete drv;
                drv = NULL;
            }
        }
    }

    if (!connectSuccess)
    {
        (opt_channel_type == CHANNEL_TYPE_SERIALPORT) ? (fprintf(stderr, "Error, cannot bind to the specified serial port %s.\n", opt_channel_param_first)) : (fprintf(stderr, "Error, cannot connect to the specified ip addr %s.\n", opt_channel_param_first));

        goto on_finished;
    }

    // print out the device information in a clean format
    printf("-----------------------------------------------------------------------------------------------------\n");
    printf("LIDAR DEVICE INFO\n");
    printf("-----------------------------------------------------------------------------------------------------\n");
    printf("Serial Number: ");
    for (int pos = 0; pos < 16; ++pos)
    {
        printf("%02X", devinfo.serialnum[pos]);
    }
    printf("\nFirmware: %d.%02d\t\t\tHardware Rev: %d\n",
           devinfo.firmware_version >> 8, devinfo.firmware_version & 0xFF, (int)devinfo.hardware_version);

    // check health...
    if (!checkSLAMTECLIDARHealth(drv))
    {
        goto on_finished;
    }

    signal(SIGINT, ctrlc);

    printf("-----------------------------------------------------------------------------------------------------\n");
    printf("CONFIGURATION\n");
    printf("-----------------------------------------------------------------------------------------------------\n");
    if (maxDist < 100000.0f)
    {
        printf("Max Distance: %.0f cm\t\t", maxDist);
    }
    else 
    {
        printf("Max Distance: No limit\t\t");
    }

    if (useAngleRange)
    {
        printf("Angle Range: %d° to %d°\n", angleRangeStart, angleRangeEnd);
    }
    else
    {
        printf("Angle Range: Full 360°\n");
    }
    printf("=====================================================================================================\n");

    if (opt_channel_type == CHANNEL_TYPE_SERIALPORT)
        drv->setMotorSpeed();
    // start scan...
    drv->startScan(0, 1);

    // Start der while(1) Schleife
    while (1)
    {
        int count = 0;
        int weightedMeasurementsCount = 0;

        // set back minimum distance
        minDistance = 100000.0f;
        minDistanceAngle = 0.0f;
        sl_lidar_response_measurement_node_hq_t currentNodes[8129];
        size_t currentCount = _countof(currentNodes);

        op_result = drv->grabScanDataHq(currentNodes, currentCount);
        totalX = 0;
        totalY = 0;
        validMeasurementsCount = 0;

        if (SL_IS_OK(op_result))
        {
            drv->ascendScanData(currentNodes, currentCount);
            for (int pos = 0; pos < (int)currentCount; ++pos)
            {
                count++;
                float angle = (currentNodes[pos].angle_z_q14 * 90.f) / 16384.f;
                // Round the degree to the nearest integer
                int degree = std::round(angle);
                float distance = 10000.0;
                
                // Only process angles that are within the specified range
                if (isAngleInRange(degree))
                {
                    distance = currentNodes[pos].dist_mm_q2 / 4.0f / 10.0f; // convert to cm
                }
                float qual = currentNodes[pos].quality >> SL_LIDAR_RESP_MEASUREMENT_QUALITY_SHIFT;
                
                // Add the current measurement to the buffer
                if (qual == 47 && distance > 0.0f && distance < maxDist)
                {
                    // Add the current measurement to the appropriate buffer
                    buffers[degree].push_back(distance);
                }

                // If the buffer is full, remove the oldest measurement
                if (buffers[degree].size() > windowSize)
                {
                    buffers[degree].pop_front();
                }
                
                // Calculate the average measurement using the measurements in the window
                float average = std::accumulate(buffers[degree].begin(), buffers[degree].end(), 0.0f) / buffers[degree].size();

                // Output only valid measurements in a clean format (optional - can be commented out for less verbose output)
                // printf("%s°%3.1f: %3.0fcm (avg:%3.0fcm) Q:%.0f\n",
                //        (currentNodes[pos].flag & SL_LIDAR_RESP_HQ_FLAG_SYNCBIT) ? "●" : " ",
                //        angle, distance, average, qual);

                // Only consider valid measurements within range
                if (qual == 47 && distance > 0.0f && distance < maxDist && isAngleInRange(degree))
                {
                    // Check for minimum distance and save angle
                    if (average < minDistance)
                    {
                        minDistance = average;
                        minDistanceAngle = angle;
                    }
                    validMeasurementsCount++;
                    
                    // Calculate x and y coordinates
                    float angleRadians = angle * M_PI / 180.0f; // Convert angle to radians
                    float x = average * cos(angleRadians);
                    float y = average * sin(angleRadians);
                    
                    // Save x and y values and increment the counter for valid measurements
                    int weight = static_cast<int>((average * 2 * 3.1415) / (int)currentCount * 10);
                    for (int i = 0; i < weight; i++)
                    {
                        totalX += x;
                        totalY += y;
                        weightedMeasurementsCount++;
                    }
                }
            }

            // If no valid measurements below maxDist were found, set minimum distance and angle to 0
            if (minDistance == 100000.0f)
            {
                minDistance = 0.0f;
                minDistanceAngle = 0.0f;
            }

            // Calculate average x and y coordinates
            float avgX = totalX / weightedMeasurementsCount;
            float avgY = totalY / weightedMeasurementsCount;

            // Calculate the angle and distance from the average x and y
            float avgAngle = atan2(avgY, avgX) * 180.0f / M_PI; // Convert radians to degrees
            float avgDistance = hypot(avgX, avgY);

            // Calculate cartesian coordinates for closest point (lidar at 0,0)
            float alpha = minDistanceAngle * M_PI / 180.0f; // Convert angle to radians
            float closestX = minDistance * cos(alpha);
            float closestY = minDistance * sin(alpha);

            // Calculate cartesian coordinates for average point (lidar at 0,0)
            float avgAlpha = avgAngle * M_PI / 180.0f; // Convert angle to radians
            float avgPointX = avgDistance * cos(avgAlpha);
            float avgPointY = avgDistance * sin(avgAlpha);

            // print out all the values in a clean, tabular format
            printf("=====================================================================================================\n");
            printf("SCAN RESULTS\n");
            printf("=====================================================================================================\n");
            printf("Total measurements: %d\t\tValid measurements: %.0f\t\tWeighted: %d\n", count, validMeasurementsCount, weightedMeasurementsCount);
            printf("-----------------------------------------------------------------------------------------------------\n");
            printf("                          \tCLOSEST POINT\t\t\tAVERAGE POINT\n");
            printf("-----------------------------------------------------------------------------------------------------\n");
            printf("Distance (cm)            \t%8.1f\t\t\t%8.1f\n", minDistance, avgDistance);
            printf("Angle (degrees)          \t%8.1f\t\t\t%8.1f\n", minDistanceAngle, avgAngle);
            printf("Cartesian X (cm)         \t%8.2f\t\t\t%8.2f\n", closestX, avgPointX);
            printf("Cartesian Y (cm)         \t%8.2f\t\t\t%8.2f\n", closestY, avgPointY);
            printf("=====================================================================================================\n");
            drawCircleWithPoint(16, 40, static_cast<int>(minDistance / maxDist * 16.0f), static_cast<int>(minDistanceAngle), static_cast<int>(avgDistance / maxDist * 16.0f), static_cast<int>(avgAngle), useAngleRange, angleRangeStart, angleRangeEnd);

            // send closest point and average point via OSC
            char osc_buffer[OSC_BUFFER_SIZE];
            OSCPP::Client::Packet packet(osc_buffer, OSC_BUFFER_SIZE);
            packet.openMessage("/lidar/cl", 4)
                .float32(minDistanceAngle)
                .float32(minDistance)
                .float32(closestX)
                .float32(closestY)
                .closeMessage();
            sendto(osc_socket, packet.data(), packet.size(), 0, (struct sockaddr *)&addr, sizeof(addr));

            // Send average point data via OSC
            OSCPP::Client::Packet packet2(osc_buffer, OSC_BUFFER_SIZE);
            packet2.openMessage("/lidar/av", 4)
                .float32(avgAngle)
                .float32(avgDistance)
                .float32(avgPointX)
                .float32(avgPointY)
                .closeMessage();
            sendto(osc_socket, packet2.data(), packet2.size(), 0, (struct sockaddr *)&addr, sizeof(addr));
        }
        if (ctrl_c_pressed)
        {
            break;
        }
    }
    drv->stop();
    delay(200);
    if (opt_channel_type == CHANNEL_TYPE_SERIALPORT)
        drv->setMotorSpeed(0);
// done!
on_finished:
    if (drv)
    {
        delete drv;
        drv = NULL;
    }
    close(osc_socket);

    return 0;
}
