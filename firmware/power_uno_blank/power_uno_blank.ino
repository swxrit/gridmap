/*
 * GRIDMAP "power Uno" - the Uno under the proto hub.
 *
 * This board only turns the ESP32 battery into 5 V: battery -> Vin -> the Uno's
 * own 5 V regulator -> the hub's 5V / GND sockets -> ESP32 VIN and HC-SR04 VCC.
 * That is all hardware; it needs no program.
 *
 * So it runs nothing. After reset every pin stays an input (high impedance),
 * so the Uno never drives a signal into anything wired on the hub.
 * Flash this to "erase" the board while keeping its USB bootloader.
 */

void setup() {
}

void loop() {
}
