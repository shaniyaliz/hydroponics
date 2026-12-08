## Flashing Firmware
### Software Requirement: Full instruction https://docs.espressif.com/projects/vscode-esp-idf-extension/en/latest/installation.html
1. ESP-IDF Installation Manager: https://dl.espressif.com/dl/eim/index.html
2. Install ESP-IDF Extension in VS Code.

### Flashing Instructions
1. Connect to COM port on esp dev board.
2. Find port number from device manager. 
    Name of the device should be something like USB-Enhanced-SERIAL CH343 (COM#)
3. Setup menuconfig (see below)
4. Build project inside VS Code (ESP-IDF extension)
5. Open eim software (ESP-IDF Installation Manager)
6. eim: open terminal
7. eim: (in terminal) navigate to project directory (needs to be inside AutomaticHydroponicSystem)
8. eim: (in terminal) idf.py -p COM# flash
9. eim: (in terminal) idf.py -p COM# monitor

### menuconfig 
1. Wi-Fi connection: 

![Hydroponic System](images/wifi_config.png)

### Wi-Fi packet sending
