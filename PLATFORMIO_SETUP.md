# ESP32 Reflow Controller - PlatformIO Setup Guide

## 🎯 Quick Start

### Prerequisites

1. **Install PlatformIO**:
   - **VSCode Extension** (Recommended):
     ```
     1. Open VSCode
     2. Go to Extensions (Ctrl+Shift+X)
     3. Search for "PlatformIO IDE"
     4. Install
     5. Reload VSCode
     ```
   
   - **Command Line**:
     ```bash
     # Linux/Mac
     python3 -c "$(curl -fsSL https://raw.githubusercontent.com/platformio/platformio/master/scripts/get-platformio.py)"
     
     # Windows (PowerShell)
     python -c "$(Invoke-WebRequest -Uri 'https://raw.githubusercontent.com/platformio/platformio/master/scripts/get-platformio.py' -UseBasicParsing).Content"
     ```

2. **Install Dependencies**:
   ```bash
   # PlatformIO will auto-download ESP-IDF and toolchain on first build
   # No manual ESP-IDF setup needed!
   ```

---

## 📁 Project Structure

```
reflow-controller/
├── platformio.ini              # PlatformIO configuration
├── sdkconfig                   # ESP-IDF settings (auto-generated)
├── partitions.csv              # Partition table (optional)
├── .gitignore                  # Git ignore rules
├── include/                    # Public headers
│   ├── reflow_config.h
│   ├── temperature.h
│   ├── display.h
│   ├── temp_display.h
│   └── ...
├── src/                        # Source files
│   ├── main.c
│   ├── temperature.c
│   ├── display.c
│   ├── temp_display.c
│   └── ...
├── lib/                        # Private libraries
├── test/                       # Unit tests
└── .vscode/                    # VSCode settings
    ├── c_cpp_properties.json   # IntelliSense config
    ├── settings.json           # Editor settings
    ├── tasks.json              # Build tasks
    ├── launch.json             # Debug config
    └── extensions.json         # Recommended extensions
```

---

## 🚀 Building & Flashing

### Using VSCode (PlatformIO Extension)

**Build**:
- Press `Ctrl+Alt+B` or click PlatformIO Build button (✓)
- Or: `Ctrl+Shift+P` → "PlatformIO: Build"

**Upload**:
- Press `Ctrl+Alt+U` or click PlatformIO Upload button (→)
- Or: `Ctrl+Shift+P` → "PlatformIO: Upload"

**Monitor**:
- Click PlatformIO Serial Monitor button
- Or: `Ctrl+Shift+P` → "PlatformIO: Monitor"

**Upload + Monitor**:
- Click Upload and Monitor button (→📟)

---

### Using Command Line

```bash
# Navigate to project directory
cd /path/to/reflow-controller

# Build project (default environment)
pio run

# Build release version
pio run -e release

# Upload to device
pio run -t upload

# Open serial monitor
pio device monitor

# Build + Upload + Monitor (all in one)
pio run -t upload && pio device monitor

# Clean build
pio run -t clean

# Full clean (including downloads)
pio run -t fullclean

# Generate IntelliSense data
pio run -t compiledb

# ESP-IDF menuconfig
pio run -t menuconfig
```

---

## ⚙️ Configuration

### Change Serial Port

Edit `platformio.ini`:
```ini
[env]
upload_port = /dev/ttyUSB0    # Linux
; upload_port = COM3          # Windows
; upload_port = /dev/cu.SLAB_USBtoUART  # macOS
```

Or specify on command line:
```bash
pio run -t upload --upload-port /dev/ttyUSB0
```

---

### Change Upload Speed

Edit `platformio.ini`:
```ini
[env]
upload_speed = 921600         # Fast (default)
; upload_speed = 460800       # Medium
; upload_speed = 115200       # Slow (more reliable)
```

---

### ESP-IDF Configuration (menuconfig)

```bash
# Open ESP-IDF configuration menu
pio run -t menuconfig

# Key settings for this project:
#  - Component config → FreeRTOS → Tick rate: 1000 Hz
#  - Component config → ESP32 → CPU frequency: 240 MHz
#  - Component config → ESP System → Watchdog timeout: 10s
#  - Serial flasher → Flash size: 4 MB
```

After menuconfig, rebuild:
```bash
pio run -t clean
pio run
```

---

## 🐛 Debugging

### Using VSCode

1. **Set breakpoint** (click left of line number)
2. **Press F5** or click Debug button
3. **PlatformIO will**:
   - Build project
   - Upload to device
   - Start GDB session
   - Stop at breakpoint

### Requirements for debugging:
- ESP-PROG or similar JTAG adapter
- Or use software debugging with `esp_log` and `printf`

---

## 🔍 IntelliSense Setup

PlatformIO automatically configures IntelliSense!

**If IntelliSense doesn't work**:

1. **Rebuild IntelliSense**:
   ```bash
   pio run -t compiledb
   ```

2. **Restart VSCode**:
   - Press `Ctrl+Shift+P`
   - Type "Reload Window"
   - Press Enter

3. **Check PlatformIO is selected**:
   - Bottom right of VSCode
   - Should show "PlatformIO"
   - If not, click and select PlatformIO

4. **Verify extension installed**:
   - PlatformIO IDE extension must be installed
   - C/C++ extension must be installed

---

## 📦 Adding Libraries

### Method 1: platformio.ini (Recommended)

Edit `platformio.ini`:
```ini
[env]
lib_deps = 
    olikraus/U8g2@^2.35.9
    ; adafruit/Adafruit GFX Library@^1.11.0
    ; bblanchon/ArduinoJson@^6.21.0
```

Then build:
```bash
pio run
```

### Method 2: Command Line

```bash
# Search for library
pio pkg search "library name"

# Install library
pio pkg install --library "olikraus/U8g2@^2.35.9"

# Install globally (available to all projects)
pio pkg install --global --library "olikraus/U8g2"
```

---

## 🧪 Unit Testing

```bash
# Run all tests
pio test

# Run specific test
pio test -f test_temperature

# Run tests on device (not simulator)
pio test -e test
```

---

## 🔧 Troubleshooting

### Build Errors

**Problem**: `command not found: pio`
**Solution**:
```bash
# Linux/Mac - Add to PATH
export PATH=$PATH:~/.platformio/penv/bin

# Or use python module
python3 -m platformio run
```

---

**Problem**: `Error: Could not find the package with 'espressif32' requirements`
**Solution**:
```bash
# Update platform
pio pkg update

# Or force reinstall
pio pkg install --platform espressif32
```

---

**Problem**: `Permission denied: '/dev/ttyUSB0'`
**Solution** (Linux):
```bash
# Add user to dialout group
sudo usermod -a -G dialout $USER

# Logout and login, or:
sudo chmod 666 /dev/ttyUSB0
```

---

### Upload Errors

**Problem**: `Failed to connect to ESP32`
**Solution**:
1. Hold BOOT button on ESP32
2. Press RESET button
3. Release RESET, then BOOT
4. Try upload again

---

**Problem**: Upload stuck at "Connecting..."
**Solution**:
```bash
# Try slower upload speed
pio run -t upload --upload-speed 115200

# Or erase flash first
pio run -t erase
pio run -t upload
```

---

### IntelliSense Issues

**Problem**: Red squiggles everywhere / includes not found
**Solution**:
```bash
# Rebuild IntelliSense
pio run -t compiledb

# Restart VSCode
# Ctrl+Shift+P → "Reload Window"
```

---

**Problem**: IntelliSense using wrong compiler
**Solution**:
1. Open Command Palette (`Ctrl+Shift+P`)
2. Type "C/C++: Select a Configuration"
3. Choose "PlatformIO ESP32"

---

## 📚 Useful Commands Reference

```bash
# Project Management
pio project init --board esp32dev        # Init new project
pio project config                       # Show config
pio project metadata                     # Show metadata

# Building
pio run                                  # Build default env
pio run -e release                       # Build release
pio run -t clean                         # Clean
pio run -t compiledb                     # Generate IntelliSense

# Uploading
pio run -t upload                        # Upload to device
pio run -t upload --upload-port COM3     # Specify port
pio run -t erase                         # Erase flash

# Monitoring
pio device list                          # List devices
pio device monitor                       # Serial monitor
pio device monitor --baud 115200         # Custom baud
pio device monitor --filter esp32_exception_decoder  # Decode crashes

# Package Management
pio pkg search "u8g2"                    # Search library
pio pkg install --library "u8g2"         # Install library
pio pkg update                           # Update packages
pio pkg list                             # List installed

# Testing
pio test                                 # Run all tests
pio test -f test_name                    # Run specific test
pio check                                # Static analysis

# Debugging
pio debug                                # Start debugger
pio debug --interface gdb                # GDB interface

# Miscellaneous
pio system info                          # Show system info
pio upgrade                              # Upgrade PlatformIO
pio home                                 # Open PlatformIO Home
```

---

## 🎓 Learning Resources

- **PlatformIO Docs**: https://docs.platformio.org/
- **ESP-IDF Docs**: https://docs.espressif.com/projects/esp-idf/
- **ESP32 Datasheet**: https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf
- **PlatformIO Forum**: https://community.platformio.org/

---

## ✅ Quick Setup Checklist

- [ ] Install VSCode
- [ ] Install PlatformIO IDE extension
- [ ] Clone/create project
- [ ] Copy files to correct locations:
  - Headers → `include/`
  - Source → `src/`
  - platformio.ini → project root
  - .vscode/ → project root
- [ ] Open project in VSCode
- [ ] Wait for PlatformIO to initialize (first time takes a while)
- [ ] Run `pio run -t compiledb` for IntelliSense
- [ ] Build project (`Ctrl+Alt+B`)
- [ ] Connect ESP32 via USB
- [ ] Upload (`Ctrl+Alt+U`)
- [ ] Open Monitor to see output

---

## 🎉 Done!

Your PlatformIO environment is ready!

For questions or issues, see the troubleshooting section above or visit:
- PlatformIO Community: https://community.platformio.org/
- ESP32 Forum: https://esp32.com/

**Happy coding!** 🚀
