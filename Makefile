# --- Configuration ---
BOARD := arduino:avr:uno

# Serial port (modify based on your system: /dev/ttyACM0 or /dev/ttyUSB0)
PORT := /dev/ttyUSB0

# Sketch directory (defaults to current directory)
SKETCH_DIR := .

# Arduino CLI executable
CLI := arduino-cli

# Build directory (optional, for keeping the folder clean)
BUILD_DIR := build

# --- Targets ---
.PHONY: all compile upload clean

# Default action: Compile only
all: compile

# Compile the sketch
compile:
	$(CLI) compile --fqbn $(BOARD) --build-path $(BUILD_DIR) $(SKETCH_DIR)

# Upload to the board (compiles first if needed)
upload:
	$(CLI) upload -p $(PORT) --fqbn $(BOARD) --input-dir $(BUILD_DIR) $(SKETCH_DIR)

# Clean up build artifacts
clean:
	rm -rf $(BUILD_DIR)
