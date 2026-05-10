# OS Project Spring 2026 — Traffic Intersection Simulator

A high-performance C-language simulation of two neighboring traffic intersections (F10 and F11) featuring real-time graphical visualization using SDL2. This project demonstrates core operating system concepts including multi-processing, multi-threading, inter-process communication (IPC), and complex synchronization.

## 🚀 Features

- **Multi-Process Architecture**: Dedicated controller processes for each intersection using `fork()`.
- **Advanced Multi-Threading**: Each vehicle runs in its own `pthread`, with dedicated threads for traffic light timing.
- **IPC via Pipes**: Controller processes communicate emergency preemption data through unidirectional pipes.
- **Synchronization**:
  - **Mutexes & Condition Variables**: Manage intersection access and traffic light state transitions.
  - **POSIX Semaphores**: Control parking lot capacity and waiting queues.
- **SDL2 Graphics**: Real-time 2D rendering with 60 FPS support, utilizing the Kenney asset pack.
- **Emergency Preemption**: Emergency vehicles (Ambulances, Firetrucks) can preempt traffic lights via IPC.
- **Dynamic Dashboard**: Real-time terminal output and on-screen status panel showing simulation metrics.

## 🛠 Prerequisites

Ensure you have a C compiler and the SDL2 development libraries installed.

### Linux (Ubuntu/Debian)
```bash
sudo apt-get update
sudo apt-get install -y build-essential libsdl2-dev libsdl2-image-dev libsdl2-ttf-dev
```

### macOS
```bash
brew install sdl2 sdl2_image sdl2_ttf
```

## 🏗 Building the Project

The project includes a `Makefile` for easy compilation.

1. **Clone the repository** (if applicable).
2. **Compile the source**:
   ```bash
   make
   ```
3. **Clean build artifacts**:
   ```bash
   make clean
   ```

## 🚦 How to Use

Run the simulator from the root directory:

```bash
# Run with default settings (15 vehicles)
./sim

# Run with a specific number of vehicles
./sim 20
```

### Controls
- **Ctrl+C**: Gracefully shut down the simulation. The system will ensure all threads are joined, children processes are terminated, and resources are freed.

## 📂 Project Structure

- `src/main.c`: Entry point, process forking, and main render loop.
- `src/vehicle.c`: Thread logic for vehicle movement and parking.
- `src/intersection.c`: Traffic light state machines and intersection synchronization.
- `src/parking.c`: Semaphore-based parking lot management.
- `src/controller.c`: IPC logic for child process communication.
- `src/renderer.c`: SDL2 rendering pipeline for tiles and sprites.
- `src/utils.c`: Logging, random number generation, and helper utilities.
- `assets/`: 2D textures and sprites.
- `fonts/`: Typography for the simulation UI.

## 🔬 Implementation Details

### IPC & Multi-Processing
The `main()` process forks two child processes to act as "Intersection Controllers". These controllers monitor pipes for emergency messages. When an emergency vehicle arrives at F10, it notifies the F11 controller to clear its connecting roads, demonstrating inter-process coordination.

### Thread Safety
The simulation maintains strict lock ordering to prevent deadlocks:
1. `vehicles_mutex` guards global vehicle state.
2. `inter->mutex` guards specific intersection traffic lights.
3. `display_mutex` guards UI-specific counters.

---
*Developed for the OS Project Spring 2026.*
